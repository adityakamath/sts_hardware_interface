// Copyright 2026 Aditya Kamath
// Licensed under the Apache License, Version 2.0

#ifndef FEETECH_HARDWARE_INTERFACE__CRASH_TORQUE_OFF_HPP_
#define FEETECH_HARDWARE_INTERFACE__CRASH_TORQUE_OFF_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#ifndef _WIN32
#include <fcntl.h>
#include <signal.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <mutex>
#endif

namespace feetech_hardware_interface
{

/**
 * @brief The frame the SDK sends for EnableTorque(id, 0): FF FF id 04 WRITE(03) 40 00 checksum.
 */
inline std::array<uint8_t, 8> torque_off_packet(uint8_t id)
{
  const uint8_t sum = static_cast<uint8_t>(id + 0x04 + 0x03 + 0x28 + 0x00);
  return {0xff, 0xff, id, 0x04, 0x03, 0x28, 0x00, static_cast<uint8_t>(~sum)};
}

/**
 * @brief Turns the torque off when the process dies from a signal that skips the shutdown path.
 *
 * The servo keeps its torque-enable register until something writes it, and the lifecycle
 * callbacks that write it do not run on a crash or a closed terminal. This handler writes one
 * "torque off" packet per motor to the open serial port from inside the signal handler (only
 * async-signal-safe calls), then lets the signal do what it did before. It covers SIGHUP, SIGQUIT
 * and the crash signals. It does not cover SIGKILL, power loss or a USB drop, and it does not take
 * SIGINT and SIGTERM: rclcpp handles those and the lifecycle callbacks switch the torque off.
 * A signal that was ignored before (SIGHUP under nohup) stays ignored.
 *
 * Each packet is sent twice: a crash in the middle of a normal write leaves half a frame on the
 * bus, which can swallow the first packet. No-op on Windows.
 */
class CrashTorqueOff
{
public:
  static constexpr size_t kMaxMotors = 32;

  CrashTorqueOff() = default;
  CrashTorqueOff(const CrashTorqueOff &) = delete;
  CrashTorqueOff & operator=(const CrashTorqueOff &) = delete;
  ~CrashTorqueOff() {disarm();}

  /** @brief Start covering `ids` on the open port `fd`. False if it cannot (too many, bad fd). */
  bool arm(int fd, const std::vector<uint8_t> & ids)
  {
#ifdef _WIN32
    (void)fd;
    (void)ids;
    return false;
#else
    disarm();
    if (fd < 0 || ids.empty() || ids.size() > kMaxMotors) {
      return false;
    }
    std::lock_guard<std::mutex> lock(mutex());
    State & s = state();
    size_t slot = kSlots;
    bool any_taken = false;
    for (size_t i = 0; i < kSlots; ++i) {
      any_taken = any_taken || s.taken[i];
      if (!s.taken[i] && slot == kSlots) {
        slot = i;
      }
    }
    if (slot == kSlots) {
      return false;
    }
    size_t length = 0;
    for (int repeat = 0; repeat < 2; ++repeat) {
      for (uint8_t id : ids) {
        for (uint8_t byte : torque_off_packet(id)) {
          s.bytes[slot][length++] = byte;
        }
      }
    }
    s.fd[slot].store(fd, std::memory_order_relaxed);
    s.len[slot].store(length, std::memory_order_release);
    s.taken[slot] = true;
    slot_ = static_cast<int>(slot);
    if (!any_taken) {
      install_handlers(s);
    }
    return true;
#endif
  }

  /** @brief Stop covering the port. Call before the port is closed. */
  void disarm()
  {
#ifndef _WIN32
    if (slot_ < 0) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex());
    State & s = state();
    s.len[slot_].store(0, std::memory_order_release);
    s.taken[slot_] = false;
    slot_ = -1;
    bool any_taken = false;
    for (size_t i = 0; i < kSlots; ++i) {
      any_taken = any_taken || s.taken[i];
    }
    if (!any_taken) {
      restore_handlers(s);
    }
#endif
  }

private:
#ifndef _WIN32
  static constexpr size_t kSlots = 4;  // one per driver instance in the process
  static constexpr int kSignals[] = {SIGHUP, SIGQUIT, SIGILL, SIGABRT, SIGBUS, SIGFPE, SIGSEGV};
  static constexpr size_t kNumSignals = sizeof(kSignals) / sizeof(kSignals[0]);

  // Zero-initialized static storage that the signal handler reads; no constructor runs for it.
  struct State
  {
    std::atomic<size_t> len[kSlots];
    std::atomic<int> fd[kSlots];
    uint8_t bytes[kSlots][2 * 8 * kMaxMotors];
    bool taken[kSlots];
    bool installed[kNumSignals];
    struct sigaction old[kNumSignals];
  };

  static State & state()
  {
    static State s;
    return s;
  }

  static std::mutex & mutex()
  {
    static std::mutex m;
    return m;
  }

  static void handle(int sig)
  {
    // A serial adapter that hangs must not keep a crashed process alive.
    ::alarm(1);
    State & s = state();
    for (size_t i = 0; i < kSlots; ++i) {
      const size_t length = s.len[i].load(std::memory_order_acquire);
      if (length > 0) {
        const int port = s.fd[i].load(std::memory_order_relaxed);
        // Other threads keep running while a crash handler further down the chain prints its
        // backtrace, and a goal write turns the torque back on. Send their writes to /dev/null
        // and keep the port on a private copy.
        const int fd = ::dup(port);
        const int null = ::open("/dev/null", O_RDWR);
        ::dup2(null, port);
        const ssize_t written = ::write(fd, s.bytes[i], length);
        (void)written;
        ::tcdrain(fd);
      }
    }
    ::alarm(0);
    for (size_t k = 0; k < kNumSignals; ++k) {
      if (kSignals[k] == sig) {
        ::sigaction(sig, &s.old[k], nullptr);
        break;
      }
    }
    ::raise(sig);  // runs what was there before: the default action, or someone else's handler
  }

  static void install_handlers(State & s)
  {
    for (size_t k = 0; k < kNumSignals; ++k) {
      struct sigaction previous;
      if (::sigaction(kSignals[k], nullptr, &previous) != 0 ||
        (previous.sa_handler == SIG_IGN && !(previous.sa_flags & SA_SIGINFO)))
      {
        continue;
      }
      struct sigaction ours;
      ours.sa_handler = &CrashTorqueOff::handle;
      sigemptyset(&ours.sa_mask);
      ours.sa_flags = SA_NODEFER;  // the raise() in the handler must not be held back
      s.old[k] = previous;
      s.installed[k] = (::sigaction(kSignals[k], &ours, nullptr) == 0);
    }
  }

  static void restore_handlers(State & s)
  {
    for (size_t k = 0; k < kNumSignals; ++k) {
      if (s.installed[k]) {
        ::sigaction(kSignals[k], &s.old[k], nullptr);
        s.installed[k] = false;
      }
    }
  }
#endif

  int slot_ = -1;
};

}  // namespace feetech_hardware_interface

#endif  // FEETECH_HARDWARE_INTERFACE__CRASH_TORQUE_OFF_HPP_
