// Copyright 2026 Aditya Kamath
// Licensed under the Apache License, Version 2.0

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <vector>

#include "feetech_hardware_interface/crash_torque_off.hpp"

using feetech_hardware_interface::CrashTorqueOff;
using feetech_hardware_interface::torque_off_packet;

TEST(CrashTorqueOff, PacketIsTheFrameTheSdkSendsForTorqueOff) {
  // SDK writeBuf: FF FF id len(4) INST_WRITE(3) addr(40) data(0) ~(id + 4 + 3 + 40 + 0)
  const std::array<uint8_t, 8> expected = {0xff, 0xff, 0x01, 0x04, 0x03, 0x28, 0x00, 0xcf};
  EXPECT_EQ(torque_off_packet(1), expected);
  EXPECT_EQ(torque_off_packet(0xfe)[7], 0xd2);
}

#ifndef _WIN32
#include <sys/resource.h>
#include <sys/wait.h>

#include <csignal>

namespace
{

struct Outcome
{
  std::vector<uint8_t> bytes;  // what reached the pipe
  int signal;                  // the signal that ended the child, 0 if it exited
  int exit_code;
};

// Run `child` in a forked process with the write end of a pipe and read what it wrote.
template<typename Fn>
Outcome run_child(Fn child)
{
  int fds[2];
  EXPECT_EQ(pipe(fds), 0);
  const pid_t pid = fork();
  if (pid == 0) {
    close(fds[0]);
    struct rlimit no_core = {0, 0};
    setrlimit(RLIMIT_CORE, &no_core);
    child(fds[1]);
    _exit(0);
  }
  close(fds[1]);
  Outcome out{{}, 0, -1};
  uint8_t buf[256];
  ssize_t n;
  while ((n = read(fds[0], buf, sizeof(buf))) > 0) {
    out.bytes.insert(out.bytes.end(), buf, buf + n);
  }
  close(fds[0]);
  int status = 0;
  waitpid(pid, &status, 0);
  if (WIFSIGNALED(status)) {
    out.signal = WTERMSIG(status);
  } else {
    out.exit_code = WEXITSTATUS(status);
  }
  return out;
}

std::vector<uint8_t> expected_bytes(const std::vector<uint8_t> & ids)
{
  std::vector<uint8_t> all;
  for (int repeat = 0; repeat < 2; ++repeat) {
    for (uint8_t id : ids) {
      for (uint8_t b : torque_off_packet(id)) {
        all.push_back(b);
      }
    }
  }
  return all;
}

}  // namespace

TEST(CrashTorqueOff, SighupWritesTorqueOffForEveryMotorTwiceThenTheProcessStillDies) {
  const auto out = run_child([](int fd) {
        CrashTorqueOff guard;
        guard.arm(fd, {1, 2, 3});
        raise(SIGHUP);
      });
  EXPECT_EQ(out.signal, SIGHUP);
  EXPECT_EQ(out.bytes, expected_bytes({1, 2, 3}));
}

TEST(CrashTorqueOff, ASegmentationFaultWritesTorqueOffAndStillDiesBySigsegv) {
  const auto out = run_child([](int fd) {
        CrashTorqueOff guard;
        guard.arm(fd, {7});
        volatile int * null_pointer = nullptr;
        *null_pointer = 1;
      });
  EXPECT_EQ(out.signal, SIGSEGV);
  EXPECT_EQ(out.bytes, expected_bytes({7}));
}

// A handler that was there before ours keeps the process alive for a while (backward_ros prints a
// backtrace). Nothing may reach the servos after the torque-off in that time.
TEST(CrashTorqueOff, WritesAfterTheTorqueOffDoNotReachThePort) {
  const Outcome out = run_child([](int fd) {
        signal(SIGHUP, [](int) {});
        static CrashTorqueOff guard;
        guard.arm(fd, {7});
        raise(SIGHUP);
        const uint8_t goal = 0x55;
        if (write(fd, &goal, 1) != 1) {_exit(2);}
    });
  EXPECT_EQ(out.exit_code, 0);
  EXPECT_EQ(out.bytes, expected_bytes({7}));
}

TEST(CrashTorqueOff, ASignalThatWasIgnoredStaysIgnoredAndWritesNothing) {
  const auto out = run_child([](int fd) {
        signal(SIGHUP, SIG_IGN);  // as under nohup
        CrashTorqueOff guard;
        guard.arm(fd, {1});
        raise(SIGHUP);
      });
  EXPECT_EQ(out.signal, 0);
  EXPECT_EQ(out.exit_code, 0);
  EXPECT_TRUE(out.bytes.empty());
}

TEST(CrashTorqueOff, AfterDisarmTheSignalIsNotTouched) {
  const auto out = run_child([](int fd) {
        CrashTorqueOff guard;
        guard.arm(fd, {1});
        guard.disarm();
        raise(SIGHUP);
      });
  EXPECT_EQ(out.signal, SIGHUP);
  EXPECT_TRUE(out.bytes.empty());
}

TEST(CrashTorqueOff, ArmingAgainFollowsThePortThatIsOpenNow) {
  const auto out = run_child([](int fd) {
        CrashTorqueOff guard;
        guard.arm(fd, {1});
        guard.arm(fd, {2});  // for example after the port was reopened
        raise(SIGHUP);
      });
  EXPECT_EQ(out.signal, SIGHUP);
  EXPECT_EQ(out.bytes, expected_bytes({2}));
}

TEST(CrashTorqueOff, RefusesWhatItCannotCover) {
  CrashTorqueOff guard;
  EXPECT_FALSE(guard.arm(-1, {1}));
  EXPECT_FALSE(guard.arm(1, {}));
  EXPECT_FALSE(guard.arm(1, std::vector<uint8_t>(CrashTorqueOff::kMaxMotors + 1, 1)));
}
#endif
