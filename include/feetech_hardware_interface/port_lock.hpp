// Copyright 2026 Aditya Kamath
// Licensed under the Apache License, Version 2.0

#ifndef FEETECH_HARDWARE_INTERFACE__PORT_LOCK_HPP_
#define FEETECH_HARDWARE_INTERFACE__PORT_LOCK_HPP_

#include <string>

#ifndef _WIN32
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#endif

namespace feetech_hardware_interface
{

/**
 * @brief An exclusive advisory lock on a serial port path, held while the driver owns the bus.
 *
 * A second process (an orphan stack, a calibration tool) that takes the same lock fails at once,
 * instead of talking on the bus at the same time. The lock goes away when the object is destroyed
 * or the process dies. It is a no-op on Windows.
 */
class PortLock
{
public:
  PortLock() = default;
  PortLock(const PortLock &) = delete;
  PortLock & operator=(const PortLock &) = delete;
  ~PortLock() {release();}

  /** @brief Take the lock. Returns false and sets `error` if another process holds it. */
  bool acquire(const std::string & path, std::string & error)
  {
#ifdef _WIN32
    (void)path;
    (void)error;
    return true;
#else
    release();
    fd_ = ::open(path.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      error = "cannot open " + path + " to lock it";
      return false;
    }
    if (::flock(fd_, LOCK_EX | LOCK_NB) != 0) {
      error = path + " is in use by another process";
      release();
      return false;
    }
    return true;
#endif
  }

  void release()
  {
#ifndef _WIN32
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
#endif
  }

private:
  int fd_ = -1;
};

}  // namespace feetech_hardware_interface

#endif  // FEETECH_HARDWARE_INTERFACE__PORT_LOCK_HPP_
