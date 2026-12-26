// Copyright 2026 Aditya Kamath
// Licensed under the Apache License, Version 2.0

#include <gtest/gtest.h>

#include <cstdio>
#include <string>

#include "feetech_hardware_interface/port_lock.hpp"

using feetech_hardware_interface::PortLock;

#ifndef _WIN32
TEST(PortLock, SecondOwnerIsRefusedUntilTheFirstReleases) {
  char path[] = "/tmp/sts_port_lock_XXXXXX";
  const int fd = mkstemp(path);
  ASSERT_GE(fd, 0);
  close(fd);

  PortLock first, second;
  std::string error;
  EXPECT_TRUE(first.acquire(path, error)) << error;
  EXPECT_FALSE(second.acquire(path, error));
  EXPECT_NE(error.find("in use"), std::string::npos) << error;
  first.release();
  EXPECT_TRUE(second.acquire(path, error)) << error;
  std::remove(path);
}

TEST(PortLock, MissingPortIsAnError) {
  PortLock lock;
  std::string error;
  EXPECT_FALSE(lock.acquire("/nonexistent/ttySERVO", error));
}
#endif
