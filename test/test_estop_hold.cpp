// Copyright 2026 Aditya Kamath
// Licensed under the Apache License, Version 2.0

#include <gtest/gtest.h>

#include <limits>

#include "feetech_hardware_interface/estop_hold.hpp"

using feetech_hardware_interface::EstopHold;

namespace
{
constexpr double kTol = 0.035;  // 2 degrees
}

TEST(EstopHold, NotArmedPassesTheCommandThrough)
{
  EstopHold hold;
  EXPECT_DOUBLE_EQ(hold.position_command(0, 1.0, 0.0, kTol), 1.0);
}

TEST(EstopHold, ArmedHoldsThePresentPositionWhileTheCommandIsStale)
{
  EstopHold hold;
  hold.arm(2);
  // The old trajectory target is far from where the arm is now.
  EXPECT_DOUBLE_EQ(hold.position_command(0, 0.9, 0.2, kTol), 0.2);
  EXPECT_DOUBLE_EQ(hold.position_command(0, 0.9, 0.2, kTol), 0.2);
  EXPECT_TRUE(hold.holding(0));
  EXPECT_TRUE(hold.holding(1));
}

TEST(EstopHold, TheHoldEndsPerJointWhenTheCommandIsNearThePresentPosition)
{
  EstopHold hold;
  hold.arm(2);
  EXPECT_DOUBLE_EQ(hold.position_command(0, 0.9, 0.2, kTol), 0.2);
  // A restarted controller commands the present pose.
  EXPECT_DOUBLE_EQ(hold.position_command(0, 0.21, 0.2, kTol), 0.21);
  EXPECT_FALSE(hold.holding(0));
  EXPECT_TRUE(hold.holding(1));  // the other joint is still held
  // After the hold ends the command goes through, even a large one.
  EXPECT_DOUBLE_EQ(hold.position_command(0, 0.9, 0.2, kTol), 0.9);
}

TEST(EstopHold, ANonFiniteCommandIsNeverAccepted)
{
  EstopHold hold;
  hold.arm(1);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_DOUBLE_EQ(hold.position_command(0, nan, 0.2, kTol), 0.2);
  EXPECT_TRUE(hold.holding(0));
}

TEST(EstopHold, ClearAndOutOfRangeJointsAreNotHeld)
{
  EstopHold hold;
  hold.arm(1);
  EXPECT_FALSE(hold.holding(5));
  hold.clear();
  EXPECT_FALSE(hold.holding(0));
  EXPECT_DOUBLE_EQ(hold.position_command(0, 0.9, 0.2, kTol), 0.9);
}

TEST(EstopHold, ArmJointHoldsOnlyThatJoint) {
  EstopHold hold;
  hold.arm_joint(1, 2);
  EXPECT_DOUBLE_EQ(hold.position_command(0, 0.9, 0.2, 0.035), 0.9);
  EXPECT_DOUBLE_EQ(hold.position_command(1, 0.9, 0.2, 0.035), 0.2);
  EXPECT_DOUBLE_EQ(hold.position_command(1, 0.21, 0.2, 0.035), 0.21);
  EXPECT_FALSE(hold.holding(1));
}
