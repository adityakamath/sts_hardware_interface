// Copyright 2026 Aditya Kamath
// Licensed under the Apache License, Version 2.0

#include <gtest/gtest.h>

#include "sts_hardware_interface/step_deadman.hpp"

using sts_hardware_interface::step_deadman::top_up;

TEST(StepDeadman, KeepsTheHorizonQueued)
{
  EXPECT_EQ(top_up(1000, 0, 0, 0.4, 25).add, 400);
  EXPECT_EQ(top_up(1000, 1000, 350, 0.4, 25).add, 50);
  EXPECT_EQ(top_up(-1000, -1000, -350, 0.4, 25).add, -50);
}

TEST(StepDeadman, NeverLessThanTheBrakingDistance)
{
  // 2200² / (2 * 2500) + 220
  EXPECT_EQ(top_up(2200, 2200, 0, 0.4, 25).add, 1188);
}

TEST(StepDeadman, AddsNothingWhileTheQueueIsFull)
{
  // A failed read leaves the predicted queue full: no top-up, so the wheel runs out and stops.
  EXPECT_EQ(top_up(1000, 1000, 400, 0.4, 25).add, 0);
}

TEST(StepDeadman, StopKeepsOnlyTheBrakingDistance)
{
  EXPECT_EQ(top_up(0, 1000, 400, 0.4, 25).add, 200 - 400);
  EXPECT_EQ(top_up(0, 1000, 100, 0.4, 25).add, 0);
  EXPECT_EQ(top_up(0, -1000, -400, 0.4, 25).add, -200 + 400);
}

TEST(StepDeadman, AtRestCancelsWhatIsLeftButNotCrumbs)
{
  EXPECT_EQ(top_up(0, 0, 500, 0.4, 25).add, -500);
  EXPECT_EQ(top_up(0, 0, 3, 0.4, 25).add, 0);
}

TEST(StepDeadman, ReversesThroughTheQueue)
{
  EXPECT_EQ(top_up(-1000, 1000, 400, 0.4, 25).add, -800);
}

TEST(StepDeadman, NeverSendsSpeedZero)
{
  EXPECT_GT(top_up(0, 0, 500, 0.4, 25).speed, 0);
}

TEST(StepDeadman, SendsTheCommandedSpeedNotTheMeasuredOne)
{
  EXPECT_EQ(top_up(1000, 1150, 400, 0.4, 25).speed, 1000);
  EXPECT_EQ(top_up(0, 700, 100, 0.4, 25).speed, 700);
}
