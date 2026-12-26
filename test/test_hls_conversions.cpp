// Unit tests for the HLS register packing and unit conversions (no ROS, no hardware).

#include <gtest/gtest.h>

#include <limits>

#include "feetech_hardware_interface/hls_conversions.hpp"

namespace hls = feetech_hardware_interface::hls;

TEST(HlsConversions, SignMagnitude)
{
  EXPECT_EQ(hls::encode_signed(0), 0);
  EXPECT_EQ(hls::encode_signed(-60), 0x8000 | 60);
  EXPECT_EQ(hls::encode_signed(-500, hls::PWM_DIRECTION_BIT), 0x400 | 500);
  EXPECT_EQ(hls::encode_signed(40000), 0x7FFF);  // clamped, never flips the direction
}

TEST(HlsConversions, SpeedLimitNeverStopsAMove)
{
  EXPECT_EQ(hls::speed_limit_units(3000, 5100), 60);
  EXPECT_EQ(hls::speed_limit_units(0, 5100), 102);  // no request = joint maximum
  EXPECT_EQ(hls::speed_limit_units(1, 5100), 1);    // a slow request must not become "stop"
}

TEST(HlsConversions, Velocity)
{
  EXPECT_EQ(hls::velocity_units(-3000), -60);
  EXPECT_EQ(hls::velocity_units(0), 0);
}

TEST(HlsConversions, Current)
{
  EXPECT_EQ(hls::amps_to_units(0.65), 100);
  EXPECT_EQ(hls::amps_to_units(-1.0), 0);
  EXPECT_EQ(hls::amps_to_units(std::numeric_limits<double>::quiet_NaN()), 0);
  EXPECT_EQ(hls::amps_to_units(1e9), hls::MAX_CURRENT_UNITS);
}

TEST(HlsConversions, Effort)
{
  EXPECT_EQ(hls::effort_to_raw(0.5, 200), 100);
  EXPECT_EQ(hls::effort_to_raw(-2.0, hls::PWM_MAX), -1000);
  EXPECT_EQ(hls::effort_to_raw(std::numeric_limits<double>::infinity(), 200), 0);
}

TEST(HlsConversions, GoalBlockLayout)
{
  uint8_t block[hls::GOAL_BLOCK_LEN];
  hls::pack_goal(block, 100, -2, 0x0203, 60);
  const uint8_t expected[] = {100, 0x02, 0x80, 0x03, 0x02, 60, 0};
  for (size_t i = 0; i < hls::GOAL_BLOCK_LEN; ++i) {
    EXPECT_EQ(block[i], expected[i]) << "byte " << i;
  }
}

TEST(HlsConversions, StatusBits)
{
  EXPECT_EQ(hls::decode_servo_error(0), "OK");
  EXPECT_EQ(hls::decode_servo_error(1 | 8), "voltage error, overcurrent error");
}
