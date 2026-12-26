#ifndef FEETECH_HARDWARE_INTERFACE_HLS_CONVERSIONS_HPP_
#define FEETECH_HARDWARE_INTERFACE_HLS_CONVERSIONS_HPP_

/**
 * @file hls_conversions.hpp
 * @brief Register addresses and unit conversions that differ on Feetech HLS servos.
 *
 * HLS servos speak the same serial protocol as STS and report the same feedback block
 * (registers 56..70), so the driver sends both through one SDK object. Only the items
 * below differ. Register numbers come from the vendored HLSCL class where it defines them;
 * the rest from the FEETECH HLS memory table and measurements on an HLS3950M.
 */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>

#include <scservo/HLSCL.h>

namespace feetech_hardware_interface
{
namespace hls
{

// Operating modes (register 33). Modes 0 and 1 are the same as on STS.
constexpr int MODE_CURRENT = HLSCL_MODE_ELECTRIC;  // constant current (torque)
constexpr int MODE_PWM = HLSCL_MODE_PWM;      // open-loop PWM

// Registers
constexpr uint8_t REG_MODEL_MAJOR = HLSCL_MODEL_L;
constexpr uint8_t REG_PROTECTION_CURRENT = 28;  // EEPROM, copied to 44 at power-on
constexpr uint8_t REG_MODE = HLSCL_MODE;
constexpr uint8_t REG_TORQUE_ENABLE = HLSCL_TORQUE_ENABLE;
constexpr uint8_t REG_ACC = HLSCL_ACC;            // start of the 7-byte goal block 41..47
constexpr uint8_t REG_GOAL_CURRENT = HLSCL_GOAL_TORQUE_L;   // current limit (modes 0/1), output (2 and 3)
constexpr uint8_t REG_TORQUE_LIMIT = HLSCL_TORQUE_LIMIT_L;   // 0..1000 (0.1 %)
constexpr uint8_t REG_KP = 50;             // SRAM copies of the PID gains
constexpr uint8_t REG_KD = 51;
constexpr uint8_t REG_KI = 52;

constexpr uint8_t INST_POSITION_CALIBRATION = INST_OFS_CAL;  // firmware >= 3.43
constexpr uint8_t MODEL_MAJOR = 10;                  // register 3 on HLS servos

constexpr size_t GOAL_BLOCK_LEN = 7;       // ACC, position(2), current(2), speed(2)

constexpr int STEPS_PER_SPEED_UNIT = 50;   // 1 speed unit = 0.732 RPM = 50 steps/s
constexpr int DEFAULT_MAX_VELOCITY_STEPS = 5100;  // HLS3950M: 75 RPM no-load at 12 V
constexpr double CURRENT_UNIT_A = 0.0065;  // 1 current unit = 6.5 mA
constexpr int MAX_CURRENT_UNITS = 2047;
constexpr int MAX_MULTI_TURN_STEPS = 32767;
constexpr int PWM_MAX = 1000;
constexpr int DIRECTION_BIT = HLSCL_DIRECTION_BIT_POS;          // position, speed, current
constexpr int PWM_DIRECTION_BIT = HLSCL_DIRECTION_BIT_PWM;

/// Sign-magnitude encoding used by HLS registers.
inline uint16_t encode_signed(int value, int direction_bit = DIRECTION_BIT)
{
  const int max_magnitude = (1 << direction_bit) - 1;
  const int magnitude = std::min(std::abs(value), max_magnitude);
  return static_cast<uint16_t>(value < 0 ? magnitude | (1 << direction_bit) : magnitude);
}

/// Speed limit for a position move. 0 means "stop" on HLS, so a request of 0 (no velocity
/// command, the STS meaning of "maximum") becomes the joint's maximum, and any other request
/// is at least one unit.
inline int speed_limit_units(int steps_per_s, int max_velocity_steps)
{
  const int steps = steps_per_s == 0 ? max_velocity_steps : std::abs(steps_per_s);
  return std::max(1, static_cast<int>(std::lround(static_cast<double>(steps) / STEPS_PER_SPEED_UNIT)));
}

/// Signed wheel speed for velocity mode (resolution: 50 steps/s, about 0.077 rad/s).
inline int velocity_units(int steps_per_s)
{
  return static_cast<int>(std::lround(static_cast<double>(steps_per_s) / STEPS_PER_SPEED_UNIT));
}

inline int amps_to_units(double amps)
{
  if (!(amps > 0.0)) {return 0;}  // also NaN
  return static_cast<int>(
    std::lround(std::min(amps / CURRENT_UNIT_A, static_cast<double>(MAX_CURRENT_UNITS))));
}

/**
 * Effort [-1, 1] to the raw signed output of mode 2 (of `full_scale` current units) or mode 3
 * (of PWM_MAX). Unlike STS PWM there is no sign flip: on HLS a positive value already turns
 * towards lower encoder steps, which is positive in ROS.
 */
inline int effort_to_raw(double effort, int full_scale)
{
  if (!std::isfinite(effort)) {return 0;}
  return static_cast<int>(std::lround(std::clamp(effort, -1.0, 1.0) * full_scale));
}

/// Fill the 7-byte block that starts at REG_ACC (little-endian words). `current` is unsigned.
inline void pack_goal(uint8_t * out, int acceleration, int position, int current, int speed)
{
  const uint16_t words[3] = {
    encode_signed(position), static_cast<uint16_t>(current), encode_signed(speed)};
  out[0] = static_cast<uint8_t>(acceleration);
  for (int i = 0; i < 3; ++i) {
    out[1 + 2 * i] = static_cast<uint8_t>(words[i] & 0xFF);
    out[2 + 2 * i] = static_cast<uint8_t>(words[i] >> 8);
  }
}

/**
 * @brief Decode the HLS status byte (register 65). The bits differ from STS.
 *   Bit 0: voltage, bit 1: magnetic encoder, bit 2: overheat, bit 3: overcurrent
 * @return "OK" if error_byte == 0, otherwise a comma-separated list of active faults.
 */
inline std::string decode_servo_error(uint8_t error_byte)
{
  if (error_byte == 0) return "OK";

  std::string result;
  auto append_fault = [&](const char * name) {
    if (!result.empty()) result += ", ";
    result += name;
  };
  if (error_byte & (1 << 0)) append_fault("voltage error");
  if (error_byte & (1 << 1)) append_fault("magnetic encoder error");
  if (error_byte & (1 << 2)) append_fault("overheat error");
  if (error_byte & (1 << 3)) append_fault("overcurrent error");

  constexpr uint8_t known_mask = 0x0F;
  if (uint8_t unknown_bits = error_byte & ~known_mask; unknown_bits != 0) {
    char buf[24];
    std::snprintf(buf, sizeof(buf), "unknown bits 0x%02x", unknown_bits);
    append_fault(buf);
  }
  return result;
}

}  // namespace hls
}  // namespace feetech_hardware_interface

#endif  // FEETECH_HARDWARE_INTERFACE_HLS_CONVERSIONS_HPP_
