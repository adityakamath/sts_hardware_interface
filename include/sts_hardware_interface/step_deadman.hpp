// Copyright 2026 Aditya Kamath
// Licensed under the Apache License, Version 2.0

// A dead man's switch for wheels, kept by the servo itself. The STS servos have no host timeout, and in
// wheel mode they keep their last speed when the host goes silent. In step mode (3) every goal written
// *adds* that many steps to what the servo still has to travel, and the present-position register reads
// what remains. So the driver keeps only a short stretch queued: a host that hangs, is killed or loses
// power leaves wheels that stop by themselves.
#ifndef STS_HARDWARE_INTERFACE__STEP_DEADMAN_HPP_
#define STS_HARDWARE_INTERFACE__STEP_DEADMAN_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>

namespace sts_hardware_interface::step_deadman
{

/// Operating mode register value: step servo mode.
constexpr uint8_t MODE_STEP = 3;
/// Slowest speed sent with a top-up: 0 would mean "as fast as the servo can".
constexpr int MIN_SPEED = 50;
/// Acceleration used when none is set: 0 would be the servo's maximum, whose braking distance is unknown.
constexpr int DEFAULT_ACC = 50;
/// A correction smaller than this is left alone once the command is zero.
constexpr int REST_STEPS = 8;

struct TopUp
{
  int add;    ///< Steps to add to the queue (signed, raw direction).
  int speed;  ///< Speed magnitude to send with them [steps/s].
};

/**
 * @brief What to write this cycle.
 * @param command    Commanded speed [steps/s, raw direction]
 * @param measured   Present speed [steps/s, raw direction]
 * @param remaining  Steps still queued, as read (or as last predicted if the read failed)
 * @param horizon_s  How much travel to keep queued, in seconds at the commanded speed
 * @param acc        Acceleration register value [100 steps/s² per unit]; 0 = the servo's maximum
 */
inline TopUp top_up(int command, int measured, int remaining, double horizon_s, int acc)
{
  const double ramp = acc * 100.0;
  int target = 0;
  if (command != 0) {
    // Never less than the braking distance, or the servo slows down to stop at the end of the queue.
    const double speed = std::abs(command);
    double steps = speed * horizon_s;
    if (ramp > 0.0) {
      steps = std::max(steps, speed * speed / (2.0 * ramp) + speed * 0.1);
    }
    target = static_cast<int>(std::lround(std::copysign(steps, command)));
  } else if (ramp > 0.0 && static_cast<double>(measured) * remaining > 0.0) {
    // Stopping: leave the braking distance, and never queue more than is there.
    const double brake = static_cast<double>(measured) * measured / (2.0 * ramp);
    const double kept = std::min(brake, static_cast<double>(std::abs(remaining)));
    target = static_cast<int>(std::lround(std::copysign(kept, remaining)));
  }
  int add = std::clamp(target - remaining, -32000, 32000);
  if (command == 0 && std::abs(add) < REST_STEPS) {
    add = 0;
  }
  // The commanded speed, not the measured one: sending back what was measured lets noise ratchet it up.
  return {add, std::max(command != 0 ? std::abs(command) : std::abs(measured), MIN_SPEED)};
}

}  // namespace sts_hardware_interface::step_deadman

#endif  // STS_HARDWARE_INTERFACE__STEP_DEADMAN_HPP_
