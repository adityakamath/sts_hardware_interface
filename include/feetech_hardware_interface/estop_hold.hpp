// Copyright 2026 Aditya Kamath
// Licensed under the Apache License, Version 2.0

#ifndef FEETECH_HARDWARE_INTERFACE__ESTOP_HOLD_HPP_
#define FEETECH_HARDWARE_INTERFACE__ESTOP_HOLD_HPP_

#include <cmath>
#include <cstddef>
#include <vector>

namespace feetech_hardware_interface
{

/// After an e-stop release, hold each joint at its present position until the controller's
/// position command is near it. The controllers keep their old trajectory during the stop; without
/// this the arm jumps to that command the moment the torque comes back. No ROS, so it is
/// unit-testable.
class EstopHold
{
public:
  /// Start holding `joint_count` joints (the call at the e-stop release).
  void arm(size_t joint_count) { holding_.assign(joint_count, true); }

  /// Hold one joint only, e.g. after its position frame changed (calibration).
  void arm_joint(size_t joint, size_t joint_count)
  {
    holding_.resize(joint_count, false);
    holding_[joint] = true;
  }

  void clear() { holding_.clear(); }

  bool holding(size_t joint) const { return joint < holding_.size() && holding_[joint]; }

  /// The position to write for `joint`: the present position while holding, else `command`.
  /// The hold ends for this joint when `command` is within `tolerance` of `present`.
  double position_command(size_t joint, double command, double present, double tolerance)
  {
    if (!holding(joint)) {
      return command;
    }
    if (std::isfinite(command) && std::abs(command - present) <= tolerance) {
      holding_[joint] = false;
      return command;
    }
    return present;
  }

private:
  std::vector<bool> holding_;
};

}  // namespace feetech_hardware_interface

#endif  // FEETECH_HARDWARE_INTERFACE__ESTOP_HOLD_HPP_
