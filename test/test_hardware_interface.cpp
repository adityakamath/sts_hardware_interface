// Copyright 2026 Aditya Kamath
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>
#include <chrono>
#include <limits>
#include <string>
#include <thread>
#include <vector>
#include <algorithm>

#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "sts_hardware_interface/sts_hardware_interface.hpp"

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

// ---- Helpers ----

/// Framework entry point: init() calls on_init() and prepares the URDF-declared interface handles.
static CallbackReturn init_hw(
  sts_hardware_interface::STSHardwareInterface & hw, const hardware_interface::HardwareInfo & info)
{
  hardware_interface::HardwareComponentParams params;
  params.hardware_info = info;
  // The URDF parser fills in the component types; the framework needs them to create handles.
  params.hardware_info.type = "system";
  for (auto & joint : params.hardware_info.joints) {joint.type = "joint";}
  return hw.init(params);
}

/// Build a minimal valid HardwareInfo for a single velocity-mode motor.
hardware_interface::HardwareInfo make_valid_single_motor_info(
  const std::string & serial_port = "/dev/ttyACM0",
  const std::string & motor_id = "1",
  const std::string & operating_mode = "1")
{
  hardware_interface::HardwareInfo info{};
  info.hardware_parameters["serial_port"] = serial_port;
  info.hardware_parameters["enable_mock_mode"] = "true";
  info.hardware_parameters["baud_rate"] = "1000000";

  hardware_interface::ComponentInfo joint{};
  joint.name = "wheel_joint";
  joint.parameters["motor_id"] = motor_id;
  joint.parameters["operating_mode"] = operating_mode;

  // Mode 1 (velocity) requires: velocity + acceleration command interfaces
  hardware_interface::InterfaceInfo vel_iface{};
  vel_iface.name = "velocity";
  joint.command_interfaces.push_back(vel_iface);

  hardware_interface::InterfaceInfo acc_iface{};
  acc_iface.name = "acceleration";
  joint.command_interfaces.push_back(acc_iface);

  info.joints.push_back(joint);
  return info;
}

/// Build info for a position-mode (mode 0) motor.
hardware_interface::HardwareInfo make_valid_position_motor_info()
{
  hardware_interface::HardwareInfo info{};
  info.hardware_parameters["serial_port"] = "/dev/ttyACM0";
  info.hardware_parameters["enable_mock_mode"] = "true";

  hardware_interface::ComponentInfo joint{};
  joint.name = "arm_joint";
  joint.parameters["motor_id"] = "2";
  joint.parameters["operating_mode"] = "0";

  // Mode 0 (position): only the position interface is required.
  // velocity and acceleration are optional — omitting them makes the hardware
  // use its max speed (raw 0) and default ramp (ACC 0) for position moves.
  hardware_interface::InterfaceInfo pos_iface{};
  pos_iface.name = "position";
  joint.command_interfaces.push_back(pos_iface);

  info.joints.push_back(joint);
  return info;
}

/// Build info for an effort-mode (mode 2) motor.
hardware_interface::HardwareInfo make_valid_effort_motor_info()
{
  hardware_interface::HardwareInfo info{};
  info.hardware_parameters["serial_port"] = "/dev/ttyACM0";
  info.hardware_parameters["enable_mock_mode"] = "true";

  hardware_interface::ComponentInfo joint{};
  joint.name = "gripper_joint";
  joint.parameters["motor_id"] = "3";
  joint.parameters["operating_mode"] = "2";

  hardware_interface::InterfaceInfo eff_iface{};
  eff_iface.name = "effort";
  joint.command_interfaces.push_back(eff_iface);

  info.joints.push_back(joint);
  return info;
}

/// Build info for a servo-mode motor with position + velocity command interfaces.
/// Use this for mock tests that exercise the velocity command path (max-speed control).
hardware_interface::HardwareInfo make_servo_info_with_velocity()
{
  hardware_interface::HardwareInfo info{};
  info.hardware_parameters["serial_port"] = "/dev/ttyACM0";
  info.hardware_parameters["enable_mock_mode"] = "true";

  hardware_interface::ComponentInfo joint{};
  joint.name = "arm_joint";
  joint.parameters["motor_id"] = "2";
  joint.parameters["operating_mode"] = "0";

  for (const auto & name : {"position", "velocity"}) {
    hardware_interface::InterfaceInfo iface{};
    iface.name = name;
    joint.command_interfaces.push_back(iface);
  }
  info.joints.push_back(joint);
  return info;
}

/// Build info for a servo-mode motor with all three command interfaces.
hardware_interface::HardwareInfo make_servo_info_with_vel_acc()
{
  hardware_interface::HardwareInfo info{};
  info.hardware_parameters["serial_port"] = "/dev/ttyACM0";
  info.hardware_parameters["enable_mock_mode"] = "true";

  hardware_interface::ComponentInfo joint{};
  joint.name = "arm_joint";
  joint.parameters["motor_id"] = "2";
  joint.parameters["operating_mode"] = "0";

  for (const auto & name : {"position", "velocity", "acceleration"}) {
    hardware_interface::InterfaceInfo iface{};
    iface.name = name;
    joint.command_interfaces.push_back(iface);
  }
  info.joints.push_back(joint);
  return info;
}

/// Build info for a velocity-mode motor WITHOUT the optional acceleration interface.
hardware_interface::HardwareInfo make_velocity_info_no_acc()
{
  hardware_interface::HardwareInfo info{};
  info.hardware_parameters["serial_port"] = "/dev/ttyACM0";
  info.hardware_parameters["enable_mock_mode"] = "true";

  hardware_interface::ComponentInfo joint{};
  joint.name = "wheel_joint";
  joint.parameters["motor_id"] = "1";
  joint.parameters["operating_mode"] = "1";

  hardware_interface::InterfaceInfo vel_iface{};
  vel_iface.name = "velocity";
  joint.command_interfaces.push_back(vel_iface);
  info.joints.push_back(joint);
  return info;
}

/// Build a HardwareInfo with a velocity-mode motor and a position-mode motor.
hardware_interface::HardwareInfo make_two_motor_info()
{
  hardware_interface::HardwareInfo info{};
  info.hardware_parameters["serial_port"] = "/dev/ttyACM0";
  info.hardware_parameters["enable_mock_mode"] = "true";

  // Motor 1: velocity mode (mode 1)
  {
    hardware_interface::ComponentInfo joint{};
    joint.name = "wheel_joint";
    joint.parameters["motor_id"] = "1";
    joint.parameters["operating_mode"] = "1";
    hardware_interface::InterfaceInfo v, a;
    v.name = "velocity";
    a.name = "acceleration";
    joint.command_interfaces.push_back(v);
    joint.command_interfaces.push_back(a);
    info.joints.push_back(joint);
  }

  // Motor 2: position mode (mode 0)
  {
    hardware_interface::ComponentInfo joint{};
    joint.name = "arm_joint";
    joint.parameters["motor_id"] = "2";
    joint.parameters["operating_mode"] = "0";
    // position interface only — velocity and acceleration are optional
    hardware_interface::InterfaceInfo pos_iface{};
    pos_iface.name = "position";
    joint.command_interfaces.push_back(pos_iface);
    info.joints.push_back(joint);
  }

  return info;
}

/// Build info for a joint with no command interfaces at all — this makes it
/// readonly per on_init's `joints_[i].readonly = joint.command_interfaces.empty()`.
hardware_interface::HardwareInfo make_readonly_joint_info()
{
  hardware_interface::HardwareInfo info{};
  info.hardware_parameters["serial_port"] = "/dev/ttyACM0";
  info.hardware_parameters["enable_mock_mode"] = "true";

  hardware_interface::ComponentInfo joint{};
  joint.name = "sensor_joint";
  joint.parameters["motor_id"] = "4";
  joint.parameters["operating_mode"] = "1";  // mode is irrelevant once readonly
  info.joints.push_back(joint);
  return info;
}

/// Build a HardwareInfo with one readonly joint (no command interfaces) and
/// one normal velocity-mode joint, for mixed readonly/writable coverage.
hardware_interface::HardwareInfo make_mixed_readonly_info()
{
  hardware_interface::HardwareInfo info{};
  info.hardware_parameters["serial_port"] = "/dev/ttyACM0";
  info.hardware_parameters["enable_mock_mode"] = "true";

  {
    hardware_interface::ComponentInfo joint{};
    joint.name = "sensor_joint";
    joint.parameters["motor_id"] = "4";
    joint.parameters["operating_mode"] = "1";
    info.joints.push_back(joint);
  }
  {
    hardware_interface::ComponentInfo joint{};
    joint.name = "wheel_joint";
    joint.parameters["motor_id"] = "1";
    joint.parameters["operating_mode"] = "1";
    hardware_interface::InterfaceInfo vel_iface{};
    vel_iface.name = "velocity";
    joint.command_interfaces.push_back(vel_iface);
    info.joints.push_back(joint);
  }

  return info;
}

// ---- on_init: success cases ----

/** @brief All three supported operating modes initialise successfully */
TEST(HardwareInterfaceInitTest, ValidOperatingModes) {
  {
    sts_hardware_interface::STSHardwareInterface hw;
    EXPECT_EQ(init_hw(hw, make_valid_single_motor_info()), CallbackReturn::SUCCESS);
  }
  {
    sts_hardware_interface::STSHardwareInterface hw;
    EXPECT_EQ(init_hw(hw, make_valid_position_motor_info()), CallbackReturn::SUCCESS);
  }
  {
    sts_hardware_interface::STSHardwareInterface hw;
    EXPECT_EQ(init_hw(hw, make_valid_effort_motor_info()), CallbackReturn::SUCCESS);
  }
}

// ---- on_init: serial_port validation ----

/** @brief Missing serial port returns error */
TEST(HardwareInterfaceInitTest, MissingSerialPortReturnsError) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info();
  info.hardware_parameters.erase("serial_port");
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR);
}

// ---- on_init: baud_rate validation ----

/** @brief Valid baud rates */
TEST(HardwareInterfaceInitTest, ValidBaudRates) {
  for (const auto & baud : {"9600", "19200", "38400", "57600", "115200", "500000", "1000000"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.hardware_parameters["baud_rate"] = baud;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS) << "Baud rate " << baud << " should be valid";
  }
}

/** @brief Invalid baud rate returns error */
TEST(HardwareInterfaceInitTest, InvalidBaudRateReturnsError) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info();
  info.hardware_parameters["baud_rate"] = "999999";
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR);
}

// ---- on_init: no joints ----

/** @brief No joints returns error */
TEST(HardwareInterfaceInitTest, NoJointsReturnsError) {
  sts_hardware_interface::STSHardwareInterface hw;
  hardware_interface::HardwareInfo info{};
  info.hardware_parameters["serial_port"] = "/dev/ttyACM0";
  info.hardware_parameters["enable_mock_mode"] = "true";
  // No joints added
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR);
}

// ---- on_init: motor_id validation ----

/** @brief IDs 0 and 254 are outside the valid range [1, 253] */
TEST(HardwareInterfaceInitTest, InvalidMotorIdBoundariesReturnError) {
  for (const char * id : {"0", "254"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    EXPECT_EQ(
      init_hw(hw, make_valid_single_motor_info("/dev/ttyACM0", id)),
      CallbackReturn::ERROR) << "Motor ID " << id << " should be invalid";
  }
}

/** @brief Valid motor id boundaries */
TEST(HardwareInterfaceInitTest, ValidMotorIdBoundaries) {
  for (const auto & id : {"1", "127", "253"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info("/dev/ttyACM0", id);
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS) << "Motor ID " << id << " should be valid";
  }
}

/** @brief Duplicate motor ids return error */
TEST(HardwareInterfaceInitTest, DuplicateMotorIdsReturnError) {
  sts_hardware_interface::STSHardwareInterface hw;
  hardware_interface::HardwareInfo info{};
  info.hardware_parameters["serial_port"] = "/dev/ttyACM0";
  info.hardware_parameters["enable_mock_mode"] = "true";

  for (const auto & joint_name : {"joint1", "joint2"}) {
    hardware_interface::ComponentInfo joint{};
    joint.name = joint_name;
    joint.parameters["motor_id"] = "1";  // same ID — duplicate!
    joint.parameters["operating_mode"] = "1";
    hardware_interface::InterfaceInfo v, a;
    v.name = "velocity"; a.name = "acceleration";
    joint.command_interfaces.push_back(v);
    joint.command_interfaces.push_back(a);
    info.joints.push_back(joint);
  }
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR);
}

// ---- on_init: operating_mode validation ----

/** @brief Invalid operating mode returns error */
TEST(HardwareInterfaceInitTest, InvalidOperatingModeReturnsError) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info("/dev/ttyACM0", "1", "99");
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR);
}

// ---- on_init: optional parameter validation ----

/** @brief Invalid communication timeout returns error */
TEST(HardwareInterfaceInitTest, InvalidCommunicationTimeoutReturnsError) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info();
  info.hardware_parameters["communication_timeout_ms"] = "0";  // must be 1–1000
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR);
}

/** @brief Invalid max velocity steps returns error */
TEST(HardwareInterfaceInitTest, InvalidMaxVelocityStepsReturnsError) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info();
  info.joints[0].parameters["max_velocity_steps"] = "0";  // must be > 0
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR);
}

/** @brief Min position greater than max position returns error */
TEST(HardwareInterfaceInitTest, MinPositionGreaterThanMaxPositionReturnsError) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info();
  info.joints[0].parameters["min_position"] = "5.0";
  info.joints[0].parameters["max_position"] = "1.0";  // min > max
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR);
}

/** @brief Invalid max velocity returns error */
TEST(HardwareInterfaceInitTest, InvalidMaxVelocityReturnsError) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info();
  info.joints[0].parameters["max_velocity"] = "0.0";  // must be > 0
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR);
}

/** @brief Invalid max effort returns error */
TEST(HardwareInterfaceInitTest, InvalidMaxEffortReturnsError) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_effort_motor_info();
  info.joints[0].parameters["max_effort"] = "1.5";  // must be in (0, 1]
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR);
}

/** @brief Zero max effort returns error */
TEST(HardwareInterfaceInitTest, ZeroMaxEffortReturnsError) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_effort_motor_info();
  info.joints[0].parameters["max_effort"] = "0.0";  // must be > 0
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR);
}

// ---- on_init: position_center_steps validation ----

/** @brief center=2048 in servo mode succeeds */
TEST(HardwareInterfaceInitTest, PositionCenterStepsValidValues) {
  sts_hardware_interface::STSHardwareInterface hw1;
  auto info1 = make_valid_position_motor_info();
  info1.joints[0].parameters["position_center_steps"] = "2048";
  EXPECT_EQ(init_hw(hw1, info1), CallbackReturn::SUCCESS);

  // boundary: 0 succeeds
  sts_hardware_interface::STSHardwareInterface hw2;
  auto info2 = make_valid_position_motor_info();
  info2.joints[0].parameters["position_center_steps"] = "0";
  EXPECT_EQ(init_hw(hw2, info2), CallbackReturn::SUCCESS);

  // boundary: 4095 succeeds
  sts_hardware_interface::STSHardwareInterface hw3;
  auto info3 = make_valid_position_motor_info();
  info3.joints[0].parameters["position_center_steps"] = "4095";
  EXPECT_EQ(init_hw(hw3, info3), CallbackReturn::SUCCESS);
}

/** @brief out of range (> 4095) */
TEST(HardwareInterfaceInitTest, PositionCenterStepsInvalidValues) {
  sts_hardware_interface::STSHardwareInterface hw1;
  auto info1 = make_valid_position_motor_info();
  info1.joints[0].parameters["position_center_steps"] = "5000";
  EXPECT_EQ(init_hw(hw1, info1), CallbackReturn::ERROR);

  // negative value
  sts_hardware_interface::STSHardwareInterface hw2;
  auto info2 = make_valid_position_motor_info();
  info2.joints[0].parameters["position_center_steps"] = "-1";
  EXPECT_EQ(init_hw(hw2, info2), CallbackReturn::ERROR);

  // non-numeric string
  sts_hardware_interface::STSHardwareInterface hw3;
  auto info3 = make_valid_position_motor_info();
  info3.joints[0].parameters["position_center_steps"] = "abc";
  EXPECT_EQ(init_hw(hw3, info3), CallbackReturn::ERROR);
}

/** @brief velocity mode (1): succeeds with warning */
TEST(HardwareInterfaceInitTest, PositionCenterStepsIgnoredInNonServoModes) {
  sts_hardware_interface::STSHardwareInterface hw1;
  auto info1 = make_valid_single_motor_info("/dev/ttyACM0", "1", "1");
  info1.joints[0].parameters["position_center_steps"] = "2048";
  EXPECT_EQ(init_hw(hw1, info1), CallbackReturn::SUCCESS);

  // PWM mode (2): succeeds with warning
  sts_hardware_interface::STSHardwareInterface hw2;
  auto info2 = make_valid_effort_motor_info();
  info2.joints[0].parameters["position_center_steps"] = "2048";
  EXPECT_EQ(init_hw(hw2, info2), CallbackReturn::SUCCESS);
}

// ---- on_init: initial_position validation ----

/** @brief a finite value inside the limits succeeds in position mode, including exactly on a limit */
TEST(HardwareInterfaceInitTest, InitialPositionValidValues) {
  sts_hardware_interface::STSHardwareInterface hw1;
  auto info1 = make_valid_position_motor_info();
  info1.joints[0].parameters["initial_position"] = "0.5";
  EXPECT_EQ(init_hw(hw1, info1), CallbackReturn::SUCCESS);

  sts_hardware_interface::STSHardwareInterface hw2;
  auto info2 = make_valid_position_motor_info();
  info2.joints[0].parameters["min_position"] = "-1.0";
  info2.joints[0].parameters["max_position"] = "1.0";
  info2.joints[0].parameters["initial_position"] = "1.0";
  EXPECT_EQ(init_hw(hw2, info2), CallbackReturn::SUCCESS);
}

/** @brief non-numeric, non-finite and out-of-limits values fail */
TEST(HardwareInterfaceInitTest, InitialPositionInvalidValues) {
  for (const char * bad : {"abc", "nan", "inf"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_position_motor_info();
    info.joints[0].parameters["initial_position"] = bad;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR) << "initial_position=" << bad;
  }

  // outside min_position/max_position, on either side
  for (const char * outside : {"1.5", "-1.5"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_position_motor_info();
    info.joints[0].parameters["min_position"] = "-1.0";
    info.joints[0].parameters["max_position"] = "1.0";
    info.joints[0].parameters["initial_position"] = outside;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR) << "initial_position=" << outside;
  }
}

/** @brief without min_position/max_position there is no range to check, so any finite value is accepted */
TEST(HardwareInterfaceInitTest, InitialPositionUncheckedWithoutLimits) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_position_motor_info();
  info.joints[0].parameters.erase("min_position");
  info.joints[0].parameters.erase("max_position");
  info.joints[0].parameters["initial_position"] = "100.0";
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
}

/** @brief with only one limit set, the other keeps its default (min 0.0, max 2π) and the check uses it */
TEST(HardwareInterfaceInitTest, InitialPositionCheckedAgainstDefaultOfTheOtherLimit) {
  sts_hardware_interface::STSHardwareInterface hw1;
  auto info1 = make_valid_position_motor_info();
  info1.joints[0].parameters.erase("min_position");
  info1.joints[0].parameters["max_position"] = "1.0";
  info1.joints[0].parameters["initial_position"] = "-0.5";  // below the default min of 0.0
  EXPECT_EQ(init_hw(hw1, info1), CallbackReturn::ERROR);

  sts_hardware_interface::STSHardwareInterface hw2;
  auto info2 = make_valid_position_motor_info();
  info2.joints[0].parameters.erase("min_position");
  info2.joints[0].parameters["max_position"] = "1.0";
  info2.joints[0].parameters["initial_position"] = "0.5";
  EXPECT_EQ(init_hw(hw2, info2), CallbackReturn::SUCCESS);
}

/** @brief velocity (1) and PWM (2) modes ignore it with a warning, even a bad value */
TEST(HardwareInterfaceInitTest, InitialPositionIgnoredInNonServoModes) {
  sts_hardware_interface::STSHardwareInterface hw1;
  auto info1 = make_valid_single_motor_info("/dev/ttyACM0", "1", "1");
  info1.joints[0].parameters["initial_position"] = "0.5";
  EXPECT_EQ(init_hw(hw1, info1), CallbackReturn::SUCCESS);

  sts_hardware_interface::STSHardwareInterface hw2;
  auto info2 = make_valid_effort_motor_info();
  info2.joints[0].parameters["initial_position"] = "abc";
  EXPECT_EQ(init_hw(hw2, info2), CallbackReturn::SUCCESS);
}

// ---- on_export_state_interfaces ----

/** @brief Each joint always exports exactly 7 state interfaces with the correct names */
TEST(HardwareInterfaceExportTest, StateInterfaces) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info();
  ASSERT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);

  auto state_ifaces = hw.on_export_state_interfaces();
  EXPECT_EQ(state_ifaces.size(), 7u);

  std::vector<std::string> names;
  for (const auto & iface : state_ifaces) {
    names.push_back(iface->get_interface_name());
  }
  for (const auto & expected : {"position", "velocity", "effort", "voltage", "temperature", "current", "is_moving"}) {
    EXPECT_NE(std::find(names.begin(), names.end(), expected), names.end()) << "Missing: " << expected;
  }
}

// ---- on_export_command_interfaces ----

/** @brief Mode 1: velocity + acceleration = 2 command interfaces with correct names */
TEST(HardwareInterfaceExportTest, CommandInterfacesVelocityMode) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info();
  ASSERT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);

  auto cmd_ifaces = hw.on_export_command_interfaces();
  EXPECT_EQ(cmd_ifaces.size(), 2u);

  std::vector<std::string> names;
  for (const auto & iface : cmd_ifaces) {
    names.push_back(iface->get_interface_name());
  }
  EXPECT_NE(std::find(names.begin(), names.end(), "velocity"), names.end());
  EXPECT_NE(std::find(names.begin(), names.end(), "acceleration"), names.end());
}

/// Read the current value of a named command interface of an initialised hardware interface.
static double get_cmd_value(
  std::vector<hardware_interface::CommandInterface::SharedPtr> & ifaces, const std::string & name)
{
  for (auto & iface : ifaces) {
    if (iface->get_interface_name() == name) {
      double v = -1.0;
      (void)iface->get_value(v, true);
      return v;
    }
  }
  ADD_FAILURE() << "command interface not found: " << name;
  return -1.0;
}

/** @brief Servo acceleration defaults to non zero */
TEST(HardwareInterfaceExportTest, ServoAccelerationDefaultsToNonZero) {
  // Position-mode joints must not start at ACC=0: the servo then ignores the commanded Speed.
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_servo_info_with_vel_acc();
  ASSERT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
  auto cmd_ifaces = hw.on_export_command_interfaces();
  ASSERT_EQ(hw.on_configure(rclcpp_lifecycle::State(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured")),
    CallbackReturn::SUCCESS);
  EXPECT_NEAR(get_cmd_value(cmd_ifaces, "acceleration"), 100.0, 1e-9);
}

/** @brief Velocity acceleration defaults to zero */
TEST(HardwareInterfaceExportTest, VelocityAccelerationDefaultsToZero) {
  // Wheel joints keep ACC=0; their proportional-ACC scaling relies on it during steady cruise.
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info();
  ASSERT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
  auto cmd_ifaces = hw.on_export_command_interfaces();
  ASSERT_EQ(hw.on_configure(rclcpp_lifecycle::State(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured")),
    CallbackReturn::SUCCESS);
  EXPECT_NEAR(get_cmd_value(cmd_ifaces, "acceleration"), 0.0, 1e-9);
}

/** @brief Command interfaces position mode */
TEST(HardwareInterfaceExportTest, CommandInterfacesPositionMode) {
  // Mode 0 with position-only URDF (make_valid_position_motor_info) → 1 command interface
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_position_motor_info();
  ASSERT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);

  auto cmd_ifaces = hw.on_export_command_interfaces();
  EXPECT_EQ(cmd_ifaces.size(), 1u);
}

/** @brief Mode 2: effort = 1 command interface */
TEST(HardwareInterfaceExportTest, CommandInterfacesEffortMode) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_effort_motor_info();
  ASSERT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);

  auto cmd_ifaces = hw.on_export_command_interfaces();
  EXPECT_EQ(cmd_ifaces.size(), 1u);
}

// ---- on_configure / on_activate / on_deactivate / on_cleanup ----

class HardwareInterfaceLifecycleTest : public ::testing::Test {
protected:
  void SetUp() override {
    hw_ = std::make_unique<sts_hardware_interface::STSHardwareInterface>();
    info_ = make_valid_single_motor_info();
    ASSERT_EQ(init_hw(*hw_, info_), CallbackReturn::SUCCESS);
  }

  std::unique_ptr<sts_hardware_interface::STSHardwareInterface> hw_;
  hardware_interface::HardwareInfo info_{};
};

/** @brief on_configure creates node + service (mock mode skips serial port) */
TEST_F(HardwareInterfaceLifecycleTest, ConfigureSucceeds) {
  rclcpp_lifecycle::State state(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  EXPECT_EQ(hw_->on_configure(state), CallbackReturn::SUCCESS);
}

/** @brief Activate after configure succeeds */
TEST_F(HardwareInterfaceLifecycleTest, ActivateAfterConfigureSucceeds) {
  rclcpp_lifecycle::State unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  rclcpp_lifecycle::State inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");

  ASSERT_EQ(hw_->on_configure(unconfigured), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw_->on_activate(inactive), CallbackReturn::SUCCESS);
}

/** @brief Deactivate after activate succeeds */
TEST_F(HardwareInterfaceLifecycleTest, DeactivateAfterActivateSucceeds) {
  rclcpp_lifecycle::State unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  rclcpp_lifecycle::State inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
  rclcpp_lifecycle::State active(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");

  ASSERT_EQ(hw_->on_configure(unconfigured), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw_->on_activate(inactive), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw_->on_deactivate(active), CallbackReturn::SUCCESS);
}

/** @brief Cleanup resets resources */
TEST_F(HardwareInterfaceLifecycleTest, CleanupResetsResources) {
  rclcpp_lifecycle::State unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  rclcpp_lifecycle::State inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");

  ASSERT_EQ(hw_->on_configure(unconfigured), CallbackReturn::SUCCESS);
  // on_cleanup resets service_ and node_ to nullptr without crashing
  EXPECT_EQ(hw_->on_cleanup(inactive), CallbackReturn::SUCCESS);
}

// ---- mock read/write behavior ----

class HardwareInterfaceMockTest : public ::testing::Test {
protected:
  void SetUp() override {
    hw_ = std::make_unique<sts_hardware_interface::STSHardwareInterface>();
    info_ = make_info();
    ASSERT_EQ(init_hw(*hw_, info_), CallbackReturn::SUCCESS);

    // Export interfaces BEFORE configure (they point into hw_'s internal storage)
    state_ifaces_ = hw_->on_export_state_interfaces();
    cmd_ifaces_ = hw_->on_export_command_interfaces();

    rclcpp_lifecycle::State unconfigured(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
    rclcpp_lifecycle::State inactive(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");

    ASSERT_EQ(hw_->on_configure(unconfigured), CallbackReturn::SUCCESS);
    ASSERT_EQ(hw_->on_activate(inactive), CallbackReturn::SUCCESS);
  }

  void TearDown() override {
    rclcpp_lifecycle::State active(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");
    rclcpp_lifecycle::State inactive(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
    hw_->on_deactivate(active);
    hw_->on_cleanup(inactive);
  }

  // Joint configuration under test; derived fixtures override this.
  virtual hardware_interface::HardwareInfo make_info() { return make_valid_single_motor_info(); }

  // Find a command interface by interface name
  hardware_interface::CommandInterface * find_cmd(const std::string & name) {
    for (auto & iface : cmd_ifaces_) {
      if (iface->get_interface_name() == name) return iface.get();
    }
    return nullptr;
  }

  // Find a state interface by interface name
  const hardware_interface::StateInterface * find_state(const std::string & name) {
    for (auto & iface : state_ifaces_) {
      if (iface->get_interface_name() == name) return iface.get();
    }
    return nullptr;
  }

  std::unique_ptr<sts_hardware_interface::STSHardwareInterface> hw_;
  hardware_interface::HardwareInfo info_{};
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> state_ifaces_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> cmd_ifaces_;
};

/** @brief Read succeeds */
TEST_F(HardwareInterfaceMockTest, ReadSucceeds) {
  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration d(0, 0);
  EXPECT_EQ(hw_->read(t, d), return_type::OK);
}

/** @brief Write succeeds */
TEST_F(HardwareInterfaceMockTest, WriteSucceeds) {
  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration d(0, 0);
  EXPECT_EQ(hw_->write(t, d), return_type::OK);
}

/** @brief After activation, position state should be a valid double (not NaN) */
TEST_F(HardwareInterfaceMockTest, InitialPositionStateIsValid) {
  auto * pos_state = find_state("position");
  ASSERT_NE(pos_state, nullptr);
  double pos_value = 0.0;
  (void)pos_state->get_value(pos_value, true);
  EXPECT_FALSE(std::isnan(pos_value));
}

/** @brief Set a non-zero velocity command; position should change after read/write cycle */
TEST_F(HardwareInterfaceMockTest, MockVelocityCommandChangesPosition) {
  auto * vel_cmd = find_cmd("velocity");
  auto * pos_state = find_state("position");
  ASSERT_NE(vel_cmd, nullptr);
  ASSERT_NE(pos_state, nullptr);

  (void)vel_cmd->set_value(1.0);  // 1 rad/s

  double initial_position = 0.0;
  (void)pos_state->get_value(initial_position, true);

  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration dt(0, static_cast<int32_t>(0.1e9));  // 100 ms

  hw_->write(t, dt);
  hw_->read(t, dt);

  // Position should have changed from the initial value
  double final_position = 0.0;
  (void)pos_state->get_value(final_position, true);
  EXPECT_NE(final_position, initial_position);
}

/** @brief With zero velocity, position should remain unchanged */
TEST_F(HardwareInterfaceMockTest, ZeroVelocityCommandHoldsPosition) {
  auto * vel_cmd = find_cmd("velocity");
  auto * pos_state = find_state("position");
  ASSERT_NE(vel_cmd, nullptr);
  ASSERT_NE(pos_state, nullptr);

  (void)vel_cmd->set_value(0.0);
  double initial_position = 0.0;
  (void)pos_state->get_value(initial_position, true);

  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration dt(0, static_cast<int32_t>(0.1e9));

  hw_->write(t, dt);
  hw_->read(t, dt);

  double pos_value = 0.0;
  (void)pos_state->get_value(pos_value, true);
  EXPECT_NEAR(pos_value, initial_position, 1e-9);
}

// ============================================================
// Additional lifecycle: on_shutdown (uses HardwareInterfaceLifecycleTest)
// ============================================================

/** @brief Shutdown succeeds in any state */
TEST_F(HardwareInterfaceLifecycleTest, ShutdownSucceedsInAnyState) {
  rclcpp_lifecycle::State unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  rclcpp_lifecycle::State inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
  rclcpp_lifecycle::State active(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");

  // Without configure
  EXPECT_EQ(hw_->on_shutdown(unconfigured), CallbackReturn::SUCCESS);

  // After configure
  {
    sts_hardware_interface::STSHardwareInterface hw;
    ASSERT_EQ(init_hw(hw, info_), CallbackReturn::SUCCESS);
    ASSERT_EQ(hw.on_configure(unconfigured), CallbackReturn::SUCCESS);
    EXPECT_EQ(hw.on_shutdown(inactive), CallbackReturn::SUCCESS);
  }

  // After activate
  {
    sts_hardware_interface::STSHardwareInterface hw;
    ASSERT_EQ(init_hw(hw, info_), CallbackReturn::SUCCESS);
    ASSERT_EQ(hw.on_configure(unconfigured), CallbackReturn::SUCCESS);
    ASSERT_EQ(hw.on_activate(inactive), CallbackReturn::SUCCESS);
    EXPECT_EQ(hw.on_shutdown(active), CallbackReturn::SUCCESS);
  }
}

// ============================================================
// Additional lifecycle: on_error (uses HardwareInterfaceLifecycleTest)
// ============================================================

/** @brief On error succeeds regardless of state */
TEST_F(HardwareInterfaceLifecycleTest, OnErrorSucceedsRegardlessOfState) {
  rclcpp_lifecycle::State unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  rclcpp_lifecycle::State inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
  rclcpp_lifecycle::State active(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");

  // Before configure
  EXPECT_EQ(hw_->on_error(unconfigured), CallbackReturn::SUCCESS);

  // After activate
  {
    sts_hardware_interface::STSHardwareInterface hw;
    ASSERT_EQ(init_hw(hw, info_), CallbackReturn::SUCCESS);
    ASSERT_EQ(hw.on_configure(unconfigured), CallbackReturn::SUCCESS);
    ASSERT_EQ(hw.on_activate(inactive), CallbackReturn::SUCCESS);
    EXPECT_EQ(hw.on_error(active), CallbackReturn::SUCCESS);
  }
}

// ============================================================
// Deactivate state clearing (via HardwareInterfaceMockTest fixture)
// on_deactivate in mock mode: zeros hw_state_velocity_ and hw_state_effort_
// ============================================================

/** @brief Deactivate clears motion states */
TEST_F(HardwareInterfaceMockTest, DeactivateClearsMotionStates) {
  auto * vel_cmd     = find_cmd("velocity");
  auto * vel_state   = find_state("velocity");
  auto * effort_state = find_state("effort");
  ASSERT_NE(vel_cmd, nullptr);
  ASSERT_NE(vel_state, nullptr);
  ASSERT_NE(effort_state, nullptr);

  // Drive both velocity and effort states to non-zero
  (void)vel_cmd->set_value(2.0);
  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration d(0, 0);
  hw_->write(t, d);
  hw_->read(t, d);

  double vel_val = 0.0, eff_val = 0.0;
  (void)vel_state->get_value(vel_val, true);
  (void)effort_state->get_value(eff_val, true);
  ASSERT_NE(vel_val, 0.0) << "Pre-condition: velocity state must be non-zero before deactivate";
  ASSERT_NE(eff_val, 0.0) << "Pre-condition: effort state must be non-zero before deactivate";

  rclcpp_lifecycle::State active(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");
  ASSERT_EQ(hw_->on_deactivate(active), CallbackReturn::SUCCESS);

  (void)vel_state->get_value(vel_val, true);
  (void)effort_state->get_value(eff_val, true);
  EXPECT_NEAR(vel_val, 0.0, 1e-9);
  EXPECT_NEAR(eff_val, 0.0, 1e-9);
}

// ============================================================
// Simulated state values — zero velocity produces baseline readings
// ============================================================

/** @brief Is moving reflects velocity threshold */
TEST_F(HardwareInterfaceMockTest, IsMovingReflectsVelocityThreshold) {
  auto * vel_cmd  = find_cmd("velocity");
  auto * is_moving = find_state("is_moving");
  ASSERT_NE(vel_cmd, nullptr);
  ASSERT_NE(is_moving, nullptr);

  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration d(0, 0);
  double val = -1.0;

  // Zero velocity (default) → not moving
  (void)vel_cmd->set_value(0.0);
  hw_->write(t, d);
  hw_->read(t, d);
  (void)is_moving->get_value(val, true);
  EXPECT_NEAR(val, 0.0, 1e-9) << "Zero velocity should not be moving";

  // Above threshold (1.0 rad/s > 0.01) → moving
  (void)vel_cmd->set_value(1.0);
  hw_->write(t, d);
  hw_->read(t, d);
  (void)is_moving->get_value(val, true);
  EXPECT_NEAR(val, 1.0, 1e-9) << "1.0 rad/s should be moving";

  // Below threshold (0.005 rad/s < 0.01) → not moving
  (void)vel_cmd->set_value(0.005);
  hw_->write(t, d);
  hw_->read(t, d);
  (void)is_moving->get_value(val, true);
  EXPECT_NEAR(val, 0.0, 1e-9) << "0.005 rad/s (below threshold) should not be moving";
}

/** @brief Zero velocity produces baseline sensors */
TEST_F(HardwareInterfaceMockTest, ZeroVelocityProducesBaselineSensors) {
  // Zero velocity → no load → baseline voltage (12.0V), temperature (25°C), zero current
  auto * voltage  = find_state("voltage");
  auto * temp     = find_state("temperature");
  auto * current  = find_state("current");
  ASSERT_NE(voltage, nullptr);
  ASSERT_NE(temp, nullptr);
  ASSERT_NE(current, nullptr);

  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration d(0, 0);
  hw_->write(t, d);
  hw_->read(t, d);

  double v = 0.0, tmp = 0.0, cur = -1.0;
  (void)voltage->get_value(v, true);
  (void)temp->get_value(tmp, true);
  (void)current->get_value(cur, true);
  EXPECT_NEAR(v, 12.0, 1e-6);
  EXPECT_NEAR(tmp, 25.0, 1e-6);
  EXPECT_NEAR(cur, 0.0, 1e-9);
}

/** @brief Non zero velocity drives all sensor states */
TEST_F(HardwareInterfaceMockTest, NonZeroVelocityDrivesAllSensorStates) {
  // Non-zero velocity → simulated load → voltage drops, temperature rises, current and effort > 0
  auto * vel_cmd  = find_cmd("velocity");
  auto * voltage  = find_state("voltage");
  auto * temp     = find_state("temperature");
  auto * current  = find_state("current");
  auto * effort   = find_state("effort");
  ASSERT_NE(vel_cmd, nullptr);
  ASSERT_NE(voltage, nullptr);
  ASSERT_NE(temp, nullptr);
  ASSERT_NE(current, nullptr);
  ASSERT_NE(effort, nullptr);

  (void)vel_cmd->set_value(1.0);
  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration d(0, 0);
  hw_->write(t, d);
  hw_->read(t, d);

  double v = 0.0, tmp = 0.0, cur = 0.0, eff = 0.0;
  (void)voltage->get_value(v, true);
  (void)temp->get_value(tmp, true);
  (void)current->get_value(cur, true);
  (void)effort->get_value(eff, true);
  EXPECT_LT(v, 12.0);
  EXPECT_GT(tmp, 25.0);
  EXPECT_GT(cur, 0.0);
  EXPECT_NE(eff, 0.0);
}

// ============================================================
// Emergency stop via service call
//
// read() internally calls rclcpp::spin_some(node_), allowing service
// callbacks on the hardware interface's ROS node to be processed without
// direct access to the private node pointer.
// ============================================================

class HardwareInterfaceEmergencyStopTest : public HardwareInterfaceMockTest
{
protected:
  void SetUp() override
  {
    HardwareInterfaceMockTest::SetUp();
    client_node_ = rclcpp::Node::make_shared("test_estop_client_node");
    estop_client_ = client_node_->create_client<std_srvs::srv::SetBool>("/emergency_stop");
  }

  void TearDown() override
  {
    estop_client_.reset();
    client_node_.reset();
    HardwareInterfaceMockTest::TearDown();
  }

  /// Call /emergency_stop with activate=true/false, wait for service response.
  /// Spins client_node_ and hw_'s internal node (via hw_->read()) in a loop
  /// until the future resolves or ~500 ms elapses.
  bool call_estop(bool activate)
  {
    auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
    req->data = activate;
    auto future = estop_client_->async_send_request(req);

    rclcpp::Time t(0, 0, RCL_ROS_TIME);
    rclcpp::Duration d(0, 0);
    for (int i = 0; i < 50; ++i) {
      rclcpp::spin_some(client_node_);
      hw_->read(t, d);  // internally calls rclcpp::spin_some(node_)
      if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
        return future.get()->success;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;  // timed out
  }

  std::shared_ptr<rclcpp::Node> client_node_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr estop_client_;
};

/** @brief Service is available after configure; activate and release both succeed */
TEST_F(HardwareInterfaceEmergencyStopTest, EmergencyStopServiceFlow) {
  ASSERT_TRUE(estop_client_->wait_for_service(std::chrono::seconds(5)));
  EXPECT_TRUE(call_estop(true));   // activate
  EXPECT_TRUE(call_estop(false));  // release
}

/** @brief After emergency stop, write() clears velocity command → is_moving = 0 */
TEST_F(HardwareInterfaceEmergencyStopTest, EmergencyStopClearsMotionState) {
  ASSERT_TRUE(estop_client_->wait_for_service(std::chrono::seconds(5)));

  auto * vel_cmd   = find_cmd("velocity");
  auto * is_moving = find_state("is_moving");
  ASSERT_NE(vel_cmd, nullptr);
  ASSERT_NE(is_moving, nullptr);

  (void)vel_cmd->set_value(2.0);
  ASSERT_TRUE(call_estop(true));

  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration d(0, 0);
  hw_->write(t, d);   // activates stop → clears velocity command
  hw_->read(t, d);    // velocity state and command are both 0 → is_moving = 0

  double vel_val = 999.0, is_moving_val = -1.0;
  (void)vel_cmd->get_value(vel_val, true);
  (void)is_moving->get_value(is_moving_val, true);
  EXPECT_NEAR(vel_val, 0.0, 1e-9);
  EXPECT_NEAR(is_moving_val, 0.0, 1e-9);
}

/** @brief After releasing emergency stop, commands are no longer cleared by write() */
TEST_F(HardwareInterfaceEmergencyStopTest, EmergencyStopReleaseAllowsVelocityCommand) {
  ASSERT_TRUE(estop_client_->wait_for_service(std::chrono::seconds(5)));

  auto * vel_cmd = find_cmd("velocity");
  ASSERT_NE(vel_cmd, nullptr);

  ASSERT_TRUE(call_estop(true));

  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration d(0, 0);
  hw_->write(t, d);  // activates emergency stop, clears commands

  // Release emergency stop
  ASSERT_TRUE(call_estop(false));

  // Write once to transition emergency_stop_active_ to false
  hw_->write(t, d);

  // Set a velocity command after release; write() must not clear it
  (void)vel_cmd->set_value(3.0);
  hw_->write(t, d);

  double vel_val = 0.0;
  (void)vel_cmd->get_value(vel_val, true);
  EXPECT_NEAR(vel_val, 3.0, 1e-9);
}

/** @brief Emergency stop leaves acceleration unchanged */
TEST_F(HardwareInterfaceEmergencyStopTest, EmergencyStopLeavesAccelerationUnchanged) {
  ASSERT_TRUE(estop_client_->wait_for_service(std::chrono::seconds(5)));

  auto * acc_cmd = find_cmd("acceleration");
  ASSERT_NE(acc_cmd, nullptr);
  (void)acc_cmd->set_value(42.0);

  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration d(0, 0);
  ASSERT_TRUE(call_estop(true));
  hw_->write(t, d);  // emergency stop clears motion commands

  double acc_val = 0.0;
  (void)acc_cmd->get_value(acc_val, true);
  EXPECT_NEAR(acc_val, 42.0, 1e-9);
}

/// Same emergency-stop fixture, but with a position-mode joint that declares acceleration.
class HardwareInterfaceServoEmergencyStopTest : public HardwareInterfaceEmergencyStopTest
{
protected:
  hardware_interface::HardwareInfo make_info() override { return make_servo_info_with_vel_acc(); }
};

/** @brief Emergency stop keeps servo default acceleration */
TEST_F(HardwareInterfaceServoEmergencyStopTest, EmergencyStopKeepsServoDefaultAcceleration) {
  ASSERT_TRUE(estop_client_->wait_for_service(std::chrono::seconds(5)));

  auto * acc_cmd = find_cmd("acceleration");
  ASSERT_NE(acc_cmd, nullptr);

  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration d(0, 0);
  ASSERT_TRUE(call_estop(true));
  hw_->write(t, d);
  ASSERT_TRUE(call_estop(false));
  hw_->write(t, d);

  double acc_val = 0.0;
  (void)acc_cmd->get_value(acc_val, true);
  EXPECT_NEAR(acc_val, 100.0, 1e-9);
}

// ============================================================
// Multi-joint tests
// ============================================================

class HardwareInterfaceMultiJointTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    hw_ = std::make_unique<sts_hardware_interface::STSHardwareInterface>();
    info_ = make_two_motor_info();
    ASSERT_EQ(init_hw(*hw_, info_), CallbackReturn::SUCCESS);
    state_ifaces_ = hw_->on_export_state_interfaces();
    cmd_ifaces_ = hw_->on_export_command_interfaces();
  }

  std::unique_ptr<sts_hardware_interface::STSHardwareInterface> hw_;
  hardware_interface::HardwareInfo info_{};
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> state_ifaces_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> cmd_ifaces_;
};

/** @brief 2 joints × 7 state interfaces = 14; command interfaces: 2 + 1 = 3 */
TEST_F(HardwareInterfaceMultiJointTest, AllInterfacesPresent) {
  EXPECT_EQ(state_ifaces_.size(), 14u);
  EXPECT_EQ(cmd_ifaces_.size(), 3u);

  const std::vector<std::string> expected_types = {
    "position", "velocity", "effort", "voltage", "temperature", "current", "is_moving"
  };
  const std::vector<std::string> expected_joints = {"wheel_joint", "arm_joint"};

  for (const auto & joint_name : expected_joints) {
    for (const auto & iface_type : expected_types) {
      bool found = false;
      for (const auto & si : state_ifaces_) {
        if (si->get_prefix_name() == joint_name && si->get_interface_name() == iface_type) {
          found = true;
          break;
        }
      }
      EXPECT_TRUE(found) << "Missing: " << joint_name << "/" << iface_type;
    }
  }
}

/** @brief Full lifecycle succeeds */
TEST_F(HardwareInterfaceMultiJointTest, FullLifecycleSucceeds) {
  rclcpp_lifecycle::State unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  rclcpp_lifecycle::State inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
  rclcpp_lifecycle::State active(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");

  EXPECT_EQ(hw_->on_configure(unconfigured), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw_->on_activate(inactive), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw_->on_deactivate(active), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw_->on_cleanup(inactive), CallbackReturn::SUCCESS);
}

/** @brief Read write succeed for both joints */
TEST_F(HardwareInterfaceMultiJointTest, ReadWriteSucceedForBothJoints) {
  rclcpp_lifecycle::State unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  rclcpp_lifecycle::State inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
  rclcpp_lifecycle::State active(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");

  ASSERT_EQ(hw_->on_configure(unconfigured), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw_->on_activate(inactive), CallbackReturn::SUCCESS);

  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration d(0, 0);
  EXPECT_EQ(hw_->read(t, d), return_type::OK);
  EXPECT_EQ(hw_->write(t, d), return_type::OK);

  hw_->on_deactivate(active);
  hw_->on_cleanup(inactive);
}

/** @brief Shutdown succeeds */
TEST_F(HardwareInterfaceMultiJointTest, ShutdownSucceeds) {
  rclcpp_lifecycle::State unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  ASSERT_EQ(hw_->on_configure(unconfigured), CallbackReturn::SUCCESS);
  rclcpp_lifecycle::State inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
  EXPECT_EQ(hw_->on_shutdown(inactive), CallbackReturn::SUCCESS);
}

// ============================================================
// on_init: additional validation gaps — invalid string inputs
// ============================================================

/** @brief Missing motor id returns error */
TEST(HardwareInterfaceInitTest, MissingMotorIdReturnsError) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info();
  info.joints[0].parameters.erase("motor_id");
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR);
}

/** @brief Non-numeric string for a hardware-level parameter → RETURN_ERROR */
TEST(HardwareInterfaceInitTest, InvalidHardwareParameterStringReturnsError) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info();
  info.hardware_parameters["baud_rate"] = "not_a_number";
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR);
}

/** @brief Non-numeric string for a joint-level parameter → RETURN_ERROR */
TEST(HardwareInterfaceInitTest, InvalidJointParameterStringReturnsError) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info();
  info.joints[0].parameters["min_position"] = "not_a_number";
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR);
}

/** @brief max_velocity > 0 → sets joints_[i].has_velocity_limits = true, returns SUCCESS */
TEST(HardwareInterfaceInitTest, ValidMaxVelocitySetsLimitSucceeds) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info();
  info.joints[0].parameters["max_velocity"] = "5.0";
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
}

/** @brief max_effort in (0, 1] → sets joints_[i].has_effort_limits = true, returns SUCCESS */
TEST(HardwareInterfaceInitTest, ValidMaxEffortSetsLimitSucceeds) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_effort_motor_info();
  info.joints[0].parameters["max_effort"] = "0.5";
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
}

/** @brief No operating_mode parameter → defaults to MODE_VELOCITY via else branch */
TEST(HardwareInterfaceInitTest, DefaultOperatingModeUsesVelocityMode) {
  sts_hardware_interface::STSHardwareInterface hw;
  hardware_interface::HardwareInfo info{};
  info.hardware_parameters["serial_port"] = "/dev/ttyACM0";
  info.hardware_parameters["enable_mock_mode"] = "true";

  hardware_interface::ComponentInfo joint{};
  joint.name = "default_mode_joint";
  joint.parameters["motor_id"] = "5";
  // No operating_mode key — triggers the else branch (line 169-171 in source)
  hardware_interface::InterfaceInfo v, a;
  v.name = "velocity";
  a.name = "acceleration";
  joint.command_interfaces.push_back(v);
  joint.command_interfaces.push_back(a);
  info.joints.push_back(joint);

  EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
}

// ============================================================
// on_activate with reset_states_on_activate = false
// ============================================================

/** @brief Activate with reset disabled succeeds */
TEST(HardwareInterfaceActivateResetTest, ActivateWithResetDisabledSucceeds) {
  // reset_states_on_activate = false → skips zeroing states, logs "preserving" message
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info();
  info.hardware_parameters["reset_states_on_activate"] = "false";
  ASSERT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);

  rclcpp_lifecycle::State unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  rclcpp_lifecycle::State inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
  ASSERT_EQ(hw.on_configure(unconfigured), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw.on_activate(inactive), CallbackReturn::SUCCESS);
}

// ============================================================
// hold_position_on_activate
// ============================================================

namespace
{
/// Run a servo joint to 0.5 rad, set its position command to `cmd_before`, re-activate with the
/// given parameters, and return the position command afterwards. An empty `hold_param` leaves
/// hold_position_on_activate unset (default).
double position_command_after_reactivate(
  const std::string & hold_param, const std::string & reset_param = "false",
  double cmd_before = 0.0)
{
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_servo_info_with_vel_acc();
  info.hardware_parameters["reset_states_on_activate"] = reset_param;
  if (!hold_param.empty()) {
    info.hardware_parameters["hold_position_on_activate"] = hold_param;
  }
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
  auto state_ifaces = hw.on_export_state_interfaces();  // the framework always exports both
  auto cmd_ifaces = hw.on_export_command_interfaces();

  rclcpp_lifecycle::State unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  rclcpp_lifecycle::State inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
  EXPECT_EQ(hw.on_configure(unconfigured), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw.on_activate(inactive), CallbackReturn::SUCCESS);

  hardware_interface::CommandInterface * pos_cmd = nullptr;
  for (auto & iface : cmd_ifaces) {
    if (iface->get_interface_name() == "position") {pos_cmd = iface.get();}
  }
  EXPECT_NE(pos_cmd, nullptr);
  if (pos_cmd == nullptr) {return -1.0;}

  // Mock servo with no velocity command reaches its target in one read().
  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration d(0, 0);
  (void)pos_cmd->set_value(0.5);
  hw.read(t, d);   // state -> 0.5 rad
  (void)pos_cmd->set_value(cmd_before);

  EXPECT_EQ(hw.on_activate(inactive), CallbackReturn::SUCCESS);

  double v = -1.0;
  (void)pos_cmd->get_value(v, true);
  return v;
}
}  // namespace

/** @brief State is preserved (reset off) at 0.5 rad, so the command must follow it */
TEST(HardwareInterfaceHoldPositionTest, HoldEnabledSeedsCommandFromState) {
  EXPECT_NEAR(position_command_after_reactivate("true"), 0.5, 1e-9);
}

/** @brief Hold enabled overwrites astale command */
TEST(HardwareInterfaceHoldPositionTest, HoldEnabledOverwritesAStaleCommand) {
  // A non-zero command from before the re-activation is replaced by the state, not kept.
  EXPECT_NEAR(position_command_after_reactivate("true", "false", 0.3), 0.5, 1e-9);
}

/** @brief Hold is independent of state reset */
TEST(HardwareInterfaceHoldPositionTest, HoldIsIndependentOfStateReset) {
  // reset_states_on_activate=true zeroes the state, so the seeded command is 0.0 - the stale
  // 0.3 command must still be replaced.
  EXPECT_NEAR(position_command_after_reactivate("true", "true", 0.3), 0.0, 1e-9);
}

/** @brief Disabled by default leaves command untouched */
TEST(HardwareInterfaceHoldPositionTest, DisabledByDefaultLeavesCommandUntouched) {
  EXPECT_NEAR(position_command_after_reactivate("", "false", 0.3), 0.3, 1e-9);
}

/** @brief Explicit false leaves command untouched */
TEST(HardwareInterfaceHoldPositionTest, ExplicitFalseLeavesCommandUntouched) {
  EXPECT_NEAR(position_command_after_reactivate("false", "false", 0.3), 0.3, 1e-9);
}

/** @brief Velocity joint command is not affected */
TEST(HardwareInterfaceHoldPositionTest, VelocityJointCommandIsNotAffected) {
  // Only position-mode joints are seeded; a velocity joint's command must survive activation.
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info();
  info.hardware_parameters["hold_position_on_activate"] = "true";
  ASSERT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
  auto cmd_ifaces = hw.on_export_command_interfaces();

  rclcpp_lifecycle::State unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  rclcpp_lifecycle::State inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
  ASSERT_EQ(hw.on_configure(unconfigured), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(inactive), CallbackReturn::SUCCESS);

  for (auto & iface : cmd_ifaces) {
    if (iface->get_interface_name() == "velocity") {
      (void)iface->set_value(2.0);
    }
  }
  ASSERT_EQ(hw.on_activate(inactive), CallbackReturn::SUCCESS);
  for (auto & iface : cmd_ifaces) {
    if (iface->get_interface_name() == "velocity") {
      double v = 0.0;
      (void)iface->get_value(v, true);
      EXPECT_NEAR(v, 2.0, 1e-9);
    }
  }
}

// ============================================================
// PWM mode mock read: effort command drives velocity and position
// ============================================================

class HardwareInterfacePwmMockTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    hw_ = std::make_unique<sts_hardware_interface::STSHardwareInterface>();
    info_ = make_valid_effort_motor_info();
    ASSERT_EQ(init_hw(*hw_, info_), CallbackReturn::SUCCESS);
    state_ifaces_ = hw_->on_export_state_interfaces();
    cmd_ifaces_ = hw_->on_export_command_interfaces();

    rclcpp_lifecycle::State unconfigured(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
    rclcpp_lifecycle::State inactive(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
    ASSERT_EQ(hw_->on_configure(unconfigured), CallbackReturn::SUCCESS);
    ASSERT_EQ(hw_->on_activate(inactive), CallbackReturn::SUCCESS);
  }

  void TearDown() override
  {
    rclcpp_lifecycle::State active(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");
    rclcpp_lifecycle::State inactive(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
    hw_->on_deactivate(active);
    hw_->on_cleanup(inactive);
  }

  hardware_interface::CommandInterface * find_cmd(const std::string & name)
  {
    for (auto & iface : cmd_ifaces_) {
      if (iface->get_interface_name() == name) { return iface.get(); }
    }
    return nullptr;
  }

  const hardware_interface::StateInterface * find_state(const std::string & name)
  {
    for (auto & iface : state_ifaces_) {
      if (iface->get_interface_name() == name) { return iface.get(); }
    }
    return nullptr;
  }

  std::unique_ptr<sts_hardware_interface::STSHardwareInterface> hw_;
  hardware_interface::HardwareInfo info_{};
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> state_ifaces_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> cmd_ifaces_;
};

/** @brief In PWM mock: velocity = effort * 10.0, position += velocity * dt */
TEST_F(HardwareInterfacePwmMockTest, PwmEffortCommandDrivesPositionChange) {
  // At 0.5 effort, dt=0.1s: Δpos = 0.5 * 10.0 * 0.1 = 0.5 rad
  auto * eff_cmd = find_cmd("effort");
  auto * pos_state = find_state("position");
  ASSERT_NE(eff_cmd, nullptr);
  ASSERT_NE(pos_state, nullptr);

  (void)eff_cmd->set_value(0.5);

  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration dt(0, static_cast<int32_t>(0.1e9));  // 100 ms
  hw_->write(t, dt);
  hw_->read(t, dt);

  double pos = 0.0;
  (void)pos_state->get_value(pos, true);
  EXPECT_NEAR(pos, 0.5, 1e-6);
}

/** @brief Zero effort → zero velocity → position stays at 0 */
TEST_F(HardwareInterfacePwmMockTest, PwmZeroEffortHoldsPosition) {
  auto * eff_cmd = find_cmd("effort");
  auto * pos_state = find_state("position");
  ASSERT_NE(eff_cmd, nullptr);
  ASSERT_NE(pos_state, nullptr);

  (void)eff_cmd->set_value(0.0);

  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration dt(0, static_cast<int32_t>(0.1e9));
  hw_->write(t, dt);
  hw_->read(t, dt);

  double pos = 0.0;
  (void)pos_state->get_value(pos, true);
  EXPECT_NEAR(pos, 0.0, 1e-9);
}

// ============================================================
// Servo mode mock read: position stepping vs. snap-to-target
// ============================================================

class HardwareInterfaceServoMockTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    hw_ = std::make_unique<sts_hardware_interface::STSHardwareInterface>();
    info_ = make_servo_info_with_velocity();  // position + velocity for mock stepping tests
    ASSERT_EQ(init_hw(*hw_, info_), CallbackReturn::SUCCESS);
    state_ifaces_ = hw_->on_export_state_interfaces();
    cmd_ifaces_ = hw_->on_export_command_interfaces();

    rclcpp_lifecycle::State unconfigured(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
    rclcpp_lifecycle::State inactive(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
    ASSERT_EQ(hw_->on_configure(unconfigured), CallbackReturn::SUCCESS);
    ASSERT_EQ(hw_->on_activate(inactive), CallbackReturn::SUCCESS);
  }

  void TearDown() override
  {
    rclcpp_lifecycle::State active(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");
    rclcpp_lifecycle::State inactive(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
    hw_->on_deactivate(active);
    hw_->on_cleanup(inactive);
  }

  hardware_interface::CommandInterface * find_cmd(const std::string & name)
  {
    for (auto & iface : cmd_ifaces_) {
      if (iface->get_interface_name() == name) { return iface.get(); }
    }
    return nullptr;
  }

  const hardware_interface::StateInterface * find_state(const std::string & name)
  {
    for (auto & iface : state_ifaces_) {
      if (iface->get_interface_name() == name) { return iface.get(); }
    }
    return nullptr;
  }

  std::unique_ptr<sts_hardware_interface::STSHardwareInterface> hw_;
  hardware_interface::HardwareInfo info_{};
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> state_ifaces_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> cmd_ifaces_;
};

/** @brief Overshoot branch: |error| > max_step → step by max_step */
TEST_F(HardwareInterfaceServoMockTest, PositionStepsWhenTargetFarAndSpeedSmall) {
  // max_step = 0.01 rad/s * 0.01s = 0.0001 rad
  // error = 3.14 rad >> 0.0001 → enters the stepping branch
  auto * pos_cmd = find_cmd("position");
  auto * vel_cmd = find_cmd("velocity");
  auto * pos_state = find_state("position");
  ASSERT_NE(pos_cmd, nullptr);
  ASSERT_NE(vel_cmd, nullptr);
  ASSERT_NE(pos_state, nullptr);

  (void)pos_cmd->set_value(3.14);   // far target
  (void)vel_cmd->set_value(0.01);   // very slow max speed

  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration dt(0, static_cast<int32_t>(0.01e9));  // 10 ms
  hw_->write(t, dt);
  hw_->read(t, dt);

  double pos = 0.0;
  (void)pos_state->get_value(pos, true);
  // Should have stepped by exactly max_step = 0.01 * 0.01 = 0.0001
  EXPECT_NEAR(pos, 0.0001, 1e-9);
}

/** @brief Snap branch: |error| <= max_step → snaps directly to target */
TEST_F(HardwareInterfaceServoMockTest, PositionSnapsWhenCloseEnough) {
  // max_step = 1.0 rad/s * 0.1s = 0.1 rad > error = 0.05 rad
  auto * pos_cmd = find_cmd("position");
  auto * vel_cmd = find_cmd("velocity");
  auto * pos_state = find_state("position");
  ASSERT_NE(pos_cmd, nullptr);
  ASSERT_NE(vel_cmd, nullptr);
  ASSERT_NE(pos_state, nullptr);

  (void)pos_cmd->set_value(0.05);
  (void)vel_cmd->set_value(1.0);  // max_step = 0.1 > error = 0.05

  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration dt(0, static_cast<int32_t>(0.1e9));  // 100 ms
  hw_->write(t, dt);
  hw_->read(t, dt);

  double pos = 0.0;
  (void)pos_state->get_value(pos, true);
  EXPECT_NEAR(pos, 0.05, 1e-9);
}

/** @brief After a step, hw_state_velocity_ = step / dt (not the commanded speed) */
TEST_F(HardwareInterfaceServoMockTest, SteppingVelocityDerivedFromDisplacement) {
  // step = max_step = max_speed * dt_sec, so derived velocity = max_speed
  auto * pos_cmd = find_cmd("position");
  auto * vel_cmd = find_cmd("velocity");
  auto * vel_state = find_state("velocity");
  ASSERT_NE(pos_cmd, nullptr);
  ASSERT_NE(vel_cmd, nullptr);
  ASSERT_NE(vel_state, nullptr);

  const double max_speed = 0.01;  // rad/s
  const double dt_sec = 0.01;     // 10 ms
  (void)pos_cmd->set_value(3.14);          // far target
  (void)vel_cmd->set_value(max_speed);

  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration dt(0, static_cast<int32_t>(dt_sec * 1e9));
  hw_->write(t, dt);
  hw_->read(t, dt);

  double vel = 0.0;
  (void)vel_state->get_value(vel, true);
  // derived velocity = (max_speed * dt_sec) / dt_sec = max_speed
  EXPECT_NEAR(vel, max_speed, 1e-9);
}

/** @brief Overshoot with negative error: target < current → steps in negative direction */
TEST_F(HardwareInterfaceServoMockTest, NegativePositionErrorStepsBackward) {
  // First snap to a positive position.
  auto * pos_cmd = find_cmd("position");
  auto * vel_cmd = find_cmd("velocity");
  auto * pos_state = find_state("position");
  ASSERT_NE(pos_cmd, nullptr);
  ASSERT_NE(vel_cmd, nullptr);
  ASSERT_NE(pos_state, nullptr);

  // Snap to 1.0 rad first
  (void)pos_cmd->set_value(1.0);
  (void)vel_cmd->set_value(10.0);  // fast: max_step >> error
  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration dt_snap(0, static_cast<int32_t>(0.1e9));
  hw_->write(t, dt_snap);
  hw_->read(t, dt_snap);

  double pos_after_snap = 0.0;
  (void)pos_state->get_value(pos_after_snap, true);
  ASSERT_NEAR(pos_after_snap, 1.0, 1e-9);

  // Now command negative direction: target = -3.0, slow speed → steps backward
  (void)pos_cmd->set_value(-3.0);
  (void)vel_cmd->set_value(0.01);  // max_step = 0.01 * 0.01 = 0.0001 rad
  rclcpp::Duration dt_step(0, static_cast<int32_t>(0.01e9));  // 10 ms
  hw_->write(t, dt_step);
  hw_->read(t, dt_step);

  double pos_after_step = 0.0;
  (void)pos_state->get_value(pos_after_step, true);
  // Stepped backward: new pos = 1.0 - 0.0001 = 0.9999
  EXPECT_NEAR(pos_after_step, 1.0 - 0.0001, 1e-9);
}

// ============================================================
// on_init: servo mode (MODE_SERVO) command interface validation
// position is required; velocity and acceleration are optional.
// ============================================================

/** @brief position + velocity → SUCCESS (velocity is optional in MODE_SERVO) */
TEST(HardwareInterfaceInitTest, ServoModeWithPositionAndVelocity) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_servo_info_with_velocity();
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
}

/** @brief position + velocity + acceleration → SUCCESS (both extras are optional) */
TEST(HardwareInterfaceInitTest, ServoModeWithAllInterfaces) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_servo_info_with_vel_acc();
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
}

/** @brief MODE_SERVO without the mandatory position interface → ERROR */
TEST(HardwareInterfaceInitTest, ServoModeWithoutPositionReturnsError) {
  sts_hardware_interface::STSHardwareInterface hw;
  hardware_interface::HardwareInfo info{};
  info.hardware_parameters["serial_port"] = "/dev/ttyACM0";
  info.hardware_parameters["enable_mock_mode"] = "true";

  hardware_interface::ComponentInfo joint{};
  joint.name = "arm_joint";
  joint.parameters["motor_id"] = "2";
  joint.parameters["operating_mode"] = "0";

  // Only velocity — position is missing
  hardware_interface::InterfaceInfo vel_iface{};
  vel_iface.name = "velocity";
  joint.command_interfaces.push_back(vel_iface);

  info.joints.push_back(joint);
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR);
}

// ============================================================
// on_init: velocity mode (MODE_VELOCITY) command interface validation
// velocity is required; acceleration is optional.
// ============================================================

/** @brief velocity only (no acceleration) → SUCCESS */
TEST(HardwareInterfaceInitTest, VelocityModeWithVelocityOnly) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_velocity_info_no_acc();
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
}

/** @brief MODE_VELOCITY without the mandatory velocity interface → ERROR */
TEST(HardwareInterfaceInitTest, VelocityModeWithoutVelocityReturnsError) {
  sts_hardware_interface::STSHardwareInterface hw;
  hardware_interface::HardwareInfo info{};
  info.hardware_parameters["serial_port"] = "/dev/ttyACM0";
  info.hardware_parameters["enable_mock_mode"] = "true";

  hardware_interface::ComponentInfo joint{};
  joint.name = "wheel_joint";
  joint.parameters["motor_id"] = "1";
  joint.parameters["operating_mode"] = "1";

  // Only acceleration — velocity is missing
  hardware_interface::InterfaceInfo acc_iface{};
  acc_iface.name = "acceleration";
  joint.command_interfaces.push_back(acc_iface);

  info.joints.push_back(joint);
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR);
}

// ============================================================
// on_init: proportional_acc_deadband parameter validation
// ============================================================

/** @brief Negative value and non-numeric string both reject */
TEST(HardwareInterfaceInitTest, InvalidProportionalAccDeadbandReturnsError) {
  for (const char * val : {"-0.1", "not_a_number"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.hardware_parameters["proportional_acc_deadband"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR) << "value=\"" << val << "\" should fail";
  }
}

/** @brief Zero disables the deadband; positive value enables it — both valid */
TEST(HardwareInterfaceInitTest, ValidProportionalAccDeadbandSucceeds) {
  for (const char * val : {"0.0", "0.1"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.hardware_parameters["proportional_acc_deadband"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS) << "value=\"" << val << "\" should succeed";
  }
}

// ============================================================
// on_init: proportional_vel_deadband parameter validation
// ============================================================

/** @brief Negative value and non-numeric string both reject */
TEST(HardwareInterfaceInitTest, InvalidProportionalVelDeadbandReturnsError) {
  for (const char * val : {"-0.01", "not_a_number"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.hardware_parameters["proportional_vel_deadband"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR) << "value=\"" << val << "\" should fail";
  }
}

/** @brief Zero disables the deadband; positive value enables it — both valid */
TEST(HardwareInterfaceInitTest, ValidProportionalVelDeadbandSucceeds) {
  for (const char * val : {"0.0", "0.05"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.hardware_parameters["proportional_vel_deadband"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS) << "value=\"" << val << "\" should succeed";
  }
}

// ============================================================
// on_init: proportional_vel_max parameter validation
// Valid range: [0, max_velocity_steps].  Default max_velocity_steps = 3400.
// ============================================================

/** @brief Negative, exceeding max_velocity_steps (3400), and non-numeric → RETURN_ERROR */
TEST(HardwareInterfaceInitTest, InvalidProportionalVelMaxReturnsError) {
  for (const char * val : {"-1", "3401", "not_a_number"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_position_motor_info();
    info.hardware_parameters["proportional_vel_max"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR) << "value=\"" << val << "\" should fail";
  }
}

/** @brief 0 = disabled; valid regardless of joint count, no warning */
TEST(HardwareInterfaceInitTest, ProportionalVelMaxZeroSucceeds) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_position_motor_info();
  info.hardware_parameters["proportional_vel_max"] = "0";
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
}

/** @brief proportional_vel_max > 0 with only 1 servo joint → WARN (SyncWrite needs >1 */
TEST(HardwareInterfaceInitTest, ProportionalVelMaxWithSingleServoJointWarnsButSucceeds) {
  // joints) but the configuration is still considered valid → SUCCESS
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_position_motor_info();
  info.hardware_parameters["proportional_vel_max"] = "500";
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
}

// ============================================================
// export_command_interfaces: servo mode optional interface exports
// ============================================================

/** @brief Command interfaces servo mode with velocity and acc */
TEST(HardwareInterfaceExportTest, CommandInterfacesServoModeWithVelocityAndAcc) {
  // Mode 0 with position + velocity + acceleration in URDF → exports 3 command interfaces
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_servo_info_with_vel_acc();
  ASSERT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);

  auto cmd_ifaces = hw.on_export_command_interfaces();
  EXPECT_EQ(cmd_ifaces.size(), 3u);

  std::vector<std::string> names;
  for (const auto & iface : cmd_ifaces) {
    names.push_back(iface->get_interface_name());
  }
  EXPECT_NE(std::find(names.begin(), names.end(), "position"), names.end());
  EXPECT_NE(std::find(names.begin(), names.end(), "velocity"), names.end());
  EXPECT_NE(std::find(names.begin(), names.end(), "acceleration"), names.end());
}

/** @brief Mode 1 with velocity-only URDF → exports 1 command interface (velocity only) */
TEST(HardwareInterfaceExportTest, CommandInterfacesVelocityModeWithoutAcceleration) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_velocity_info_no_acc();
  ASSERT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);

  auto cmd_ifaces = hw.on_export_command_interfaces();
  EXPECT_EQ(cmd_ifaces.size(), 1u);

  std::vector<std::string> names;
  for (const auto & iface : cmd_ifaces) {
    names.push_back(iface->get_interface_name());
  }
  EXPECT_NE(std::find(names.begin(), names.end(), "velocity"), names.end());
  EXPECT_EQ(std::find(names.begin(), names.end(), "acceleration"), names.end());
}

// ============================================================
// Readonly joints (no command interfaces)
// ============================================================

/** @brief A joint with zero command interfaces is valid: it's treated as readonly */
TEST(HardwareInterfaceReadonlyTest, ReadonlyJointOnInitSucceeds) {
  // rather than rejected for missing required interfaces.
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_readonly_joint_info();
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
}

/** @brief Readonly joint exports no command interfaces */
TEST(HardwareInterfaceReadonlyTest, ReadonlyJointExportsNoCommandInterfaces) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_readonly_joint_info();
  ASSERT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);

  auto cmd_ifaces = hw.on_export_command_interfaces();
  EXPECT_EQ(cmd_ifaces.size(), 0u);
}

/** @brief State is still read every cycle for readonly joints — only writes are skipped */
TEST(HardwareInterfaceReadonlyTest, ReadonlyJointStillExportsStateInterfaces) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_readonly_joint_info();
  ASSERT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);

  auto state_ifaces = hw.on_export_state_interfaces();
  EXPECT_GT(state_ifaces.size(), 0u);
}

/** @brief One readonly joint + one normal velocity joint: command interfaces come */
TEST(HardwareInterfaceReadonlyTest, MixedReadonlyAndWritableJointsExportCorrectly) {
  // only from the writable joint, state interfaces come from both.
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_mixed_readonly_info();
  ASSERT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);

  auto cmd_ifaces = hw.on_export_command_interfaces();
  EXPECT_EQ(cmd_ifaces.size(), 1u);
  EXPECT_EQ(cmd_ifaces[0]->get_prefix_name(), "wheel_joint");
}

/** @brief Readonly joint full lifecycle succeeds */
TEST_F(HardwareInterfaceLifecycleTest, ReadonlyJointFullLifecycleSucceeds) {
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_readonly_joint_info();
  ASSERT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);

  rclcpp_lifecycle::State unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  rclcpp_lifecycle::State inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
  rclcpp_lifecycle::State active(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");

  ASSERT_EQ(hw.on_configure(unconfigured), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(inactive), CallbackReturn::SUCCESS);

  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration d(0, 0);
  EXPECT_EQ(hw.read(t, d), return_type::OK);
  EXPECT_EQ(hw.write(t, d), return_type::OK);  // no-op for the readonly joint

  EXPECT_EQ(hw.on_deactivate(active), CallbackReturn::SUCCESS);
}

// ============================================================
// on_init: PID coefficient (p_coefficient/d_coefficient/i_coefficient) validation
// Valid range: [0, 255]. d_coefficient only applies in Mode 0 (servo);
// all three are ignored (with a warning) in Mode 2 (PWM).
// ============================================================

/** @brief Invalid pid coefficient returns error */
TEST(HardwareInterfaceInitTest, InvalidPidCoefficientReturnsError) {
  for (const char * param : {"p_coefficient", "d_coefficient", "i_coefficient"}) {
    for (const char * val : {"-1", "256", "not_a_number"}) {
      sts_hardware_interface::STSHardwareInterface hw;
      auto info = make_valid_position_motor_info();  // mode 0: all three apply
      info.joints[0].parameters[param] = val;
      EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR)
        << param << "=\"" << val << "\" should fail";
    }
  }
}

/** @brief Valid pid coefficient succeeds */
TEST(HardwareInterfaceInitTest, ValidPidCoefficientSucceeds) {
  for (const char * param : {"p_coefficient", "d_coefficient", "i_coefficient"}) {
    for (const char * val : {"0", "128", "255"}) {
      sts_hardware_interface::STSHardwareInterface hw;
      auto info = make_valid_position_motor_info();
      info.joints[0].parameters[param] = val;
      EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS)
        << param << "=\"" << val << "\" should succeed";
    }
  }
}

/** @brief Mode 1 has no D register; a d_coefficient param is accepted with a warning, */
TEST(HardwareInterfaceInitTest, DCoefficientInVelocityModeIsIgnoredNotRejected) {
  // not rejected.
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info();  // mode 1
  info.joints[0].parameters["d_coefficient"] = "100";
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
}

/** @brief Mode 2 (PWM) has no PID registers at all; all three params are accepted */
TEST(HardwareInterfaceInitTest, PidCoefficientsInPwmModeAreIgnoredNotRejected) {
  // with a warning, not rejected — even an otherwise-out-of-range value.
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_effort_motor_info();  // mode 2
  info.joints[0].parameters["p_coefficient"] = "999";
  info.joints[0].parameters["d_coefficient"] = "999";
  info.joints[0].parameters["i_coefficient"] = "999";
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
}

// ============================================================
// on_init: protection parameter validation
// protection_current: [0, 65535]; overload_torque: [0, 254]; return_delay: [0, 254].
// All modes, all optional — absent means "don't touch EEPROM".
// ============================================================

/** @brief Invalid protection current returns error */
TEST(HardwareInterfaceInitTest, InvalidProtectionCurrentReturnsError) {
  for (const char * val : {"-1", "65536", "not_a_number"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.joints[0].parameters["protection_current"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR) << "value=\"" << val << "\" should fail";
  }
}

/** @brief Valid protection current succeeds */
TEST(HardwareInterfaceInitTest, ValidProtectionCurrentSucceeds) {
  for (const char * val : {"0", "462", "65535"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.joints[0].parameters["protection_current"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS) << "value=\"" << val << "\" should succeed";
  }
}

/** @brief Invalid overload torque returns error */
TEST(HardwareInterfaceInitTest, InvalidOverloadTorqueReturnsError) {
  for (const char * val : {"-1", "255", "not_a_number"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.joints[0].parameters["overload_torque"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR) << "value=\"" << val << "\" should fail";
  }
}

/** @brief Valid overload torque succeeds */
TEST(HardwareInterfaceInitTest, ValidOverloadTorqueSucceeds) {
  for (const char * val : {"0", "128", "254"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.joints[0].parameters["overload_torque"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS) << "value=\"" << val << "\" should succeed";
  }
}

/** @brief Invalid torque limit returns error (0-1000 per mille) */
TEST(HardwareInterfaceInitTest, InvalidTorqueLimitReturnsError) {
  for (const char * val : {"-1", "1001", "not_a_number"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.joints[0].parameters["torque_limit"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR) << "value=\"" << val << "\" should fail";
  }
}

/** @brief Valid torque limit succeeds in every operating mode */
TEST(HardwareInterfaceInitTest, ValidTorqueLimitSucceeds) {
  for (const char * val : {"0", "500", "1000"}) {
    sts_hardware_interface::STSHardwareInterface servo;
    auto position = make_valid_position_motor_info();
    position.joints[0].parameters["torque_limit"] = val;
    EXPECT_EQ(init_hw(servo, position), CallbackReturn::SUCCESS) << "mode 0 value " << val;
    sts_hardware_interface::STSHardwareInterface velocity;
    auto wheel = make_valid_single_motor_info();
    wheel.joints[0].parameters["torque_limit"] = val;
    EXPECT_EQ(init_hw(velocity, wheel), CallbackReturn::SUCCESS) << "mode 1 value " << val;
    sts_hardware_interface::STSHardwareInterface pwm;
    auto effort = make_valid_effort_motor_info();
    effort.joints[0].parameters["torque_limit"] = val;
    EXPECT_EQ(init_hw(pwm, effort), CallbackReturn::SUCCESS) << "mode 2 value " << val;
  }
}

/** @brief rated_torque must be a positive, finite number of N.m */
TEST(HardwareInterfaceInitTest, InvalidRatedTorqueReturnsError) {
  for (const char * val : {"0", "-1.5", "nan", "inf", "not_a_number"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_effort_motor_info();
    info.joints[0].parameters["rated_torque"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR) << "value=\"" << val << "\" should fail";
  }
}

/** @brief A valid rated_torque succeeds */
TEST(HardwareInterfaceInitTest, ValidRatedTorqueSucceeds) {
  for (const char * val : {"0.5", "2.942", "5.0"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_effort_motor_info();
    info.joints[0].parameters["rated_torque"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS) << "value=\"" << val << "\" should succeed";
  }
}

/**
 * @brief Different STS models and operating modes on one bus, each with its own speed and torque
 *
 * Joint 1: position mode, 3072 steps/s (45 rpm), 2.94 N.m. Joint 2: position mode, 5120 steps/s
 * (75 rpm), 4.9 N.m, torque limit 800. Joint 3: effort mode, 2.0 N.m. All three share one bus.
 */
TEST(HardwareInterfaceInitTest, MixedModelsAndModesOnOneBusSucceed) {
  hardware_interface::HardwareInfo info{};
  info.hardware_parameters["serial_port"] = "/dev/ttyACM0";
  info.hardware_parameters["enable_mock_mode"] = "true";
  struct Spec {const char * name; const char * id; const char * mode; const char * steps;
    const char * torque; const char * limit;};
  const Spec specs[] = {
    {"slow_joint", "1", "0", "3072", "2.94", ""},
    {"fast_joint", "2", "0", "5120", "4.9", "800"},
    {"effort_joint", "3", "2", "", "2.0", ""},
  };
  for (const auto & spec : specs) {
    hardware_interface::ComponentInfo joint{};
    joint.name = spec.name;
    joint.parameters["motor_id"] = spec.id;
    joint.parameters["operating_mode"] = spec.mode;
    if (std::string(spec.steps) != "") {joint.parameters["max_velocity_steps"] = spec.steps;}
    joint.parameters["rated_torque"] = spec.torque;
    if (std::string(spec.limit) != "") {joint.parameters["torque_limit"] = spec.limit;}
    hardware_interface::InterfaceInfo iface{};
    iface.name = std::string(spec.mode) == "2" ? "effort" : "position";
    joint.command_interfaces.push_back(iface);
    info.joints.push_back(joint);
  }
  sts_hardware_interface::STSHardwareInterface hw;
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
}

namespace
{
/// Activate a mock PWM motor with `rated_torque` (empty: unset), command `effort`, run one read(),
/// and return the effort state and the simulated velocity.
std::pair<double, double> mock_pwm_effort_state(const std::string & rated_torque, double effort)
{
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_effort_motor_info();
  if (!rated_torque.empty()) {info.joints[0].parameters["rated_torque"] = rated_torque;}
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
  auto state_ifaces = hw.on_export_state_interfaces();
  auto cmd_ifaces = hw.on_export_command_interfaces();
  rclcpp_lifecycle::State unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  rclcpp_lifecycle::State inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
  EXPECT_EQ(hw.on_configure(unconfigured), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw.on_activate(inactive), CallbackReturn::SUCCESS);
  for (auto & iface : cmd_ifaces) {
    if (iface->get_interface_name() == "effort") {(void)iface->set_value(effort);}
  }
  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration d(0, 0);
  hw.read(t, d);
  double effort_state = -1.0;
  double velocity_state = -1.0;
  for (auto & iface : state_ifaces) {
    if (iface->get_interface_name() == "effort") {(void)iface->get_value(effort_state, true);}
    if (iface->get_interface_name() == "velocity") {(void)iface->get_value(velocity_state, true);}
  }
  return {effort_state, velocity_state};
}
}  // namespace

/** @brief With rated_torque the effort command and state are in N.m; without it they are fractions */
TEST(HardwareInterfaceEffortUnitsTest, EffortUnitsFollowRatedTorque) {
  // 1 N.m on a 2 N.m motor is half of full effort: the simulated velocity is the same as a 0.5
  // fraction command on a motor with no rating, and the effort state reads back in N.m.
  const auto [unrated_effort, unrated_velocity] = mock_pwm_effort_state("", 0.5);
  const auto [rated_effort, rated_velocity] = mock_pwm_effort_state("2.0", 1.0);
  EXPECT_NEAR(rated_velocity, unrated_velocity, 1e-9);
  EXPECT_NEAR(rated_effort, 2.0 * unrated_effort, 1e-9);
}

/** @brief Invalid return delay returns error */
TEST(HardwareInterfaceInitTest, InvalidReturnDelayReturnsError) {
  for (const char * val : {"-1", "255", "not_a_number"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.joints[0].parameters["return_delay"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR) << "value=\"" << val << "\" should fail";
  }
}

/** @brief Valid return delay succeeds */
TEST(HardwareInterfaceInitTest, ValidReturnDelaySucceeds) {
  for (const char * val : {"0", "128", "254"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.joints[0].parameters["return_delay"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS) << "value=\"" << val << "\" should succeed";
  }
}

// ============================================================
// on_init: internal tuning register validation
// internal_max_vel: [0, 254]; internal_max_acc: [0, 254];
// internal_acc_coeff: [0, 254]; internal_control_period: [1, 254].
// All modes, all optional — absent means "don't touch EEPROM".
// ============================================================

/** @brief Invalid internal max vel returns error */
TEST(HardwareInterfaceInitTest, InvalidInternalMaxVelReturnsError) {
  for (const char * val : {"-1", "255", "not_a_number"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.joints[0].parameters["internal_max_vel"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR) << "value=\"" << val << "\" should fail";
  }
}

/** @brief Valid internal max vel succeeds */
TEST(HardwareInterfaceInitTest, ValidInternalMaxVelSucceeds) {
  for (const char * val : {"0", "68", "254"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.joints[0].parameters["internal_max_vel"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS) << "value=\"" << val << "\" should succeed";
  }
}

/** @brief Invalid internal max acc returns error */
TEST(HardwareInterfaceInitTest, InvalidInternalMaxAccReturnsError) {
  for (const char * val : {"-1", "255", "not_a_number"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.joints[0].parameters["internal_max_acc"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR) << "value=\"" << val << "\" should fail";
  }
}

/** @brief Valid internal max acc succeeds */
TEST(HardwareInterfaceInitTest, ValidInternalMaxAccSucceeds) {
  for (const char * val : {"0", "50", "254"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.joints[0].parameters["internal_max_acc"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS) << "value=\"" << val << "\" should succeed";
  }
}

/** @brief Invalid internal acc coeff returns error */
TEST(HardwareInterfaceInitTest, InvalidInternalAccCoeffReturnsError) {
  for (const char * val : {"-1", "255", "not_a_number"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.joints[0].parameters["internal_acc_coeff"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR) << "value=\"" << val << "\" should fail";
  }
}

/** @brief Valid internal acc coeff succeeds */
TEST(HardwareInterfaceInitTest, ValidInternalAccCoeffSucceeds) {
  for (const char * val : {"0", "1", "100", "254"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.joints[0].parameters["internal_acc_coeff"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS) << "value=\"" << val << "\" should succeed";
  }
}

/** @brief Invalid internal control period returns error */
TEST(HardwareInterfaceInitTest, InvalidInternalControlPeriodReturnsError) {
  for (const char * val : {"-1", "0", "255", "not_a_number"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.joints[0].parameters["internal_control_period"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR) << "value=\"" << val << "\" should fail";
  }
}

/** @brief Valid internal control period succeeds */
TEST(HardwareInterfaceInitTest, ValidInternalControlPeriodSucceeds) {
  for (const char * val : {"1", "10", "20", "254"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_single_motor_info();
    info.joints[0].parameters["internal_control_period"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS) << "value=\"" << val << "\" should succeed";
  }
}

// ============================================================
// on_init: deadband (CW_DEAD/CCW_DEAD position dead-zone) validation
// Valid range: [0, 255]. Mode 0 (servo) only; ignored (with a warning),
// not rejected, in Mode 1/2.
// ============================================================

/** @brief Invalid deadband returns error */
TEST(HardwareInterfaceInitTest, InvalidDeadbandReturnsError) {
  for (const char * val : {"-1", "256", "not_a_number"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_position_motor_info();  // mode 0
    info.joints[0].parameters["deadband"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::ERROR) << "value=\"" << val << "\" should fail";
  }
}

/** @brief Valid deadband succeeds */
TEST(HardwareInterfaceInitTest, ValidDeadbandSucceeds) {
  for (const char * val : {"0", "128", "255"}) {
    sts_hardware_interface::STSHardwareInterface hw;
    auto info = make_valid_position_motor_info();  // mode 0
    info.joints[0].parameters["deadband"] = val;
    EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS) << "value=\"" << val << "\" should succeed";
  }
}

/** @brief Mode 1 has no position dead-zone concept; deadband is accepted with a */
TEST(HardwareInterfaceInitTest, DeadbandOutsideModeZeroIsIgnoredNotRejected) {
  // warning, not rejected — even an otherwise-out-of-range value.
  sts_hardware_interface::STSHardwareInterface hw;
  auto info = make_valid_single_motor_info();  // mode 1
  info.joints[0].parameters["deadband"] = "999";
  EXPECT_EQ(init_hw(hw, info), CallbackReturn::SUCCESS);
}

// ============================================================
// /one_key_calibration service
// ============================================================

/** @brief Calibration is a hardware-maintenance utility independent of operating_mode: */
TEST_F(HardwareInterfaceLifecycleTest, OneKeyCalibrationServiceCreatedRegardlessOfMode) {
  // info_ (from make_valid_single_motor_info) is mode 1 (velocity) only, and
  // /one_key_calibration must still be created.
  rclcpp_lifecycle::State unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  ASSERT_EQ(hw_->on_configure(unconfigured), CallbackReturn::SUCCESS);

  auto client_node = rclcpp::Node::make_shared("test_calib_client_node");
  auto client = client_node->create_client<sts_hardware_interface::srv::OneKeyCalibration>(
    "/one_key_calibration");
  EXPECT_TRUE(client->wait_for_service(std::chrono::seconds(5)));
}

class HardwareInterfaceOneKeyCalibrationTest : public HardwareInterfaceServoMockTest
{
protected:
  void SetUp() override
  {
    HardwareInterfaceServoMockTest::SetUp();
    client_node_ = rclcpp::Node::make_shared("test_one_key_calib_client_node");
    calib_client_ =
      client_node_->create_client<sts_hardware_interface::srv::OneKeyCalibration>(
        "/one_key_calibration");
  }

  void TearDown() override
  {
    calib_client_.reset();
    client_node_.reset();
    HardwareInterfaceServoMockTest::TearDown();
  }

  /// Call /one_key_calibration and wait for the response, spinning both the
  /// client node and hw_'s internal node (via hw_->read()) until it resolves.
  sts_hardware_interface::srv::OneKeyCalibration::Response::SharedPtr call_calibration(
    const std::vector<uint16_t> & motor_ids = {})
  {
    auto req = std::make_shared<sts_hardware_interface::srv::OneKeyCalibration::Request>();
    req->motor_ids = motor_ids;
    auto future = calib_client_->async_send_request(req);

    rclcpp::Time t(0, 0, RCL_ROS_TIME);
    rclcpp::Duration d(0, 0);
    for (int i = 0; i < 50; ++i) {
      rclcpp::spin_some(client_node_);
      hw_->read(t, d);  // internally calls rclcpp::spin_some(node_)
      if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
        return future.get();
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return nullptr;  // timed out
  }

  std::shared_ptr<rclcpp::Node> client_node_;
  rclcpp::Client<sts_hardware_interface::srv::OneKeyCalibration>::SharedPtr calib_client_;
};

/** @brief info_ (from make_servo_info_with_velocity) has a mode-0 joint, so */
TEST_F(HardwareInterfaceOneKeyCalibrationTest, ServiceIsAvailableWithServoJoints) {
  // on_configure must create /one_key_calibration.
  ASSERT_TRUE(calib_client_->wait_for_service(std::chrono::seconds(5)));
}

/** @brief Mock mode has no real EEPROM to write, but the request is still accepted */
TEST_F(HardwareInterfaceOneKeyCalibrationTest, AcceptedInMockMode) {
  // and simulates the position reset (see the next test).
  ASSERT_TRUE(calib_client_->wait_for_service(std::chrono::seconds(5)));
  auto res = call_calibration();
  ASSERT_NE(res, nullptr) << "service call timed out";
  EXPECT_TRUE(res->accepted);
  EXPECT_NE(res->message.find("mock mode"), std::string::npos) << res->message;
}

/** @brief Calibration is queued by the service callback but only executed inside */
TEST_F(HardwareInterfaceOneKeyCalibrationTest, SetsPositionToEncoderMidpoint) {
  // write() (mirroring the real-hardware path); one write() cycle after
  // acceptance, the position state must reflect raw step 2048.
  ASSERT_TRUE(calib_client_->wait_for_service(std::chrono::seconds(5)));
  auto res = call_calibration();
  ASSERT_NE(res, nullptr) << "service call timed out";
  ASSERT_TRUE(res->accepted);

  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration d(0, 0);
  EXPECT_EQ(hw_->write(t, d), return_type::OK);

  auto * position = find_state("position");
  ASSERT_NE(position, nullptr);
  double position_val = 0.0;
  (void)position->get_value(position_val, true);

  const double expected = sts_hardware_interface::conversions::raw_position_to_radians(
    sts_hardware_interface::conversions::STS_MIDPOINT_RAW_POSITION,
    sts_hardware_interface::conversions::STS_DEFAULT_CENTER);
  EXPECT_NEAR(position_val, expected, 1e-9);
}

/** @brief Validation (unknown motor_id) runs before the mock/real branch, so it */
TEST_F(HardwareInterfaceOneKeyCalibrationTest, UnknownMotorIdRejectedInMockMode) {
  // still rejects even though mock-mode calibration is otherwise accepted.
  ASSERT_TRUE(calib_client_->wait_for_service(std::chrono::seconds(5)));
  auto res = call_calibration({99});
  ASSERT_NE(res, nullptr) << "service call timed out";
  EXPECT_FALSE(res->accepted);
  EXPECT_NE(res->message.find("Unknown motor_id"), std::string::npos) << res->message;
}

/** @brief Calibration is a mode-agnostic hardware-maintenance utility: info_ (from */
TEST_F(HardwareInterfaceMockTest, VelocityModeMotorCanBeExplicitlyCalibrated) {
  // make_valid_single_motor_info) is mode 1 (velocity) with motor_id=1, and an
  // explicit request for that motor_id must be accepted, not rejected for
  // being the "wrong" mode.
  auto client_node = rclcpp::Node::make_shared("test_velocity_calib_client_node");
  auto client = client_node->create_client<sts_hardware_interface::srv::OneKeyCalibration>(
    "/one_key_calibration");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  auto req = std::make_shared<sts_hardware_interface::srv::OneKeyCalibration::Request>();
  req->motor_ids = {1};
  auto future = client->async_send_request(req);

  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  rclcpp::Duration d(0, 0);
  sts_hardware_interface::srv::OneKeyCalibration::Response::SharedPtr res;
  for (int i = 0; i < 50 && !res; ++i) {
    rclcpp::spin_some(client_node);
    hw_->read(t, d);
    if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
      res = future.get();
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_NE(res, nullptr) << "service call timed out";
  EXPECT_TRUE(res->accepted);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
