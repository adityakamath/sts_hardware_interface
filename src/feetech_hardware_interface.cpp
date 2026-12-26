/** @file feetech_hardware_interface.cpp
 * @brief ros2_control hardware interface implementation for Feetech SMS_STS servo motors */

#include "feetech_hardware_interface/feetech_hardware_interface.hpp"

#include <scservo/SMS_STS.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace feetech_hardware_interface
{

namespace {
// Feedback block read by read(): PRESENT_POSITION_L through PRESENT_CURRENT_H, one
// contiguous SyncRead per cycle instead of N per-motor FeedBack() round-trips.
constexpr u8 SYNC_READ_FEEDBACK_LEN = SMS_STS_PRESENT_CURRENT_H - SMS_STS_PRESENT_POSITION_L + 1;

/// Wraps an SDK integer return code into a Result.
/// SDK convention: 1 = success, 0 or negative = failure.
[[nodiscard]] Result check(int ret, std::string_view ctx) {
  if (ret != 1) {
    return std::string(ctx) + " failed (code " + std::to_string(ret) + ")";
  }
  return std::nullopt;
}

/// The SDK keeps its serial handle and raw packet calls protected. The crash handler needs
/// the handle, and HLS calibration is an instruction the SDK has no function for.
struct SdkPort : SMS_STS
{
  int fd_for_crash_handler() const {return fd;}

  int hls_calibrate(u8 id)
  {
    rFlushSCS();
    writeBuf(id, 0, nullptr, 0, hls::INST_POSITION_CALIBRATION);
    wFlushSCS();
    return Ack(id);
  }
};
}  // namespace

void FeetechHardwareInterface::arm_crash_torque_off()
{
  std::vector<uint8_t> ids;
  for (const auto & joint : joints_) {
    ids.push_back(static_cast<uint8_t>(joint.motor_id));
  }
  const int fd = static_cast<SdkPort *>(servo_.get())->fd_for_crash_handler();
  if (!crash_torque_off_.arm(fd, ids)) {
    RCLCPP_WARN(logger_, "Could not arm the torque-off handler: a crash or SIGHUP leaves the torque on");
  }
}


/// EEPROM settings in EepromReg order (the table index is the register). mode_mask lists the
/// operating modes a register exists in: the D gain and deadband only in position mode, PID not
/// in PWM mode. Register addresses are noted per row.
const std::array<FeetechHardwareInterface::EepromSpec, FeetechHardwareInterface::EEPROM_REG_COUNT> &
FeetechHardwareInterface::eeprom_specs()
{
  constexpr unsigned kAllModes = (1u << MODE_SERVO) | (1u << MODE_VELOCITY) | (1u << MODE_PWM);
  constexpr unsigned kServoOnly = 1u << MODE_SERVO;
  constexpr unsigned kServoVelocity = (1u << MODE_SERVO) | (1u << MODE_VELOCITY);
  constexpr unsigned kAnyMode = kAllModes | (1u << hls::MODE_PWM);
  static const std::array<EepromSpec, EEPROM_REG_COUNT> specs = {{
    {EEPROM_P_COEF, "p_coefficient", 0, 255, kServoVelocity, 255, "WritePCoef",  // addr 21 (mode 0) / 37 (mode 1)
      [](SMS_STS & s, int id, int mode, int v) { return s.WritePCoef(id, static_cast<u8>(mode), static_cast<u8>(v)); }},
    {EEPROM_D_COEF, "d_coefficient", 0, 255, kServoOnly, 255, "WriteDCoef",  // addr 22
      [](SMS_STS & s, int id, int, int v) { return s.WriteDCoef(id, static_cast<u8>(v)); }},
    {EEPROM_I_COEF, "i_coefficient", 0, 255, kServoVelocity, 255, "WriteICoef",  // addr 23 (mode 0) / 39 (mode 1)
      [](SMS_STS & s, int id, int mode, int v) { return s.WriteICoef(id, static_cast<u8>(mode), static_cast<u8>(v)); }},
    {EEPROM_PROTECTION_CURRENT, "protection_current", 0, 65535, kAnyMode, hls::MAX_CURRENT_UNITS, "WriteProtectionCurrent",  // addr 28/29, uint16, 6.5 mA/unit (462 ~ 3.0 A)
      [](SMS_STS & s, int id, int, int v) { return s.WriteProtectionCurrent(id, static_cast<u16>(v)); }},
    {EEPROM_OVERLOAD_TORQUE, "overload_torque", 0, 254, kAnyMode, -1, "WriteOverloadTorque",  // addr 36, load % threshold
      [](SMS_STS & s, int id, int, int v) { return s.WriteOverloadTorque(id, static_cast<u8>(v)); }},
    {EEPROM_RETURN_DELAY, "return_delay", 0, 254, kAnyMode, -1, "WriteReturnDelay",  // addr 7, 2 us/unit
      [](SMS_STS & s, int id, int, int v) { return s.WriteReturnDelay(id, static_cast<u8>(v)); }},
    {EEPROM_DEADBAND, "deadband", 0, 255, kServoOnly, 16, "WriteDeadband",  // addr 26/27 (CW_DEAD/CCW_DEAD)
      [](SMS_STS & s, int id, int, int v) { return s.WriteDeadband(id, static_cast<u8>(v)); }},
    // Undocumented STS3215 internal tuning registers (community-discovered, see the header).
    {EEPROM_INTERNAL_MAX_VEL, "internal_max_vel", 0, 254, kAnyMode, -1, "WriteVMax",  // addr 84
      [](SMS_STS & s, int id, int, int v) { return s.WriteVMax(id, static_cast<u8>(v)); }},
    {EEPROM_INTERNAL_MAX_ACC, "internal_max_acc", 0, 254, kAnyMode, -1, "WriteAMax",  // addr 85
      [](SMS_STS & s, int id, int, int v) { return s.WriteAMax(id, static_cast<u8>(v)); }},
    {EEPROM_INTERNAL_ACC_COEFF, "internal_acc_coeff", 0, 254, kAnyMode, -1, "WriteKAcc",  // addr 86
      [](SMS_STS & s, int id, int, int v) { return s.WriteKAcc(id, static_cast<u8>(v)); }},
    {EEPROM_INTERNAL_CONTROL_PERIOD, "internal_control_period", 1, 254, kAnyMode, -1, "WriteDTS",  // addr 81
      [](SMS_STS & s, int id, int, int v) { return s.WriteDTS(id, static_cast<u8>(v)); }},
  }};
  return specs;
}

/** @brief Parse URDF parameters and validate configuration */
hardware_interface::CallbackReturn FeetechHardwareInterface::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  // Base class stores info_ and prepares the framework-owned interface handles
  if (hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Initialize logger
  logger_ = rclcpp::get_logger("FeetechHardwareInterface");

  RCLCPP_INFO(logger_, "Initializing Feetech hardware interface: %s", info_.name.c_str());

  // ===== Parse hardware-level parameters =====
  try {
    serial_port_ = info_.hardware_parameters.at("serial_port");
  } catch (const std::out_of_range &) {
    RCLCPP_ERROR(logger_, "Missing required parameter: serial_port");
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Parse and validate baud_rate (default: 1000000)
  // Supported baud rates: 9600, 19200, 38400, 57600, 115200, 500000, 1000000
  static const std::vector<int> valid_baud_rates = {9600, 19200, 38400, 57600, 115200, 500000, 1000000};
  try {
    baud_rate_ = std::stoi(
      info_.hardware_parameters.count("baud_rate") ?
      info_.hardware_parameters.at("baud_rate") : "1000000");
  } catch (const std::exception &) {
    RCLCPP_ERROR(logger_, "Invalid baud_rate value: '%s' (must be a valid integer)",
      info_.hardware_parameters.at("baud_rate").c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (std::find(valid_baud_rates.begin(), valid_baud_rates.end(), baud_rate_) == valid_baud_rates.end()) {
    RCLCPP_ERROR(logger_, "Invalid baud_rate: %d. Supported rates: 9600, 19200, 38400, 57600, 115200, 500000, 1000000", baud_rate_);
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Parse and validate communication_timeout_ms (default: 100, range: 1-1000)
  try {
    communication_timeout_ms_ = std::stoi(
      info_.hardware_parameters.count("communication_timeout_ms") ?
      info_.hardware_parameters.at("communication_timeout_ms") : "100");
  } catch (const std::exception &) {
    RCLCPP_ERROR(logger_, "Invalid communication_timeout_ms value: '%s' (must be a valid integer)",
      info_.hardware_parameters.at("communication_timeout_ms").c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (communication_timeout_ms_ < 1 || communication_timeout_ms_ > 1000) {
    RCLCPP_ERROR(logger_, "Invalid communication_timeout_ms: %d. Must be between 1 and 1000 ms", communication_timeout_ms_);
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Parse and validate read_cycle_budget_ms (default: 15, range: 1-1000) - caps how long read()
  // may spend across all motors' syncReadPacketRx calls in one cycle; see the member's own
  // comment in the header for why this exists.
  try {
    read_cycle_budget_ms_ = std::stoi(
      info_.hardware_parameters.count("read_cycle_budget_ms") ?
      info_.hardware_parameters.at("read_cycle_budget_ms") : "15");
  } catch (const std::exception &) {
    RCLCPP_ERROR(logger_, "Invalid read_cycle_budget_ms value: '%s' (must be a valid integer)",
      info_.hardware_parameters.at("read_cycle_budget_ms").c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (read_cycle_budget_ms_ < 1 || read_cycle_budget_ms_ > 1000) {
    RCLCPP_ERROR(logger_, "Invalid read_cycle_budget_ms: %d. Must be between 1 and 1000 ms", read_cycle_budget_ms_);
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Parse boolean parameters
  enable_mock_mode_ = parse_bool_param("enable_mock_mode", false);
  use_sync_write_ = parse_bool_param("use_sync_write", true);
  reset_states_on_activate_ = parse_bool_param("reset_states_on_activate", true);
  hold_position_on_activate_ = parse_bool_param("hold_position_on_activate", false);

  // Parse proportional acceleration parameters
  try {
    proportional_acc_max_ = std::stoi(
      info_.hardware_parameters.count("proportional_acc_max") ?
      info_.hardware_parameters.at("proportional_acc_max") : "100");
  } catch (const std::exception &) {
    RCLCPP_ERROR(logger_, "Invalid proportional_acc_max value: '%s' (must be a valid integer)",
      info_.hardware_parameters.at("proportional_acc_max").c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (proportional_acc_max_ < 0 || proportional_acc_max_ > SMS_STS_MAX_ACCELERATION) {
    RCLCPP_ERROR(logger_, "Invalid proportional_acc_max: %d. Must be in [0, %d]",
      proportional_acc_max_, SMS_STS_MAX_ACCELERATION);
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Steady-state cruise deadband for velocity mode proportional acceleration.
  // Below this max Δv (rad/s), ACC=0 is sent to all wheels (hardware-native slew).
  // Seldom needs tuning; the default 0.05 rad/s is safe for most drive geometries.
  try {
    proportional_acc_deadband_rad_s_ = std::stod(
      info_.hardware_parameters.count("proportional_acc_deadband") ?
      info_.hardware_parameters.at("proportional_acc_deadband") : "0.05");
  } catch (const std::exception &) {
    RCLCPP_ERROR(logger_, "Invalid proportional_acc_deadband value: '%s' (must be a valid number)",
      info_.hardware_parameters.at("proportional_acc_deadband").c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (proportional_acc_deadband_rad_s_ < 0.0) {
    RCLCPP_ERROR(logger_, "Invalid proportional_acc_deadband: %.4f. Must be >= 0",
      proportional_acc_deadband_rad_s_);
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (proportional_acc_deadband_rad_s_ == 0.0) {
    RCLCPP_WARN(logger_, "proportional_acc_deadband is 0.0; division by zero will be avoided but proportional scaling will be disabled at zero delta.");
  }

  // Steady-state hold deadband for servo/position mode proportional velocity.
  // Below this max Δpos (rad), all joints revert to their commanded velocity.
  // ~0.01 rad ≈ 0.57° — too small a delta for synchronized arrival to be meaningful.
  // Seldom needs tuning; the default is safe for most arm/pan-tilt geometries.
  try {
    proportional_vel_deadband_rad_ = std::stod(
      info_.hardware_parameters.count("proportional_vel_deadband") ?
      info_.hardware_parameters.at("proportional_vel_deadband") : "0.01");
  } catch (const std::exception &) {
    RCLCPP_ERROR(logger_, "Invalid proportional_vel_deadband value: '%s' (must be a valid number)",
      info_.hardware_parameters.at("proportional_vel_deadband").c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (proportional_vel_deadband_rad_ < 0.0) {
    RCLCPP_ERROR(logger_, "Invalid proportional_vel_deadband: %.4f. Must be >= 0",
      proportional_vel_deadband_rad_);
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (proportional_vel_deadband_rad_ == 0.0) {
    RCLCPP_WARN(logger_, "proportional_vel_deadband is 0.0; division by zero will be avoided but proportional scaling will be disabled at zero delta.");
  }

  // Parse proportional velocity parameter (servo/position mode path)
  try {
    proportional_vel_max_ = std::stoi(
      info_.hardware_parameters.count("proportional_vel_max") ?
      info_.hardware_parameters.at("proportional_vel_max") : "0");
  } catch (const std::exception &) {
    RCLCPP_ERROR(logger_, "Invalid proportional_vel_max value: '%s' (must be a valid integer)",
      info_.hardware_parameters.at("proportional_vel_max").c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (proportional_vel_max_ < 0) {
    RCLCPP_ERROR(logger_, "Invalid proportional_vel_max: %d. Must be >= 0", proportional_vel_max_);
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(logger_, "Proportional ACC: max=%d, deadband=%.4f rad/s",
    proportional_acc_max_, proportional_acc_deadband_rad_s_);
  RCLCPP_INFO(logger_, "Proportional VEL: max=%d steps/s (%s), deadband=%.4f rad",
    proportional_vel_max_, proportional_vel_max_ > 0 ? "enabled" : "disabled",
    proportional_vel_deadband_rad_);

  // ===== Parse joint-level parameters =====
  size_t num_joints = info_.joints.size();

  if (num_joints == 0) {
    RCLCPP_ERROR(logger_, "No joints defined in hardware interface");
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(logger_, "Configuring %zu joint(s)", num_joints);

  joints_.assign(num_joints, JointConfig{});

  for (auto & handles : state_handles_) handles.assign(num_joints, nullptr);
  for (auto & handles : cmd_handles_) handles.assign(num_joints, nullptr);
  handles_bound_ = false;

  // Initialize emergency stop state
  emergency_stop_requested_ = false;
  emergency_stop_active_ = false;

  // Parse each joint
  for (size_t i = 0; i < num_joints; ++i) {
    const auto & joint = info_.joints[i];
    joints_[i].name = joint.name;

    // Parse motor_id (required per joint)
    if (!joint.parameters.count("motor_id")) {
      RCLCPP_ERROR(logger_, "Joint '%s': Missing required parameter 'motor_id'", joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    try {
      joints_[i].motor_id = std::stoi(joint.parameters.at("motor_id"));
    } catch (const std::exception &) {
      RCLCPP_ERROR(logger_, "Joint '%s': Invalid motor_id value: '%s' (must be a valid integer)",
        joint.name.c_str(), joint.parameters.at("motor_id").c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    // Validate motor ID range
    if (joints_[i].motor_id < SMS_STS_MIN_MOTOR_ID || joints_[i].motor_id > SMS_STS_MAX_MOTOR_ID) {
      RCLCPP_ERROR(logger_, "Joint '%s': Invalid motor_id %d (must be between %d and %d)",
        joint.name.c_str(), joints_[i].motor_id, SMS_STS_MIN_MOTOR_ID, SMS_STS_MAX_MOTOR_ID);
      return hardware_interface::CallbackReturn::ERROR;
    }

    // Parse operating_mode (per joint)
    if (joint.parameters.count("operating_mode")) {
      try {
        joints_[i].operating_mode = std::stoi(joint.parameters.at("operating_mode"));
      } catch (const std::exception &) {
        RCLCPP_ERROR(logger_, "Joint '%s': Invalid operating_mode value: '%s' (must be 0, 1, or 2)",
          joint.name.c_str(), joint.parameters.at("operating_mode").c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
    } else {
      // Default to velocity mode if not specified
      joints_[i].operating_mode = MODE_VELOCITY;
    }

    if (joint.parameters.count("motor_series")) {
      const std::string & series = joint.parameters.at("motor_series");
      if (series != "sts" && series != "hls") {
        RCLCPP_ERROR(logger_, "Joint '%s': Invalid motor_series '%s' (must be sts or hls)",
          joint.name.c_str(), series.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      joints_[i].is_hls = series == "hls";
    }

    // Validate operating mode (the servo's mode register; mode 3 exists on HLS only)
    const int highest_mode = joints_[i].is_hls ? hls::MODE_PWM : MODE_PWM;
    if (joints_[i].operating_mode < MODE_SERVO || joints_[i].operating_mode > highest_mode) {
      RCLCPP_ERROR(logger_, "Joint '%s': Invalid operating_mode: %d (must be 0 to %d for %s servos)",
        joint.name.c_str(), joints_[i].operating_mode, highest_mode,
        joints_[i].is_hls ? "hls" : "sts");
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (joints_[i].is_hls) {
      joints_[i].max_velocity_steps = hls::DEFAULT_MAX_VELOCITY_STEPS;
      joints_[i].velocity_max = hls::DEFAULT_MAX_VELOCITY_STEPS * conversions::STEPS_TO_RAD;
    }

    // HLS-only settings
    for (const char * param : {"current_limit", "torque_limit", "multi_turn"}) {
      if (!joint.parameters.count(param)) continue;
      const std::string & text = joint.parameters.at(param);
      if (!joints_[i].is_hls) {
        RCLCPP_ERROR(logger_, "Joint '%s': %s needs motor_series hls", joint.name.c_str(), param);
        return hardware_interface::CallbackReturn::ERROR;
      }
      const bool applies =
        std::string_view(param) == "multi_turn" ? joints_[i].operating_mode == MODE_SERVO :
        std::string_view(param) == "current_limit" ? joints_[i].operating_mode != hls::MODE_PWM : true;
      if (!applies) {
        RCLCPP_WARN(logger_, "Joint '%s': %s is ignored in operating mode %d",
          joint.name.c_str(), param, joints_[i].operating_mode);
        continue;
      }
      if (std::string_view(param) == "multi_turn") {
        joints_[i].multi_turn = text == "true";
        continue;
      }
      double value = 0.0;
      try {
        value = std::stod(text);
      } catch (const std::exception &) {
        value = -1.0;
      }
      const bool is_current = std::string_view(param) == "current_limit";
      const double highest = is_current ? hls::MAX_CURRENT_UNITS * hls::CURRENT_UNIT_A : 1.0;
      if (!(value >= (is_current ? hls::CURRENT_UNIT_A : 0.001) && value <= highest)) {
        RCLCPP_ERROR(logger_, "Joint '%s': %s '%s' must be a number in (0, %.3f]",
          joint.name.c_str(), param, text.c_str(), highest);
        return hardware_interface::CallbackReturn::ERROR;
      }
      (is_current ? joints_[i].current_limit_param : joints_[i].torque_limit) = value;
    }

    // Parse and validate optional joint limits
    if (joint.parameters.count("min_position")) {
      try {
        joints_[i].position_min = std::stod(joint.parameters.at("min_position"));
      } catch (const std::exception &) {
        RCLCPP_ERROR(logger_, "Joint '%s': Invalid min_position value: '%s' (must be a valid number)",
          joint.name.c_str(), joint.parameters.at("min_position").c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      joints_[i].has_position_limits = true;
    }
    if (joint.parameters.count("max_position")) {
      try {
        joints_[i].position_max = std::stod(joint.parameters.at("max_position"));
      } catch (const std::exception &) {
        RCLCPP_ERROR(logger_, "Joint '%s': Invalid max_position value: '%s' (must be a valid number)",
          joint.name.c_str(), joint.parameters.at("max_position").c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      joints_[i].has_position_limits = true;
    }
    if (joints_[i].has_position_limits && joints_[i].position_min >= joints_[i].position_max) {
      RCLCPP_ERROR(logger_, "Joint '%s': min_position (%.3f) must be less than max_position (%.3f)",
        joint.name.c_str(), joints_[i].position_min, joints_[i].position_max);
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.parameters.count("position_center_steps")) {
      if (joints_[i].operating_mode != MODE_SERVO) {
        RCLCPP_WARN(logger_, "Joint '%s': position_center_steps is ignored in operating mode %d (only used in position mode %d)",
          joint.name.c_str(), joints_[i].operating_mode, MODE_SERVO);
      } else {
        try {
          int center = std::stoi(joint.parameters.at("position_center_steps"));
          if (center < 0 || center > conversions::STS_MAX_POSITION) {
            RCLCPP_ERROR(logger_, "Joint '%s': position_center_steps %d out of range [0, 4095]",
              joint.name.c_str(), center);
            return hardware_interface::CallbackReturn::ERROR;
          }
          joints_[i].position_center = center;
        } catch (const std::exception &) {
          RCLCPP_ERROR(logger_, "Joint '%s': Invalid position_center_steps value: '%s'",
            joint.name.c_str(), joint.parameters.at("position_center_steps").c_str());
          return hardware_interface::CallbackReturn::ERROR;
        }
      }
    }

    // Parse motor-specific max_velocity_steps (model-dependent; per joint so different STS
    // models can share a bus). Must be parsed before max_velocity so the latter can override
    // the derived default below.
    if (joint.parameters.count("max_velocity_steps")) {
      try {
        joints_[i].max_velocity_steps = std::stoi(joint.parameters.at("max_velocity_steps"));
      } catch (const std::exception &) {
        RCLCPP_ERROR(logger_, "Joint '%s': Invalid max_velocity_steps value: '%s' (must be a valid integer)",
          joint.name.c_str(), joint.parameters.at("max_velocity_steps").c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      if (joints_[i].max_velocity_steps <= 0) {
        RCLCPP_ERROR(logger_, "Joint '%s': Invalid max_velocity_steps: %d. Must be a positive integer",
          joint.name.c_str(), joints_[i].max_velocity_steps);
        return hardware_interface::CallbackReturn::ERROR;
      }
      joints_[i].velocity_max = static_cast<double>(joints_[i].max_velocity_steps) * conversions::STEPS_TO_RAD;
    }

    if (joint.parameters.count("max_velocity")) {
      try {
        joints_[i].velocity_max = std::stod(joint.parameters.at("max_velocity"));
      } catch (const std::exception &) {
        RCLCPP_ERROR(logger_, "Joint '%s': Invalid max_velocity value: '%s' (must be a valid number)",
          joint.name.c_str(), joint.parameters.at("max_velocity").c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      if (joints_[i].velocity_max <= 0.0) {
        RCLCPP_ERROR(logger_, "Joint '%s': max_velocity must be greater than 0 (got %.3f)",
          joint.name.c_str(), joints_[i].velocity_max);
        return hardware_interface::CallbackReturn::ERROR;
      }
      joints_[i].has_velocity_limits = true;
    }

    if (joint.parameters.count("max_effort")) {
      try {
        joints_[i].effort_max = std::stod(joint.parameters.at("max_effort"));
      } catch (const std::exception &) {
        RCLCPP_ERROR(logger_, "Joint '%s': Invalid max_effort value: '%s' (must be a valid number)",
          joint.name.c_str(), joint.parameters.at("max_effort").c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      if (joints_[i].effort_max <= 0.0 || joints_[i].effort_max > 1.0) {
        RCLCPP_ERROR(logger_, "Joint '%s': max_effort must be in range (0.0, 1.0] (got %.3f)",
          joint.name.c_str(), joints_[i].effort_max);
        return hardware_interface::CallbackReturn::ERROR;
      }
      joints_[i].has_effort_limits = true;
    }

    // A joint with no command interfaces is readonly: torque disabled at activation,
    // excluded from all write loops, state still read every cycle.
    joints_[i].readonly = joint.command_interfaces.empty();

    // Validate command interfaces match operating mode (skipped for readonly joints).
    // For MODE_SERVO: only position is required. velocity (max speed for the move) and
    //   acceleration are optional — when omitted, speed 0 (= hardware max) and ACC 0
    //   (= hardware default) are used. proportional_vel_max drives velocity internally
    //   during SyncWrite when != 0.
    // For MODE_VELOCITY: only velocity is required. acceleration is optional — when omitted,
    //   proportional_acc_max drives ACC internally during SyncWrite, or ACC 0 otherwise.
    if (!joints_[i].readonly) {
      std::vector<std::string> required_cmd_interfaces;
      switch (joints_[i].operating_mode) {
        case MODE_SERVO:
          required_cmd_interfaces = {"position"};
          break;
        case MODE_VELOCITY:
          required_cmd_interfaces = {"velocity"};
          break;
        case MODE_PWM:       // HLS: constant current
        case hls::MODE_PWM:
          required_cmd_interfaces = {"effort"};
          break;
      }

      for (const auto & required_interface : required_cmd_interfaces) {
        bool found = false;
        for (const auto & cmd_interface : joint.command_interfaces) {
          if (cmd_interface.name == required_interface) {
            found = true;
            break;
          }
        }
        if (!found) {
          RCLCPP_ERROR(
            logger_,
            "Joint '%s': Missing required command interface '%s' for operating mode %d",
            joint.name.c_str(), required_interface.c_str(), joints_[i].operating_mode);
          return hardware_interface::CallbackReturn::ERROR;
        }
      }
    }

    // Optional initial position (Mode 0 only): where the servo is told to go on activation,
    // instead of the 0.0 rad every position command otherwise starts at.
    if (joint.parameters.count("initial_position")) {
      if (joints_[i].operating_mode != MODE_SERVO) {
        RCLCPP_WARN(logger_, "Joint '%s': initial_position is ignored in operating mode %d (only used in position mode %d)",
          joint.name.c_str(), joints_[i].operating_mode, MODE_SERVO);
      } else {
        double initial = 0.0;
        try {
          initial = std::stod(joint.parameters.at("initial_position"));
        } catch (const std::exception &) {
          RCLCPP_ERROR(logger_, "Joint '%s': Invalid initial_position value: '%s' (must be a valid number)",
            joint.name.c_str(), joint.parameters.at("initial_position").c_str());
          return hardware_interface::CallbackReturn::ERROR;
        }
        if (!std::isfinite(initial) ||
          (joints_[i].has_position_limits &&
          (initial < joints_[i].position_min || initial > joints_[i].position_max)))
        {
          RCLCPP_ERROR(logger_, "Joint '%s': initial_position %.3f is not finite or outside the position limits [%.3f, %.3f]",
            joint.name.c_str(), initial, joints_[i].position_min, joints_[i].position_max);
          return hardware_interface::CallbackReturn::ERROR;
        }
        joints_[i].initial_position = initial;
      }
    }

    for (const auto & cmd_interface : joint.command_interfaces) {
      if (cmd_interface.name == "current_limit" &&
        !(joints_[i].is_hls && joints_[i].operating_mode <= MODE_VELOCITY))
      {
        RCLCPP_WARN(logger_, "Joint '%s': the current_limit command is ignored (HLS modes 0 and 1 only)",
          joint.name.c_str());
      }
    }

    RCLCPP_INFO(logger_, "Joint '%s': motor_id=%d, mode=%d, read-only=%s, limits: pos[%.2f, %.2f] vel[%.2f] eff[%.2f], max_velocity_steps=%d",
      joint.name.c_str(), joints_[i].motor_id, joints_[i].operating_mode,
      joints_[i].readonly ? "true" : "false",
      joints_[i].position_min, joints_[i].position_max, joints_[i].velocity_max, joints_[i].effort_max, joints_[i].max_velocity_steps);

    // Parse optional EEPROM settings (absent = do not write, preserve the servo's value).
    // Settings that do not apply to this operating mode (e.g. d_coefficient outside position mode,
    // PID in PWM mode, deadband outside position mode) are ignored with a warning.
    for (const auto & spec : eeprom_specs()) {
      if (!joint.parameters.count(spec.param)) continue;
      if (joints_[i].is_hls && spec.hls_max_value < 0) {
        // Ignored, not fatal: a URDF written for STS still starts after a motor is swapped.
        RCLCPP_WARN(logger_, "Joint '%s': %s is ignored, HLS servos do not have it", joint.name.c_str(), spec.param);
        continue;
      }
      if (!(spec.mode_mask & (1u << joints_[i].operating_mode))) {
        RCLCPP_WARN(logger_, "Joint '%s': %s is ignored in operating mode %d",
          joint.name.c_str(), spec.param, joints_[i].operating_mode);
        continue;
      }
      int val = 0;
      try {
        val = std::stoi(joint.parameters.at(spec.param));
      } catch (const std::exception &) {
        RCLCPP_ERROR(logger_, "Joint '%s': Invalid %s value: '%s' (must be a valid integer)",
          joint.name.c_str(), spec.param, joint.parameters.at(spec.param).c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      const int max_value = joints_[i].is_hls ? spec.hls_max_value : spec.max_value;
      if (val < spec.min_value || val > max_value) {
        RCLCPP_ERROR(logger_, "Joint '%s': %s=%d out of range [%d, %d]",
          joint.name.c_str(), spec.param, val, spec.min_value, max_value);
        return hardware_interface::CallbackReturn::ERROR;
      }
      joints_[i].eeprom[spec.reg] = val;
    }
  }

  // Check for duplicate motor IDs
  for (size_t i = 0; i < num_joints; ++i) {
    for (size_t j = i + 1; j < num_joints; ++j) {
      if (joints_[i].motor_id == joints_[j].motor_id) {
        RCLCPP_ERROR(logger_, "Duplicate motor_id %d found in joints '%s' and '%s'",
          joints_[i].motor_id, joints_[i].name.c_str(), joints_[j].name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
    }
  }

  // Pre-compute motor groupings by operating mode (static after init).
  // Readonly joints are excluded — they are never written in the control loop.
  for (size_t i = 0; i < num_joints; ++i) {
    if (joints_[i].readonly) continue;
    switch (joints_[i].operating_mode) {
      case MODE_SERVO:
        servo_motor_indices_.push_back(i);
        servo_sync_ids_.push_back(static_cast<u8>(joints_[i].motor_id));
        break;
      case MODE_VELOCITY:
        velocity_motor_indices_.push_back(i);
        velocity_sync_ids_.push_back(static_cast<u8>(joints_[i].motor_id));
        break;
      case MODE_PWM:       // HLS: constant current
      case hls::MODE_PWM:
        if (joints_[i].is_hls) {
          hls_effort_indices_.push_back(i);
        } else {
          pwm_motor_indices_.push_back(i);
          pwm_sync_ids_.push_back(static_cast<u8>(joints_[i].motor_id));
        }
        break;
    }
  }
  // Pre-allocate SyncWrite data buffers (IDs are fixed, data overwritten each cycle)
  servo_sync_positions_.resize(servo_motor_indices_.size());
  servo_sync_speeds_.resize(servo_motor_indices_.size());
  servo_sync_accelerations_.resize(servo_motor_indices_.size());
  servo_sync_deltas_.resize(servo_motor_indices_.size());
  velocity_sync_velocities_.resize(velocity_motor_indices_.size());
  velocity_sync_accelerations_.resize(velocity_motor_indices_.size());
  velocity_sync_deltas_.resize(velocity_motor_indices_.size());
  pwm_sync_pwm_values_.resize(pwm_motor_indices_.size());
  split_sts_ids_.reserve(num_joints);
  split_sts_values_.reserve(num_joints);
  split_sts_speeds_.reserve(num_joints);
  split_sts_accelerations_.reserve(num_joints);
  hls_sync_ids_.reserve(num_joints);
  hls_sync_data_.reserve(num_joints * hls::GOAL_BLOCK_LEN);

  RCLCPP_INFO(logger_, "Motor groupings: %zu servo, %zu velocity, %zu STS PWM, %zu HLS effort",
    servo_motor_indices_.size(), velocity_motor_indices_.size(), pwm_motor_indices_.size(),
    hls_effort_indices_.size());

  // Validate proportional_vel_max_ against the tightest per-joint max_velocity_steps among
  // servo-mode joints (SyncWritePosEx speed field is shared, so it can't exceed any of them).
  if (proportional_vel_max_ > 0 && !servo_motor_indices_.empty()) {
    int min_max_velocity_steps = joints_[servo_motor_indices_[0]].max_velocity_steps;
    for (size_t idx : servo_motor_indices_) {
      min_max_velocity_steps = std::min(min_max_velocity_steps, joints_[idx].max_velocity_steps);
    }
    if (proportional_vel_max_ > min_max_velocity_steps) {
      RCLCPP_ERROR(logger_,
        "Invalid proportional_vel_max: %d. Must be <= %d (smallest max_velocity_steps among servo-mode joints)",
        proportional_vel_max_, min_max_velocity_steps);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  // Warn when proportional coordination parameters are configured but cannot take effect.
  // SyncWrite (and therefore proportional scaling) requires >1 joint in the same mode.
  if (proportional_vel_max_ > 0 && servo_motor_indices_.size() <= 1) {
    RCLCPP_WARN(logger_,
      "proportional_vel_max=%d is set but only %zu servo joint(s) configured. "
      "SyncWrite requires >1 joints in the same mode; proportional_vel_max has no effect.",
      proportional_vel_max_, servo_motor_indices_.size());
  }
  if (proportional_acc_max_ != 0 && velocity_motor_indices_.size() == 0) {
    // No velocity joints at all — proportional_acc_max is meaningless; silence it automatically
    // so the URDF does not need to explicitly set proportional_acc_max=0 for position-only configs.
    RCLCPP_DEBUG(logger_,
      "proportional_acc_max=%d has no effect (no velocity joints configured); auto-disabling.",
      proportional_acc_max_);
    proportional_acc_max_ = 0;
  } else if (proportional_acc_max_ != 0 && velocity_motor_indices_.size() == 1) {
    RCLCPP_WARN(logger_,
      "proportional_acc_max=%d is set but only %zu velocity joint(s) configured. "
      "SyncWrite requires >1 joints in the same mode; proportional_acc_max has no effect.",
      proportional_acc_max_, velocity_motor_indices_.size());
  }

  // Initialize error tracking
  consecutive_read_errors_ = 0;
  consecutive_write_errors_ = 0;

  const size_t readonly_count = std::count_if(joints_.begin(), joints_.end(),
    [](const JointConfig & j) { return j.readonly; });
  RCLCPP_INFO(logger_, "Initialization complete: %zu joints (%zu read-only), port=%s, baud=%d, sync_write=%s, mock=%s",
    num_joints, readonly_count, serial_port_.c_str(), baud_rate_,
    use_sync_write_ ? "true" : "false",
    enable_mock_mode_ ? "true" : "false");

  return hardware_interface::CallbackReturn::SUCCESS;
}

/** @brief Initialize serial communication and verify motors */
hardware_interface::CallbackReturn FeetechHardwareInterface::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(logger_, "Configuring Feetech hardware interface...");

  bind_handles();

  // Create ROS 2 node for emergency stop service (both mock and real hardware)
  if (!node_) {
    node_ = std::make_shared<rclcpp::Node>("feetech_hardware_interface_node");
    RCLCPP_INFO(logger_, "Created ROS 2 node for emergency stop service");

    // Ping retry/backoff, yaml-configurable via /**/feetech_hardware_interface_node.
    node_->declare_parameter<int>("configure_ping_retry_attempts", configure_ping_retry_attempts_);
    node_->declare_parameter<int>("configure_ping_retry_delay_ms", configure_ping_retry_delay_ms_);
    node_->declare_parameter<int>("recovery_ping_retry_attempts", recovery_ping_retry_attempts_);
    node_->declare_parameter<int>("recovery_ping_retry_delay_ms", recovery_ping_retry_delay_ms_);
    configure_ping_retry_attempts_ = node_->get_parameter("configure_ping_retry_attempts").as_int();
    configure_ping_retry_delay_ms_ = node_->get_parameter("configure_ping_retry_delay_ms").as_int();
    recovery_ping_retry_attempts_ = node_->get_parameter("recovery_ping_retry_attempts").as_int();
    recovery_ping_retry_delay_ms_ = node_->get_parameter("recovery_ping_retry_delay_ms").as_int();
  }

  // Create emergency stop service server (both mock and real hardware)
  emergency_stop_service_ = node_->create_service<std_srvs::srv::SetBool>(
    "emergency_stop",
    std::bind(&FeetechHardwareInterface::emergency_stop_callback, this,
      std::placeholders::_1, std::placeholders::_2));

  // One-key midpoint calibration is a general hardware-maintenance utility:
  // CalibrationOfs is a protocol-level servo command, independent of operating_mode.
  one_key_calibration_service_ = node_->create_service<feetech_hardware_interface::srv::OneKeyCalibration>(
    "one_key_calibration",
    std::bind(&FeetechHardwareInterface::one_key_calibration_callback, this,
      std::placeholders::_1, std::placeholders::_2));

  // Enable service introspection: publishes full request/response content to
  // /emergency_stop/_service_event for monitoring activations and releases.
  //
  // /emergency_stop reflects ongoing safety state, not a one-shot action, so this uses
  // transient-local durability (depth 2, enough to cache the last request+response pair)
  // instead of the volatile system default: a late-joining subscriber - e.g. lekiwi_audio's
  // indicator_node, or bool_toggle_node syncing its own belief about current state - gets
  // the current e-stop state replayed on connect rather than waiting for the next toggle.
  // The liveliness lease lets a subscriber notice if this node dies without a clean exit.
  const auto safety_qos = rclcpp::QoS(2)
    .reliable()
    .transient_local()
    .liveliness(rclcpp::LivelinessPolicy::Automatic)
    .liveliness_lease_duration(rclcpp::Duration(std::chrono::seconds(1)));

  emergency_stop_service_->configure_introspection(
    node_->get_clock(),
    safety_qos,
    RCL_SERVICE_INTROSPECTION_CONTENTS);

  one_key_calibration_service_->configure_introspection(
    node_->get_clock(),
    safety_qos,
    RCL_SERVICE_INTROSPECTION_CONTENTS);
  RCLCPP_INFO(logger_, "Created /emergency_stop and /one_key_calibration services with introspection enabled");

  // Skip serial port initialization in mock mode
  if (enable_mock_mode_) {
    RCLCPP_INFO(logger_, "Mock mode enabled - skipping serial port initialization");
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  // Create serial connection
  servo_ = std::make_shared<SdkPort>();

  if (std::string lock_error; !port_lock_.acquire(serial_port_, lock_error)) {
    RCLCPP_ERROR(logger_, "Serial port not available: %s", lock_error.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (!servo_->begin(baud_rate_, serial_port_.c_str())) {
    port_lock_.release();
    RCLCPP_ERROR(logger_, "Failed to open serial port %s at baud rate %d",
      serial_port_.c_str(), baud_rate_);
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Set communication timeout
  servo_->IOTimeOut = communication_timeout_ms_;
  arm_crash_torque_off();

  RCLCPP_INFO(logger_, "Opened serial port %s at baud rate %d with %d ms timeout",
    serial_port_.c_str(), baud_rate_, communication_timeout_ms_);

  // Pre-allocate the SyncRead response buffer (read() polls every motor - readonly
  // included - each cycle, so this list is independent from the write-side sync groupings).
  read_sync_ids_.clear();
  for (const auto & joint : joints_) {
    read_sync_ids_.push_back(static_cast<u8>(joint.motor_id));
  }
  servo_->syncReadBegin(read_sync_ids_.size(), SYNC_READ_FEEDBACK_LEN);

  // Verify communication with all motors, retrying each ping (bus may still be settling).
  for (size_t i = 0; i < joints_.size(); ++i) {
    bool responded = false;
    int servo_error = 0;
    for (int attempt = 1; attempt <= configure_ping_retry_attempts_; ++attempt) {
      if (servo_->Ping(joints_[i].motor_id) != -1) {
        responded = true;
        break;
      }
      servo_error = servo_->getErr();
      if (attempt < configure_ping_retry_attempts_) {
        RCLCPP_WARN(logger_, "Motor %d (joint '%s') ping %d/%d failed, retrying...",
          joints_[i].motor_id, joints_[i].name.c_str(), attempt, configure_ping_retry_attempts_);
        std::this_thread::sleep_for(std::chrono::milliseconds(configure_ping_retry_delay_ms_));
      }
    }
    if (!responded) {
      RCLCPP_ERROR(logger_, "Failed to ping motor %d (joint '%s') after %d attempts - servo error: %s",
        joints_[i].motor_id, joints_[i].name.c_str(), configure_ping_retry_attempts_,
        fault_text(i, servo_error).c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    RCLCPP_INFO(logger_, "Motor %d (joint '%s') responded to ping",
      joints_[i].motor_id, joints_[i].name.c_str());

    // Read-only identification, so a motor of another model on a shared bus is noticed: the
    // firmware version (addr 0/1) and the model number (addr 3/4). Nothing is written, and a
    // failed read only warns. Use it to check that the specs typed for this joint (max_velocity_steps,
    // protection_current) belong to the motor that is actually fitted.
    uint8_t identity[SMS_STS_MODEL_H + 1] = {};
    if (servo_->Read(static_cast<u8>(joints_[i].motor_id), 0, identity, sizeof(identity)) ==
      static_cast<int>(sizeof(identity)))
    {
      RCLCPP_INFO(logger_, "Motor %d (joint '%s'): %s",
        joints_[i].motor_id, joints_[i].name.c_str(),
        conversions::describe_servo_identity(identity).c_str());
      // A wrong series is dangerous: the two use different speed units and registers, so an
      // HLS servo driven as STS runs at full speed for a small velocity command.
      if ((identity[hls::REG_MODEL_MAJOR] == hls::MODEL_MAJOR) != joints_[i].is_hls) {
        RCLCPP_ERROR(logger_, "Motor %d (joint '%s') is %s HLS servo but motor_series is %s",
          joints_[i].motor_id, joints_[i].name.c_str(),
          joints_[i].is_hls ? "not an" : "an", joints_[i].is_hls ? "hls" : "sts");
        return hardware_interface::CallbackReturn::ERROR;
      }
    } else if (joints_[i].is_hls) {
      RCLCPP_ERROR(logger_, "Motor %d (joint '%s'): could not read the model number to confirm motor_series hls",
        joints_[i].motor_id, joints_[i].name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    } else {
      RCLCPP_WARN(logger_, "Motor %d (joint '%s'): could not read the model number",
        joints_[i].motor_id, joints_[i].name.c_str());
    }
  }

  // Write the optional per-joint EEPROM settings (only those set in the URDF). on_init() has
  // already dropped settings that do not apply to the joint's operating mode.
  for (const auto & joint : joints_) {
    std::string written;
    for (const auto & spec : eeprom_specs()) {
      const auto & value = joint.eeprom[spec.reg];
      if (!value.has_value()) continue;
      if (auto r = check(spec.write(*servo_, joint.motor_id, joint.operating_mode, *value), spec.sdk_call); r.has_value()) {
        RCLCPP_ERROR(logger_, "Motor %d (joint '%s'): %s", joint.motor_id, joint.name.c_str(), r->c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      written += (written.empty() ? "" : ", ") + std::string(spec.param) + "=" + std::to_string(*value);
      // HLS copies the PID gains from EEPROM to SRAM only at power-on: write both.
      if (joint.is_hls) {
        const int sram =
          spec.reg == EEPROM_P_COEF ? hls::REG_KP :
          spec.reg == EEPROM_D_COEF ? hls::REG_KD :
          (spec.reg == EEPROM_I_COEF && joint.operating_mode == MODE_VELOCITY) ? hls::REG_KI : -1;
        if (sram >= 0) {
          if (auto r = check(servo_->writeByte(joint.motor_id, static_cast<u8>(sram), static_cast<u8>(*value)), spec.sdk_call); r.has_value()) {
            RCLCPP_ERROR(logger_, "Motor %d (joint '%s'): %s", joint.motor_id, joint.name.c_str(), r->c_str());
            return hardware_interface::CallbackReturn::ERROR;
          }
        }
      }
    }
    if (!written.empty()) {
      RCLCPP_INFO(logger_, "Motor %d (joint '%s'): wrote EEPROM settings: %s",
        joint.motor_id, joint.name.c_str(), written.c_str());
    }
  }

  // HLS register 44 is the current limit, and 0 means the servo does not move. Every HLS goal
  // write carries it, so resolve it now: the URDF value, else the servo's protection current.
  for (auto & joint : joints_) {
    if (!joint.is_hls) continue;
    joint.current_limit_units = joint.current_limit_param > 0.0 ?
      hls::amps_to_units(joint.current_limit_param) :
      servo_->readWord(joint.motor_id, hls::REG_PROTECTION_CURRENT);
    if (joint.current_limit_units <= 0) {
      RCLCPP_ERROR(logger_, "Motor %d (joint '%s'): no current limit (protection current reads %d). Set current_limit",
        joint.motor_id, joint.name.c_str(), joint.current_limit_units);
      return hardware_interface::CallbackReturn::ERROR;
    }
    joint.current_limit_units = std::min(joint.current_limit_units, hls::MAX_CURRENT_UNITS);
    RCLCPP_INFO(logger_, "Motor %d (joint '%s'): HLS current limit %.2f A",
      joint.motor_id, joint.name.c_str(), joint.current_limit_units * hls::CURRENT_UNIT_A);
  }

  // Write each position-mode joint's URDF limits into the servo's own angle-limit registers, so
  // the servo itself enforces them. Limits left in EEPROM by an earlier calibration (e.g.
  // LeRobot's) otherwise silently stop a joint short of its URDF range. Written only when they
  // differ, to spare the EEPROM; read-only joints are never touched.
  for (const auto & joint : joints_) {
    if (joint.readonly || joint.operating_mode != MODE_SERVO ||
      !(joint.has_position_limits || joint.multi_turn)) continue;
    auto [lo, hi] = conversions::position_limits_to_raw(
      joint.position_min, joint.position_max, joint.position_center);
    // Both limits 0 selects multi-turn mode; the URDF limits then apply in software only.
    if (joint.multi_turn) lo = hi = 0;
    if (lo >= hi && !joint.multi_turn) {
      RCLCPP_ERROR(logger_, "Motor %d (joint '%s'): position limits [%.3f, %.3f] rad leave no servo range ([%d, %d] steps with center %d)",
        joint.motor_id, joint.name.c_str(), joint.position_min, joint.position_max, lo, hi, joint.position_center);
      return hardware_interface::CallbackReturn::ERROR;
    }
    // A failed read returns -1, which never equals lo/hi, so it falls through to the write.
    const int old_lo = servo_->ReadMinAngleLimit(joint.motor_id);
    const int old_hi = servo_->ReadMaxAngleLimit(joint.motor_id);
    if (old_lo == lo && old_hi == hi) continue;
    for (const auto & r : {
        check(servo_->WriteMinAngleLimit(joint.motor_id, static_cast<u16>(lo)), "WriteMinAngleLimit"),
        check(servo_->WriteMaxAngleLimit(joint.motor_id, static_cast<u16>(hi)), "WriteMaxAngleLimit")}) {
      if (r.has_value()) {
        RCLCPP_ERROR(logger_, "Motor %d (joint '%s'): %s", joint.motor_id, joint.name.c_str(), r->c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
    }
    RCLCPP_INFO(logger_, "Motor %d (joint '%s'): servo angle limits [%d, %d] -> [%d, %d] steps, from position limits [%.3f, %.3f] rad",
      joint.motor_id, joint.name.c_str(), old_lo, old_hi, lo, hi, joint.position_min, joint.position_max);
  }

  RCLCPP_INFO(logger_, "Configuration complete");

  return hardware_interface::CallbackReturn::SUCCESS;
}

/** @brief Set operating modes, enable torque, and read initial states */
hardware_interface::CallbackReturn FeetechHardwareInterface::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(
    logger_,
    "Activating Feetech hardware interface...");

  // Skip hardware activation in mock mode
  if (enable_mock_mode_) {
    RCLCPP_INFO(
      logger_,
      "Mock mode: Motors initialized (simulated)");

    // Reset position and velocity for all joints (if enabled). A joint with an initial_position
    // starts there (nothing physical to drive); the rest start at zero.
    if (reset_states_on_activate_) {
      for (size_t i = 0; i < joints_.size(); ++i) {
        put_state(ST_POSITION, i, joints_[i].initial_position.value_or(0.0));
        put_state(ST_VELOCITY, i, 0.0);
      }
      RCLCPP_INFO(logger_, "Mock mode: Odometry initialized (position at initial_position or zero, velocity zero)");
    } else {
      RCLCPP_INFO(logger_, "Mock mode: State reset disabled - preserving existing odometry");
    }

    // Hold position: command the simulated servos to where they already are.
    if (hold_position_on_activate_) {
      for (size_t i = 0; i < joints_.size(); ++i) {
        if (joints_[i].operating_mode == MODE_SERVO && !joints_[i].readonly) {
          put_cmd(CMD_POSITION, i, state_val(ST_POSITION, i));
        }
      }
    }

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  // Initialize all motors. Readonly joints get torque disabled and are never commanded.
  for (size_t i = 0; i < joints_.size(); ++i) {
    u8 enable_torque = joints_[i].readonly ? 0 : 1;
    if (joints_[i].is_hls) {
      if (auto r = init_hls_motor(i); r.has_value()) {
        RCLCPP_ERROR(logger_, "Motor %d (joint '%s') in mode %d: %s",
          joints_[i].motor_id, joints_[i].name.c_str(), joints_[i].operating_mode, r->c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
    } else if (auto r = check(servo_->InitMotor(joints_[i].motor_id, joints_[i].operating_mode, enable_torque), "InitMotor"); r.has_value()) {
      RCLCPP_ERROR(logger_, "Motor %d (joint '%s') in mode %d: %s",
        joints_[i].motor_id, joints_[i].name.c_str(), joints_[i].operating_mode, r->c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(logger_, "Motor %d (joint '%s') initialized in mode %d, torque %s",
      joints_[i].motor_id, joints_[i].name.c_str(), joints_[i].operating_mode,
      joints_[i].readonly ? "disabled (read-only)" : "enabled");
  }

  // Zero position and velocity for all joints to initialize odometry (if enabled)
  if (reset_states_on_activate_) {
    for (size_t i = 0; i < joints_.size(); ++i) {
      put_state(ST_POSITION, i, 0.0);
      put_state(ST_VELOCITY, i, 0.0);
    }
    RCLCPP_INFO(logger_, "All motors activated and ready - odometry initialized to zero (position and velocity)");
  } else {
    RCLCPP_INFO(logger_, "All motors activated and ready - state reset disabled, preserving existing odometry");
  }

  // Independent of reset_states_on_activate: that flag decides what odometry reports, this one
  // decides where the servos are told to go. Without it the position command stays at its initial
  // 0.0 and write() sends it as a target until a controller writes its own command.
  if (hold_position_on_activate_ && !seed_servo_commands_from_feedback()) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

/** @brief Describe the state interfaces not declared in the URDF (all 7 are always exported) */
std::vector<hardware_interface::InterfaceDescription>
FeetechHardwareInterface::export_unlisted_state_interface_descriptions()
{
  std::vector<hardware_interface::InterfaceDescription> descriptions;

  for (const auto & joint : info_.joints) {
    for (const char * name : kStateNames) {
      const bool declared = std::any_of(
        joint.state_interfaces.begin(), joint.state_interfaces.end(),
        [name](const hardware_interface::InterfaceInfo & si) {return si.name == name;});
      if (!declared) {
        hardware_interface::InterfaceInfo info;
        info.name = name;
        descriptions.emplace_back(joint.name, info);
      }
    }
  }

  return descriptions;
}

/** @brief Fetch the framework-owned handles and set initial values on first bind */
void FeetechHardwareInterface::bind_handles()
{
  const bool first_bind = !handles_bound_;
  const size_t num_joints = joints_.size();

  for (size_t k = 0; k < STATE_KIND_COUNT; ++k) {
    state_handles_[k].assign(num_joints, nullptr);
    for (size_t i = 0; i < num_joints; ++i) {
      const std::string name = joints_[i].name + "/" + kStateNames[k];
      if (has_state(name)) {
        state_handles_[k][i] = get_state_interface_handle(name);
        if (first_bind) put_state(static_cast<StateKind>(k), i, 0.0);
      }
    }
  }

  for (size_t k = 0; k < CMD_KIND_COUNT; ++k) {
    cmd_handles_[k].assign(num_joints, nullptr);
    for (size_t i = 0; i < num_joints; ++i) {
      const std::string name = joints_[i].name + "/" + kCommandNames[k];
      if (has_command(name)) {
        cmd_handles_[k][i] = get_command_interface_handle(name);
        if (first_bind) put_cmd(static_cast<CmdKind>(k), i, cmd_default(static_cast<CmdKind>(k), i));
      }
    }
  }

  handles_bound_ = true;
}

/** @brief Value of a command that is not declared in the URDF or not yet written */
double FeetechHardwareInterface::cmd_default(CmdKind kind, size_t i) const
{
  // Position-mode joints need a non-zero ACC or the servo ignores the Speed we send
  // (see DEFAULT_ACCELERATION). Velocity-mode (wheel) joints keep ACC=0 for proportional scaling.
  if (kind == CMD_ACCELERATION && joints_[i].operating_mode == MODE_SERVO) {
    return DEFAULT_ACCELERATION;
  }
  // NaN = no current_limit command: use the joint's limit (resolved in on_configure()).
  if (kind == CMD_CURRENT_LIMIT) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  // The servo is sent this position on activation until a controller writes its own command.
  if (kind == CMD_POSITION && joints_[i].initial_position.has_value()) {
    return *joints_[i].initial_position;
  }
  return 0.0;
}

/** @brief Read a joint state (0.0 if the handle is absent) */
double FeetechHardwareInterface::state_val(StateKind kind, size_t i) const
{
  const auto & handle = state_handles_[kind][i];
  double value = 0.0;
  if (handle) (void)handle->get_value(value, true);
  return value;
}

/** @brief Write a joint state (no-op if the handle is absent) */
void FeetechHardwareInterface::put_state(StateKind kind, size_t i, double value)
{
  const auto & handle = state_handles_[kind][i];
  if (handle) (void)set_state(handle, value, true);
}

/** @brief Read a joint command (cmd_default() if the interface is not declared) */
double FeetechHardwareInterface::cmd_val(CmdKind kind, size_t i) const
{
  const auto & handle = cmd_handles_[kind][i];
  double value = cmd_default(kind, i);
  if (handle) (void)handle->get_value(value, true);
  return value;
}

/** @brief Write a joint command (no-op if the interface is not declared) */
void FeetechHardwareInterface::put_cmd(CmdKind kind, size_t i, double value)
{
  const auto & handle = cmd_handles_[kind][i];
  if (handle) (void)set_command(handle, value, true);
}

/** @brief Read motor states from hardware */
hardware_interface::return_type FeetechHardwareInterface::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  // Process ROS 2 callbacks (the /emergency_stop and /one_key_calibration services)
  if (node_) {
    rclcpp::spin_some(node_);
  }

  // Mock mode: simulate hardware behavior using state variables directly
  if (enable_mock_mode_) {
    double dt = period.seconds();

    for (size_t i = 0; i < joints_.size(); ++i) {
      double prev_position = state_val(ST_POSITION, i);

      switch (joints_[i].operating_mode) {
        case MODE_SERVO: {
          // Simulate position control with first-order response
          double position_error = cmd_val(CMD_POSITION, i) - state_val(ST_POSITION, i);
          double max_step = cmd_val(CMD_VELOCITY, i) * dt;
          if (std::abs(position_error) > max_step && max_step > 0) {
            put_state(ST_POSITION, i, state_val(ST_POSITION, i) + ((position_error > 0 ? max_step : -max_step)));
          } else {
            put_state(ST_POSITION, i, cmd_val(CMD_POSITION, i));
          }
          put_state(ST_VELOCITY, i, (state_val(ST_POSITION, i) - prev_position) / (dt > 0 ? dt : 0.001));
          break;
        }
        case MODE_VELOCITY:
          // Simulate velocity control
          put_state(ST_VELOCITY, i, cmd_val(CMD_VELOCITY, i));
          put_state(ST_POSITION, i, state_val(ST_POSITION, i) + (state_val(ST_VELOCITY, i) * dt));
          break;
        case MODE_PWM:       // HLS: constant current
        case hls::MODE_PWM:
          // Simulate PWM as torque control
          put_state(ST_VELOCITY, i, cmd_val(CMD_EFFORT, i) * 10.0);
          put_state(ST_POSITION, i, state_val(ST_POSITION, i) + (state_val(ST_VELOCITY, i) * dt));
          break;
      }

      // Simulate load based on velocity (convert simulated load percentage to effort units)
      double simulated_load_percentage = state_val(ST_VELOCITY, i) / (joints_[i].max_velocity_steps * conversions::STEPS_TO_RAD) * 100.0;
      simulated_load_percentage = std::clamp(simulated_load_percentage, -100.0, 100.0);
      // Motor load is absolute - doesn't depend on max_effort limit
      put_state(ST_EFFORT, i, simulated_load_percentage / 100.0);

      // Simulate voltage (STS3215 nominal: 12V, range: 10-14V under load)
      double voltage_drop = std::abs(state_val(ST_EFFORT, i)) * 0.5;  // Up to 0.5V drop at max load
      put_state(ST_VOLTAGE, i, 12.0 - voltage_drop);

      // Simulate temperature (ambient ~25°C + heating from load/velocity)
      double thermal_load = std::abs(state_val(ST_VELOCITY, i)) * 2.0 + std::abs(state_val(ST_EFFORT, i)) * 5.0;
      put_state(ST_TEMPERATURE, i, 25.0 + thermal_load);

      // Simulate current (proportional to effort: ~0-1000mA at full load)
      put_state(ST_CURRENT, i, std::abs(state_val(ST_EFFORT, i)) * 1.0);  // ~1A at max effort

      // Update is_moving state
      put_state(ST_IS_MOVING, i, (std::abs(state_val(ST_VELOCITY, i)) > 0.01) ? 1.0 : 0.0);
    }

    return hardware_interface::return_type::OK;
  }

  // Real hardware mode: one SyncRead transaction covers every motor's feedback block
  // (PRESENT_POSITION_L..PRESENT_CURRENT_H) instead of N sequential per-motor FeedBack()
  // round-trips - collapses N blocking serial waits into 1, matching the write path's
  // existing SyncWrite pattern (use_sync_write_). read_cycle_budget_ms_ (below) is what
  // actually keeps this inside its real-time budget when motors don't respond - SyncRead
  // alone only helps in the healthy case; a single unresponsive motor can still block for
  // up to communication_timeout_ms_ on its own, and those stack per motor within one cycle.
  servo_->syncReadPacketTx(
    read_sync_ids_.data(), static_cast<u8>(read_sync_ids_.size()),
    SMS_STS_PRESENT_POSITION_L, SYNC_READ_FEEDBACK_LEN);

  const auto read_cycle_deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(read_cycle_budget_ms_);

  for (size_t i = 0; i < joints_.size(); ++i) {
    u8 feedback[SYNC_READ_FEEDBACK_LEN];
    if (std::chrono::steady_clock::now() >= read_cycle_deadline) {
      // Not a communication failure - we simply ran out of time this cycle to even ask this
      // motor (syncReadPacketRx can itself block up to communication_timeout_ms_, which would
      // only make the overrun worse). Deliberately does NOT touch consecutive_read_errors_,
      // which is reserved for motors we actually queried and got no valid response from:
      // counting "never asked" the same as "asked and failed" let a single genuinely slow
      // motor cascade into up to N synthetic failures within microseconds, tripping recovery
      // far more readily than intended (confirmed: this alone made the error/recovery cascade
      // fire more often, not less, after this budget was first introduced). Keep this motor's
      // last known state and retry it fresh next cycle.
      RCLCPP_WARN_THROTTLE(
        logger_,
        throttle_clock_, 1000,
        "Skipped reading motor %d (joint '%s') this cycle - read() cycle time budget (%dms) "
        "exhausted",
        joints_[i].motor_id, joints_[i].name.c_str(), read_cycle_budget_ms_);
      continue;
    }

    int result = servo_->syncReadPacketRx(read_sync_ids_[i], feedback);
    if (result != SYNC_READ_FEEDBACK_LEN) {
      consecutive_read_errors_++;
      RCLCPP_WARN_THROTTLE(
        logger_,
        throttle_clock_, 1000,
        "Failed to read feedback from motor %d (joint '%s') via SyncRead - error count: %d/%d",
        joints_[i].motor_id, joints_[i].name.c_str(),
        consecutive_read_errors_, MAX_CONSECUTIVE_ERRORS);

      if (consecutive_read_errors_ >= MAX_CONSECUTIVE_ERRORS) {
        RCLCPP_ERROR(
          logger_,
          "Too many consecutive read errors (%d) - last failure on motor %d (joint '%s'), attempting recovery...",
          consecutive_read_errors_, joints_[i].motor_id, joints_[i].name.c_str());

        if (attempt_error_recovery()) {
          RCLCPP_INFO(
            logger_,
            "Error recovery successful");
          consecutive_read_errors_ = 0;
        } else {
          RCLCPP_ERROR(
            logger_,
            "Error recovery failed");
          return hardware_interface::return_type::ERROR;
        }
      }
      // Below threshold: tolerate the glitch, keep this motor's last known state, keep polling
      // the rest instead of failing the whole read cycle over one transient error.
      continue;
    }

    // Reset error counter on successful read
    consecutive_read_errors_ = 0;

    // Decode the feedback block directly - offsets match SMS_STS_PRESENT_* register addresses
    // relative to SMS_STS_PRESENT_POSITION_L, same layout FeedBack()/Read*(-1) used internally.
    int raw_position = ServoUtils::readSignedWordFromBuffer(
      feedback,
      SMS_STS_PRESENT_POSITION_L - SMS_STS_PRESENT_POSITION_L,
      SMS_STS_PRESENT_POSITION_H - SMS_STS_PRESENT_POSITION_L,
      SMS_STS_DIRECTION_BIT_POS);
    put_state(ST_POSITION, i, conversions::raw_position_to_radians(raw_position, joints_[i].position_center));

    // Always clamp the reported position to URDF limits. A joint can drift past software limits
    // under gravity during estop, or be physically moved outside limits before startup. Clamping
    // here prevents JointSaturationLimiter from deactivating the controller; write() already
    // clamps commands, so the motor will be commanded to the nearest limit and return to range.
    if (joints_[i].has_position_limits) {
      put_state(ST_POSITION, i, std::clamp(state_val(ST_POSITION, i), joints_[i].position_min, joints_[i].position_max));
    }

    int raw_velocity = ServoUtils::readSignedWordFromBuffer(
      feedback,
      SMS_STS_PRESENT_SPEED_L - SMS_STS_PRESENT_POSITION_L,
      SMS_STS_PRESENT_SPEED_H - SMS_STS_PRESENT_POSITION_L,
      SMS_STS_DIRECTION_BIT_POS);
    put_state(ST_VELOCITY, i, conversions::raw_velocity_to_rad_s(
        joints_[i].is_hls ? raw_velocity * hls::STEPS_PER_SPEED_UNIT : raw_velocity));

    int raw_load = ServoUtils::readSignedWordFromBuffer(
      feedback,
      SMS_STS_PRESENT_LOAD_L - SMS_STS_PRESENT_POSITION_L,
      SMS_STS_PRESENT_LOAD_H - SMS_STS_PRESENT_POSITION_L,
      SMS_STS_LOAD_DIRECTION_BIT_POS);
    // Convert load percentage to effort: (-100% to 100%) -> (-1.0 to 1.0)
    // Motor load is absolute - doesn't depend on max_effort limit
    double load_percentage = raw_load * LOAD_SCALE;  // 0.1 units per percent
    put_state(ST_EFFORT, i, load_percentage / 100.0);

    int raw_voltage = feedback[SMS_STS_PRESENT_VOLTAGE - SMS_STS_PRESENT_POSITION_L];
    put_state(ST_VOLTAGE, i, static_cast<double>(raw_voltage) * VOLTAGE_SCALE);

    int raw_temperature = feedback[SMS_STS_PRESENT_TEMPERATURE - SMS_STS_PRESENT_POSITION_L];
    put_state(ST_TEMPERATURE, i, static_cast<double>(raw_temperature));

    int raw_current = ServoUtils::readSignedWordFromBuffer(
      feedback,
      SMS_STS_PRESENT_CURRENT_L - SMS_STS_PRESENT_POSITION_L,
      SMS_STS_PRESENT_CURRENT_H - SMS_STS_PRESENT_POSITION_L,
      SMS_STS_DIRECTION_BIT_POS);
    put_state(ST_CURRENT, i, static_cast<double>(raw_current) * CURRENT_SCALE);

    int raw_is_moving = feedback[SMS_STS_MOVING - SMS_STS_PRESENT_POSITION_L];
    put_state(ST_IS_MOVING, i, (raw_is_moving > 0) ? 1.0 : 0.0);
  }

  return hardware_interface::return_type::OK;
}

/** @brief Send commands to motors based on operating mode */
hardware_interface::return_type FeetechHardwareInterface::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // Mock mode: skip hardware writes
  if (enable_mock_mode_) {
    // Handle broadcast emergency stop in mock mode
    if (emergency_stop_requested_ && !emergency_stop_active_) {
      emergency_stop_active_ = true;
      RCLCPP_WARN(logger_, "Emergency stop activated - ALL motors stopped, torque disabled (mock mode)");
    } else if (!emergency_stop_requested_ && emergency_stop_active_) {
      emergency_stop_active_ = false;
      RCLCPP_INFO(logger_, "Emergency stop released - torque re-enabled (mock mode)");
    }

    // Continuously clear all commands while emergency stop is active
    if (emergency_stop_active_) {
      for (size_t i = 0; i < joints_.size(); ++i) {
        put_cmd(CMD_VELOCITY, i, 0.0);
        put_cmd(CMD_POSITION, i, state_val(ST_POSITION, i));  // Hold current position
        put_cmd(CMD_EFFORT, i, 0.0);
        // The acceleration command is deliberately left alone: with velocity/position/effort cleared
        // it has no effect, and zeroing it would discard the MODE_SERVO DEFAULT_ACCELERATION.
      }
    }

    process_pending_one_key_calibration_mock();

    return hardware_interface::return_type::OK;
  }

  // Check for broadcast emergency stop (stops ALL motors)
  if (emergency_stop_requested_ && !emergency_stop_active_) {
    RCLCPP_WARN(logger_, "Emergency stop activated - stopping ALL motors and disabling torque");
    const bool any_sts = std::any_of(joints_.begin(), joints_.end(),
      [](const JointConfig & j) {return !j.is_hls;});
    if (any_sts) {
      if (auto r = check(servo_->WriteSpe(BROADCAST_ID, 0, SMS_STS_MAX_ACCELERATION), "broadcast stop"); r.has_value()) {
        RCLCPP_WARN(logger_, "Broadcast emergency stop: %s", r->c_str());
      }
    }
    // An HLS servo keeps its speed (register 46) and current/PWM output (44): clear them, so
    // it cannot resume when the torque comes back. Position goals are reset on release.
    for (size_t idx = 0; idx < joints_.size(); ++idx) {
      if (!joints_[idx].is_hls || joints_[idx].operating_mode == MODE_SERVO) continue;
      if (auto r = check(stop_motor(idx), "stop_motor"); r.has_value()) {
        RCLCPP_WARN(logger_, "Motor %d (joint '%s'): clear output during emergency stop: %s",
          joints_[idx].motor_id, joints_[idx].name.c_str(), r->c_str());
      }
    }

    for (size_t i = 0; i < joints_.size(); ++i) {
      if (auto r = check(servo_->EnableTorque(joints_[i].motor_id, 0), "EnableTorque"); r.has_value()) {
        RCLCPP_WARN(logger_, "Motor %d (joint '%s'): disable torque during emergency stop: %s",
          joints_[i].motor_id, joints_[i].name.c_str(), r->c_str());
      }
    }

    emergency_stop_active_ = true;
    return hardware_interface::return_type::OK;
  }

  if (!emergency_stop_requested_ && emergency_stop_active_) {
    RCLCPP_INFO(logger_, "Emergency stop released - re-enabling torque");

    // The servo still holds the goal from before the stop, and the arm can have moved since
    // (sag, or by hand). Set the goal to the present position first, so the torque does not pull
    // the arm toward the old goal.
    bool reenable_failed = false;
    for (size_t idx : servo_motor_indices_) {
      if (joints_[idx].readonly) continue;
      const int raw_present = position_command_to_raw(idx, state_val(ST_POSITION, idx));
      const int slow_speed = conversions::rad_s_to_raw_speed(0.5, joints_[idx].max_velocity_steps);
      const int acceleration = conversions::clamp_acceleration(cmd_val(CMD_ACCELERATION, idx));
      if (auto r = check_write(write_position(idx, raw_present, slow_speed, acceleration), idx, "hold position"); r.has_value()) {
        RCLCPP_ERROR(logger_, "Motor %d (joint '%s'): set the goal to the present position before the torque comes back: %s",
          joints_[idx].motor_id, joints_[idx].name.c_str(), r->c_str());
        reenable_failed = true;
      }
    }

    // Re-enable torque on commanded joints only; readonly joints keep torque disabled.
    if (reenable_failed) {
      RCLCPP_ERROR(logger_, "Could not hold the present position - remaining in emergency stop");
      return hardware_interface::return_type::OK;
    }
    for (size_t i = 0; i < joints_.size(); ++i) {
      if (joints_[i].readonly) continue;
      if (auto r = check_write(servo_->EnableTorque(joints_[i].motor_id, 1), i, "EnableTorque"); r.has_value()) {
        RCLCPP_ERROR(logger_, "Motor %d (joint '%s'): enable torque after emergency stop release: %s",
          joints_[i].motor_id, joints_[i].name.c_str(), r->c_str());
        reenable_failed = true;
      }
    }

    if (reenable_failed) {
      // Stay in e-stop rather than proceed with a mixed/unknown torque state.
      RCLCPP_ERROR(logger_, "Torque re-enable failed on at least one joint - remaining in emergency stop");
      return hardware_interface::return_type::OK;
    }

    emergency_stop_active_ = false;
    // Hold each joint at its present position until the controller's command is near it.
    estop_hold_.arm(joints_.size());
    RCLCPP_INFO(logger_, "Holding the present position until the controller command is within %.3f rad", kEstopHoldTolerance);
  }

  // Skip all commands if emergency stop is active
  if (emergency_stop_active_) {
    process_pending_one_key_calibration();
    return hardware_interface::return_type::OK;
  }

  process_pending_one_key_calibration();

  // ===== WRITE COMMANDS FOR SERVO MODE MOTORS =====
  if (!servo_motor_indices_.empty()) {
    if (use_sync_write_ && servo_motor_indices_.size() > 1) {
      // Pass 1: compute target positions, per-joint deltas, and max delta.
      // Delta = |target - current| in radians; used by proportional velocity scaling.
      double max_delta_rad = 0.0;
      for (size_t j = 0; j < servo_motor_indices_.size(); ++j) {
        size_t idx = servo_motor_indices_[j];
        double target_position = conversions::apply_limit(
          estop_hold_.position_command(idx, cmd_val(CMD_POSITION, idx), state_val(ST_POSITION, idx), kEstopHoldTolerance),
          joints_[idx].position_min, joints_[idx].position_max, joints_[idx].has_position_limits);
        servo_sync_positions_[j] = static_cast<std::int16_t>(position_command_to_raw(idx, target_position));
        servo_sync_deltas_[j] = std::abs(target_position - state_val(ST_POSITION, idx));
        max_delta_rad = std::max(max_delta_rad, servo_sync_deltas_[j]);
        servo_sync_accelerations_[j] = static_cast<u8>(conversions::clamp_acceleration(cmd_val(CMD_ACCELERATION, idx)));
      }

      // Pass 2: assign speed proportional to each joint's displacement so all joints
      // finish moving at the same time. The master joint (largest delta) gets
      // proportional_vel_max_; others are scaled down accordingly.
      // Below 0.01 rad max-delta (steady-state hold) or when disabled, use commanded speed.
      for (size_t j = 0; j < servo_motor_indices_.size(); ++j) {
        size_t idx = servo_motor_indices_[j];
        if (proportional_vel_max_ == 0 || max_delta_rad < proportional_vel_deadband_rad_ || max_delta_rad == 0.0) {
          // Proportional velocity disabled, below deadband, or all joints at target: use each joint's commanded max speed.
          double max_speed = std::max(0.0,
            conversions::apply_limit(cmd_val(CMD_VELOCITY, idx), 0.0, joints_[idx].velocity_max, joints_[idx].has_velocity_limits));
          servo_sync_speeds_[j] = static_cast<u16>(
            conversions::rad_s_to_raw_speed(max_speed, joints_[idx].max_velocity_steps));
        } else if (servo_sync_deltas_[j] == 0.0) {
          // This joint is already at its target: set speed to 0 (no move)
          servo_sync_speeds_[j] = 0;
        } else {
          // Proportional scaling, but respect per-joint velocity_max. scaled is in raw steps/s
          // (derived from proportional_vel_max_, itself raw); JointConfig::velocity_max is in rad/s - must
          // convert before comparing, a bare std::min() here compared raw steps/s against rad/s
          // directly, which for any realistic rad/s value picks that (tiny) number and treats it
          // as if it were already in raw steps/s. Confirmed live: this silently capped every
          // proportional-scaled move to single-digit raw speeds (~1-15 steps/s out of a ~3400
          // range) regardless of any declared velocity limit - the actual cause of proportional-
          // scaled trajectories crawling at a small fraction of their commanded speed.
          double velocity_max_raw = conversions::rad_s_to_raw_speed(joints_[idx].velocity_max, joints_[idx].max_velocity_steps);
          double scaled = (servo_sync_deltas_[j] / max_delta_rad) * proportional_vel_max_;
          double limited = std::min(scaled, velocity_max_raw);
          servo_sync_speeds_[j] = static_cast<u16>(std::clamp(static_cast<int>(std::round(limited)), 1, joints_[idx].max_velocity_steps));
        }
      }

      split_sts_ids_.clear();
      split_sts_values_.clear();
      split_sts_speeds_.clear();
      split_sts_accelerations_.clear();
      for (size_t j = 0; j < servo_motor_indices_.size(); ++j) {
        const size_t idx = servo_motor_indices_[j];
        if (joints_[idx].is_hls) {
          queue_hls_goal(idx, servo_sync_accelerations_[j], servo_sync_positions_[j],
            hls::speed_limit_units(servo_sync_speeds_[j], joints_[idx].max_velocity_steps));
          continue;
        }
        split_sts_ids_.push_back(servo_sync_ids_[j]);
        split_sts_values_.push_back(servo_sync_positions_[j]);
        split_sts_speeds_.push_back(servo_sync_speeds_[j]);
        split_sts_accelerations_.push_back(servo_sync_accelerations_[j]);
      }
      if (!split_sts_ids_.empty()) {
        servo_->SyncWritePosEx(
          split_sts_ids_.data(), split_sts_ids_.size(),
          split_sts_values_.data(), split_sts_speeds_.data(), split_sts_accelerations_.data());
      }
      send_hls_goals();

    } else {
      // Individual writes for single servo motor or when SyncWrite disabled
      for (size_t idx : servo_motor_indices_) {
        double target_position = conversions::apply_limit(
          estop_hold_.position_command(idx, cmd_val(CMD_POSITION, idx), state_val(ST_POSITION, idx), kEstopHoldTolerance),
          joints_[idx].position_min, joints_[idx].position_max, joints_[idx].has_position_limits);
        double max_speed = conversions::apply_limit(cmd_val(CMD_VELOCITY, idx), 0.0, joints_[idx].velocity_max, joints_[idx].has_velocity_limits);

        int raw_position = position_command_to_raw(idx, target_position);
        // rad_s_to_raw_speed: unsigned magnitude conversion for position mode — no sign inversion.
        // velocity command == 0.0 (not declared / not written) → raw 0 = STS protocol max speed.
        int raw_max_speed = conversions::rad_s_to_raw_speed(
          std::max(0.0, max_speed), joints_[idx].max_velocity_steps);
        int acceleration = conversions::clamp_acceleration(cmd_val(CMD_ACCELERATION, idx));

        if (auto r = check_write(write_position(idx, raw_position, raw_max_speed, acceleration), idx, "position"); r.has_value()) {
          return hardware_interface::return_type::ERROR;
        }
      }
    }
  }

  // ===== WRITE COMMANDS FOR VELOCITY MODE MOTORS =====
  if (!velocity_motor_indices_.empty()) {
    if (use_sync_write_ && velocity_motor_indices_.size() > 1) {
      // Pass 1: compute clamped target velocities, per-wheel deltas, and the maximum delta.
      // Delta = |target - current| in rad/s, matching exactly what the servo will ramp through.
      // ACC units: 1 ACC unit = 100 steps/s². Ramp time T = delta_steps / (ACC * 100).
      // Since steps/s = rad/s * (4096 / 2π), the rad/s ratio equals the steps/s ratio, so
      // proportional scaling in rad/s is equivalent to scaling in steps/s.
      double max_delta_rad_s = 0.0;
      for (size_t j = 0; j < velocity_motor_indices_.size(); ++j) {
        size_t idx = velocity_motor_indices_[j];
        double target_velocity = conversions::apply_limit(cmd_val(CMD_VELOCITY, idx), -joints_[idx].velocity_max, joints_[idx].velocity_max, joints_[idx].has_velocity_limits);
        velocity_sync_velocities_[j] = conversions::rad_s_to_raw_velocity(target_velocity, joints_[idx].max_velocity_steps);
        velocity_sync_deltas_[j] = std::abs(target_velocity - state_val(ST_VELOCITY, idx));
        max_delta_rad_s = std::max(max_delta_rad_s, velocity_sync_deltas_[j]);
      }

      // Pass 2: assign ACC for each wheel.
      // Priority:
      //   proportional_acc_max != 0 → proportional scaling wins; controller-set ACC is ignored.
      //     Below the deadband (steady-state cruise), ACC=0 lets the hardware follow naturally.
      //   proportional_acc_max == 0 → use per-joint acceleration command set by the controller
      //     (or ACC=0 if the acceleration command interface is not declared / not written).
      for (size_t j = 0; j < velocity_motor_indices_.size(); ++j) {
        size_t idx = velocity_motor_indices_[j];
        if (proportional_acc_max_ == 0 || max_delta_rad_s == 0.0) {
          // Proportional ACC disabled or all wheels at target: pass through controller-commanded ACC per joint.
          velocity_sync_accelerations_[j] = static_cast<u8>(
            conversions::clamp_acceleration(cmd_val(CMD_ACCELERATION, idx)));
        } else if (max_delta_rad_s < proportional_acc_deadband_rad_s_) {
          // Steady-state cruise: send ACC=0 so hardware follows naturally.
          velocity_sync_accelerations_[j] = 0;
        } else if (velocity_sync_deltas_[j] == 0.0) {
          // This wheel is already at its target: set ACC to 0
          velocity_sync_accelerations_[j] = 0;
        } else {
          int acc = static_cast<int>(std::round((velocity_sync_deltas_[j] / max_delta_rad_s) * proportional_acc_max_));
          velocity_sync_accelerations_[j] = static_cast<u8>(std::clamp(acc, 1, SMS_STS_MAX_ACCELERATION));
        }
      }

      split_sts_ids_.clear();
      split_sts_values_.clear();
      split_sts_accelerations_.clear();
      for (size_t j = 0; j < velocity_motor_indices_.size(); ++j) {
        const size_t idx = velocity_motor_indices_[j];
        if (joints_[idx].is_hls) {
          queue_hls_goal(idx, velocity_sync_accelerations_[j], 0,
            hls::velocity_units(velocity_sync_velocities_[j]));
          continue;
        }
        split_sts_ids_.push_back(velocity_sync_ids_[j]);
        split_sts_values_.push_back(velocity_sync_velocities_[j]);
        split_sts_accelerations_.push_back(velocity_sync_accelerations_[j]);
      }
      if (!split_sts_ids_.empty()) {
        servo_->SyncWriteSpe(
          split_sts_ids_.data(), split_sts_ids_.size(),
          split_sts_values_.data(), split_sts_accelerations_.data());
      }
      send_hls_goals();

    } else {
      // Individual writes for single velocity motor or when SyncWrite disabled
      for (size_t idx : velocity_motor_indices_) {
        double target_velocity = conversions::apply_limit(cmd_val(CMD_VELOCITY, idx), -joints_[idx].velocity_max, joints_[idx].velocity_max, joints_[idx].has_velocity_limits);
        int raw_velocity = conversions::rad_s_to_raw_velocity(target_velocity, joints_[idx].max_velocity_steps);
        int acceleration = conversions::clamp_acceleration(cmd_val(CMD_ACCELERATION, idx));

        if (auto r = check_write(write_velocity(idx, raw_velocity, acceleration), idx, "velocity"); r.has_value()) {
          return hardware_interface::return_type::ERROR;
        }
      }
    }
  }

  // ===== WRITE COMMANDS FOR PWM MODE MOTORS =====
  if (!pwm_motor_indices_.empty()) {
    if (use_sync_write_ && pwm_motor_indices_.size() > 1) {
      // Update pre-allocated SyncWrite buffers
      for (size_t j = 0; j < pwm_motor_indices_.size(); ++j) {
        size_t idx = pwm_motor_indices_[j];
        pwm_sync_pwm_values_[j] = conversions::effort_to_raw_pwm(
          conversions::normalize_effort(cmd_val(CMD_EFFORT, idx), joints_[idx].effort_max, joints_[idx].has_effort_limits));
      }

      servo_->SyncWritePwm(pwm_sync_ids_.data(), pwm_sync_ids_.size(), pwm_sync_pwm_values_.data());

    } else {
      // Individual writes for single PWM motor or when SyncWrite disabled
      for (size_t idx : pwm_motor_indices_) {
        int raw_pwm = conversions::effort_to_raw_pwm(
          conversions::normalize_effort(cmd_val(CMD_EFFORT, idx), joints_[idx].effort_max, joints_[idx].has_effort_limits));
        if (auto r = check_write(servo_->WritePwm(joints_[idx].motor_id, raw_pwm), idx, "PWM"); r.has_value()) {
          return hardware_interface::return_type::ERROR;
        }
      }
    }
  }

  // ===== HLS CONSTANT CURRENT (mode 2) AND PWM (mode 3): both drive register 44 =====
  for (size_t idx : hls_effort_indices_) {
    const auto & joint = joints_[idx];
    double effort = conversions::normalize_effort(
      cmd_val(CMD_EFFORT, idx), joint.effort_max, joint.has_effort_limits);
    if (joint.operating_mode == hls::MODE_CURRENT) {
      // A free shaft under constant current accelerates to full speed: stop driving it faster.
      const double velocity = state_val(ST_VELOCITY, idx);
      if (joint.has_velocity_limits && std::abs(velocity) > joint.velocity_max && effort * velocity > 0.0) {
        effort = 0.0;
      }
      // 0 in register 44 leaves the drive on and a free shaft keeps turning, so switch the torque
      // off instead. The next non-zero write switches it on again.
      if (hls::effort_to_raw(effort, joint.current_limit_units) == 0) {
        if (auto r = check_write(servo_->EnableTorque(joint.motor_id, 0), idx, "effort"); r.has_value()) {
          return hardware_interface::return_type::ERROR;
        }
        continue;
      }
    }
    const std::uint16_t word = joint.operating_mode == hls::MODE_PWM ?
      hls::encode_signed(hls::effort_to_raw(effort, hls::PWM_MAX), hls::PWM_DIRECTION_BIT) :
      hls::encode_signed(hls::effort_to_raw(effort, joint.current_limit_units));
    if (use_sync_write_ && hls_effort_indices_.size() > 1) {
      hls_sync_ids_.push_back(static_cast<u8>(joint.motor_id));
      hls_sync_data_.push_back(static_cast<std::uint8_t>(word & 0xFF));
      hls_sync_data_.push_back(static_cast<std::uint8_t>(word >> 8));
    } else if (auto r = check_write(servo_->writeWord(joint.motor_id, hls::REG_GOAL_CURRENT, word), idx, "effort"); r.has_value()) {
      return hardware_interface::return_type::ERROR;
    }
  }
  if (!hls_sync_ids_.empty()) {
    servo_->syncWrite(hls_sync_ids_.data(), static_cast<u8>(hls_sync_ids_.size()),
      hls::REG_GOAL_CURRENT, hls_sync_data_.data(), 2);
    hls_sync_ids_.clear();
    hls_sync_data_.clear();
  }

  consecutive_write_errors_ = 0;

  return hardware_interface::return_type::OK;
}

/** @brief Stop motors and disable torque */
hardware_interface::CallbackReturn FeetechHardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(
    logger_,
    "Deactivating Feetech hardware interface...");

  // Skip hardware deactivation in mock mode
  if (enable_mock_mode_) {
    for (size_t i = 0; i < joints_.size(); ++i) {
      put_state(ST_VELOCITY, i, 0.0);
      put_state(ST_EFFORT, i, 0.0);
    }
    RCLCPP_INFO(
      logger_,
      "Mock mode: All motors stopped and torque disabled (simulated)");
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  // Stop all motors based on current operating mode
  for (size_t i = 0; i < joints_.size(); ++i) {
    if (auto r = check(stop_motor(i, 0), "stop_motor"); r.has_value()) {
      RCLCPP_WARN(logger_, "Motor %d (joint '%s'): stop during deactivation: %s",
        joints_[i].motor_id, joints_[i].name.c_str(), r->c_str());
    }

    // Disable torque
    if (auto r = check(servo_->EnableTorque(joints_[i].motor_id, 0), "EnableTorque"); r.has_value()) {
      RCLCPP_WARN(logger_, "Motor %d (joint '%s'): disable torque during deactivation: %s",
        joints_[i].motor_id, joints_[i].name.c_str(), r->c_str());
    }

    RCLCPP_INFO(logger_, "Motor %d (joint '%s') stopped and torque disabled",
      joints_[i].motor_id, joints_[i].name.c_str());
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

/** @brief Close serial connection and release resources */
hardware_interface::CallbackReturn FeetechHardwareInterface::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(logger_, "Cleaning up Feetech hardware interface...");

  // Disable torque on all motors before closing connection (skip in mock mode)
  if (servo_ && !enable_mock_mode_) {
    for (size_t i = 0; i < joints_.size(); ++i) {
      if (auto r = check(servo_->EnableTorque(joints_[i].motor_id, 0), "EnableTorque"); r.has_value()) {
        RCLCPP_WARN(logger_, "Motor %d (joint '%s'): disable torque during cleanup: %s",
          joints_[i].motor_id, joints_[i].name.c_str(), r->c_str());
      }
    }
    RCLCPP_INFO(logger_, "All motor torques disabled");
  }

  // Close serial connection
  if (servo_) {
    servo_->syncReadEnd();
    crash_torque_off_.disarm();
    servo_->end();
    RCLCPP_INFO(logger_, "Closed serial connection to %s", serial_port_.c_str());
    port_lock_.release();
  }

  servo_.reset();

  // Cleanup ROS 2 node and service
  emergency_stop_service_.reset();
  one_key_calibration_service_.reset();
  node_.reset();
  RCLCPP_INFO(logger_, "Released ROS 2 node and service resources");

  return hardware_interface::CallbackReturn::SUCCESS;
}

/** @brief Emergency shutdown - stop all motors and close connection */
hardware_interface::CallbackReturn FeetechHardwareInterface::on_shutdown(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(logger_, "Shutting down Feetech hardware interface...");

  // Skip hardware shutdown in mock mode
  if (enable_mock_mode_) {
    RCLCPP_INFO(logger_, "Mock mode: Shutdown complete (simulated)");
  } else if (servo_) {
    // Real hardware: stop all motors and disable torque
    for (size_t i = 0; i < joints_.size(); ++i) {
      if (auto r = check(stop_motor(i, 0), "stop_motor"); r.has_value()) {
        RCLCPP_WARN(logger_, "Motor %d (joint '%s'): stop during shutdown: %s",
          joints_[i].motor_id, joints_[i].name.c_str(), r->c_str());
      }
      if (auto r = check(servo_->EnableTorque(joints_[i].motor_id, 0), "EnableTorque"); r.has_value()) {
        RCLCPP_WARN(logger_, "Motor %d (joint '%s'): disable torque during shutdown: %s",
          joints_[i].motor_id, joints_[i].name.c_str(), r->c_str());
      }
      RCLCPP_INFO(logger_, "Motor %d (joint '%s') shutdown complete - torque disabled",
        joints_[i].motor_id, joints_[i].name.c_str());
    }

    // Close serial connection
    servo_->syncReadEnd();
    crash_torque_off_.disarm();
    servo_->end();
    RCLCPP_INFO(logger_, "Closed serial connection to %s during shutdown", serial_port_.c_str());
    port_lock_.release();

    servo_.reset();
  }

  // Cleanup ROS 2 node and service
  emergency_stop_service_.reset();
  one_key_calibration_service_.reset();
  node_.reset();
  RCLCPP_INFO(logger_, "Released ROS 2 node and service resources");

  return hardware_interface::CallbackReturn::SUCCESS;
}

/** @brief Handle error state - emergency stop all motors */
hardware_interface::CallbackReturn FeetechHardwareInterface::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_ERROR(logger_, "Error state detected, attempting emergency stop...");

  // Skip hardware error handling in mock mode
  if (enable_mock_mode_) {
    RCLCPP_ERROR(logger_, "Mock mode: Emergency stop activated (simulated)");
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  if (!servo_) {
    RCLCPP_ERROR(logger_, "Servo interface not available for emergency stop");
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Emergency stop: set all motors to safe state and disable torque
  for (size_t i = 0; i < joints_.size(); ++i) {
    if (auto r = check(stop_motor(i, 254), "stop_motor"); r.has_value()) {
      RCLCPP_ERROR(logger_, "Motor %d (joint '%s'): emergency stop command: %s",
        joints_[i].motor_id, joints_[i].name.c_str(), r->c_str());
    }

    // Disable torque for safety
    if (auto r = check(servo_->EnableTorque(joints_[i].motor_id, 0), "EnableTorque"); r.has_value()) {
      RCLCPP_ERROR(logger_, "Motor %d (joint '%s'): disable torque during error: %s",
        joints_[i].motor_id, joints_[i].name.c_str(), r->c_str());
    } else {
      RCLCPP_INFO(logger_, "Motor %d (joint '%s') emergency stopped and torque disabled",
        joints_[i].motor_id, joints_[i].name.c_str());
    }
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

/** @brief Execute a queued one-key calibration request inside write() */
void FeetechHardwareInterface::process_pending_one_key_calibration()
{
  if (!calibration_queued_.load(std::memory_order_acquire)) {
    return;  // Nothing queued: skip the mutex (write() runs this every control cycle)
  }
  PendingCalibrationRequest request;
  {
    std::lock_guard<std::mutex> lock(calibration_mutex_);
    if (!pending_calibration_request_.has_value() || calibration_in_progress_) {
      return;
    }
    request = *pending_calibration_request_;
    pending_calibration_request_.reset();
    calibration_queued_.store(false, std::memory_order_release);
    calibration_in_progress_ = true;
  }

  bool all_ok = true;
  constexpr int verify_tolerance_steps = 25;

  for (size_t i = 0; i < request.motor_indices.size(); ++i) {
    const size_t idx = request.motor_indices[i];
    const int motor_id = joints_[idx].motor_id;
    const bool was_torque_enabled = request.was_torque_enabled[i];

    if (was_torque_enabled) {
      if (auto r = check(servo_->EnableTorque(motor_id, 0), "EnableTorque"); r.has_value()) {
        RCLCPP_ERROR(logger_, "One-key calibration: failed to disable torque on motor %d (%s)",
          motor_id, r->c_str());
        all_ok = false;
        continue;
      }
    }

    const int calibrated = joints_[idx].is_hls ?
      static_cast<SdkPort *>(servo_.get())->hls_calibrate(motor_id) :
      servo_->CalibrationOfs(motor_id);
    if (auto r = check(calibrated, "CalibrationOfs"); r.has_value()) {
      RCLCPP_ERROR(logger_, "One-key calibration: failed on motor %d (%s)", motor_id, r->c_str());
      all_ok = false;
      continue;
    }

    if (auto r = check(servo_->FeedBack(motor_id), "FeedBack"); r.has_value()) {
      RCLCPP_ERROR(logger_, "One-key calibration: feedback verify failed on motor %d (%s)",
        motor_id, r->c_str());
      all_ok = false;
    } else {
      const int raw_position = servo_->ReadPos(-1);
      // The controller may still command the old value, which now means another angle: take over
      // the new position and hold it, as after an emergency stop.
      if (joints_[idx].operating_mode == MODE_SERVO && raw_position >= 0) {
        put_state(ST_POSITION, idx, conversions::raw_position_to_radians(raw_position, joints_[idx].position_center));
        estop_hold_.arm_joint(idx, joints_.size());
      }
      // CalibrationOfs always recenters to raw step 2048 (the encoder midpoint) —
      // this is a fixed firmware behavior, independent of the joint's configured
      // JointConfig::position_center (which is a separate, user-defined "0 rad" reference).
      const int expected_center = conversions::STS_MIDPOINT_RAW_POSITION;
      if (raw_position < 0 || std::abs(raw_position - expected_center) > verify_tolerance_steps) {
        RCLCPP_WARN(logger_,
          "One-key calibration verify: motor %d now at %d, expected near center %d (+/-%d)",
          motor_id, raw_position, expected_center, verify_tolerance_steps);
      } else {
        RCLCPP_INFO(logger_,
          "One-key calibration verify: motor %d at %d near center %d",
          motor_id, raw_position, expected_center);
      }
    }

    if (was_torque_enabled && !joints_[idx].readonly && !emergency_stop_active_) {
      if (auto r = check(servo_->EnableTorque(motor_id, 1), "EnableTorque"); r.has_value()) {
        RCLCPP_ERROR(logger_, "One-key calibration: failed to re-enable torque on motor %d (%s)",
          motor_id, r->c_str());
        all_ok = false;
      }
    }
  }

  if (all_ok) {
    RCLCPP_INFO(logger_, "One-key calibration request completed successfully.");
  } else {
    RCLCPP_WARN(logger_, "One-key calibration request completed with errors. Check logs above.");
  }

  {
    std::lock_guard<std::mutex> lock(calibration_mutex_);
    calibration_in_progress_ = false;
  }
}

/** @brief Mock-mode calibration: set simulated position to the encoder midpoint */
void FeetechHardwareInterface::process_pending_one_key_calibration_mock()
{
  if (!calibration_queued_.load(std::memory_order_acquire)) {
    return;  // Nothing queued: skip the mutex (write() runs this every control cycle)
  }
  PendingCalibrationRequest request;
  {
    std::lock_guard<std::mutex> lock(calibration_mutex_);
    if (!pending_calibration_request_.has_value() || calibration_in_progress_) {
      return;
    }
    request = *pending_calibration_request_;
    pending_calibration_request_.reset();
    calibration_queued_.store(false, std::memory_order_release);
    calibration_in_progress_ = true;
  }

  for (size_t idx : request.motor_indices) {
    // Simulate CalibrationOfs: the motor's current physical position becomes
    // raw step 2048 (the Feetech STS encoder midpoint) without actually moving.
    put_state(ST_POSITION, idx, conversions::raw_position_to_radians(
        conversions::STS_MIDPOINT_RAW_POSITION, joints_[idx].position_center));
    put_cmd(CMD_POSITION, idx, state_val(ST_POSITION, idx));  // Hold at the new calibrated position

    RCLCPP_INFO(logger_, "One-key calibration (mock): motor %d (joint '%s') position set to raw step %d",
      joints_[idx].motor_id, joints_[idx].name.c_str(), conversions::STS_MIDPOINT_RAW_POSITION);
  }

  RCLCPP_INFO(logger_, "One-key calibration request completed successfully (mock mode).");

  {
    std::lock_guard<std::mutex> lock(calibration_mutex_);
    calibration_in_progress_ = false;
  }
}

/** @brief Parse a boolean hardware parameter with default value */
bool FeetechHardwareInterface::parse_bool_param(const std::string& key, bool default_value) const
{
  auto it = info_.hardware_parameters.find(key);
  if (it == info_.hardware_parameters.end()) return default_value;
  return it->second == "true";
}

/** @brief Check a write SDK return code; logs, tracks recovery, returns error on failure */
Result FeetechHardwareInterface::check_write(int result, size_t idx, const char* operation)
{
  if (result != 1) {
    consecutive_write_errors_++;
    int servo_error = servo_->getErr();
    RCLCPP_WARN_THROTTLE(
      logger_,
      throttle_clock_, 1000,
      "Failed to write %s to motor %d (joint '%s') - error count: %d/%d, servo error: %s",
      operation, joints_[idx].motor_id, joints_[idx].name.c_str(),
      consecutive_write_errors_, MAX_CONSECUTIVE_ERRORS,
      fault_text(idx, servo_error).c_str());

    if (consecutive_write_errors_ >= MAX_CONSECUTIVE_ERRORS) {
      RCLCPP_ERROR(logger_,
        "Too many consecutive write errors (%d) - last failure on motor %d (joint '%s'), attempting recovery...",
        consecutive_write_errors_, joints_[idx].motor_id, joints_[idx].name.c_str());
      if (attempt_error_recovery()) {
        consecutive_write_errors_ = 0;
      } else {
        return std::string(operation) + " failed on motor " + std::to_string(joints_[idx].motor_id);
      }
    }
    // Below threshold (or recovery succeeded): tolerate the glitch, caller continues instead
    // of failing the whole write cycle over one transient error.
    return std::nullopt;
  }
  return std::nullopt;
}

/** @brief Stop a motor based on its operating mode */
int FeetechHardwareInterface::stop_motor(size_t idx, int acceleration)
{
  const int id = joints_[idx].motor_id;
  // Never command a read-only HLS joint: a goal write turns its torque on.
  if (joints_[idx].is_hls && joints_[idx].readonly) {
    return 1;
  }
  switch (joints_[idx].operating_mode) {
    case MODE_SERVO: {
      int current_pos = servo_->ReadPos(id);
      if (current_pos != -1) {
        return write_position(idx, current_pos, 0, acceleration);
      }
      return -1;
    }
    case MODE_VELOCITY:
      return write_velocity(idx, 0, acceleration);
    case MODE_PWM:       // HLS: constant current
    case hls::MODE_PWM:
      return joints_[idx].is_hls ?
             servo_->writeWord(id, hls::REG_GOAL_CURRENT, 0) : servo_->WritePwm(id, 0);
    default:
      return -1;
  }
}

int FeetechHardwareInterface::hls_current_units(size_t idx) const
{
  const double limit = cmd_val(CMD_CURRENT_LIMIT, idx);
  if (std::isnan(limit)) {
    return joints_[idx].current_limit_units;
  }
  return std::min(hls::amps_to_units(limit), joints_[idx].current_limit_units);
}

int FeetechHardwareInterface::position_command_to_raw(size_t idx, double position_rad) const
{
  const auto & joint = joints_[idx];
  if (!joint.multi_turn) {
    return conversions::radians_to_raw_position(position_rad, joint.position_center);
  }
  const double steps = std::round(joint.position_center - position_rad * conversions::RAD_TO_STEPS);
  return static_cast<int>(std::clamp(steps,
    -static_cast<double>(hls::MAX_MULTI_TURN_STEPS), static_cast<double>(hls::MAX_MULTI_TURN_STEPS)));
}

int FeetechHardwareInterface::write_position(size_t idx, int raw_position, int speed_steps, int acceleration)
{
  const auto & joint = joints_[idx];
  if (!joint.is_hls) {
    return servo_->WritePosEx(joint.motor_id, raw_position, speed_steps, acceleration);
  }
  std::uint8_t block[hls::GOAL_BLOCK_LEN];
  hls::pack_goal(block, acceleration, raw_position, hls_current_units(idx),
    hls::speed_limit_units(speed_steps, joint.max_velocity_steps));
  return servo_->genWrite(joint.motor_id, hls::REG_ACC, block, sizeof(block));
}

int FeetechHardwareInterface::write_velocity(size_t idx, int velocity_steps, int acceleration)
{
  const auto & joint = joints_[idx];
  if (!joint.is_hls) {
    return servo_->WriteSpe(joint.motor_id, velocity_steps, acceleration);
  }
  std::uint8_t block[hls::GOAL_BLOCK_LEN];
  hls::pack_goal(block, acceleration, 0, hls_current_units(idx), hls::velocity_units(velocity_steps));
  return servo_->genWrite(joint.motor_id, hls::REG_ACC, block, sizeof(block));
}

void FeetechHardwareInterface::queue_hls_goal(size_t idx, int acceleration, int position, int speed_units)
{
  hls_sync_ids_.push_back(static_cast<u8>(joints_[idx].motor_id));
  hls_sync_data_.resize(hls_sync_data_.size() + hls::GOAL_BLOCK_LEN);
  hls::pack_goal(hls_sync_data_.data() + hls_sync_data_.size() - hls::GOAL_BLOCK_LEN,
    acceleration, position, hls_current_units(idx), speed_units);
}

void FeetechHardwareInterface::send_hls_goals()
{
  if (hls_sync_ids_.empty()) return;
  servo_->syncWrite(hls_sync_ids_.data(), static_cast<u8>(hls_sync_ids_.size()),
    hls::REG_ACC, hls_sync_data_.data(), hls::GOAL_BLOCK_LEN);
  hls_sync_ids_.clear();
  hls_sync_data_.clear();
}

std::optional<std::string> FeetechHardwareInterface::init_hls_motor(size_t idx)
{
  const auto & joint = joints_[idx];
  const int id = joint.motor_id;
  const int mode = joint.operating_mode;

  // Torque off first: the registers below then cannot move the shaft.
  if (auto r = check(servo_->EnableTorque(id, 0), "EnableTorque"); r.has_value()) return r;
  if (joint.readonly) return std::nullopt;

  if (servo_->readByte(id, hls::REG_MODE) != mode) {  // spare the EEPROM
    if (auto r = check(servo_->unLockEeprom(id), "unLockEeprom"); r.has_value()) return r;
    if (auto r = check(servo_->writeByte(id, hls::REG_MODE, mode), "Mode"); r.has_value()) return r;
    if (auto r = check(servo_->LockEeprom(id), "LockEeprom"); r.has_value()) return r;
  }
  if (joint.torque_limit > 0.0) {
    const auto units = static_cast<u16>(std::lround(joint.torque_limit * 1000));
    if (auto r = check(servo_->writeWord(id, hls::REG_TORQUE_LIMIT, units), "torque limit"); r.has_value()) return r;
  }

  if (mode == MODE_PWM || mode == hls::MODE_PWM) {
    // Register 44 is the output here and keeps its old value: zero it before torque on.
    // WARNING: in modes 2 and 3 any write to register 44 turns the torque on, even right after
    // a torque-off. So nothing restores the current limit on shutdown; it stays 0 until the
    // next goal write or power cycle.
    if (auto r = check(servo_->writeWord(id, hls::REG_GOAL_CURRENT, 0), "clear output"); r.has_value()) return r;
  } else if (mode == MODE_VELOCITY) {
    if (auto r = check(write_velocity(idx, 0, 0), "velocity"); r.has_value()) return r;
  } else {
    // Position mode: writing a goal turns the torque on, so make the goal the present position.
    const int present = servo_->ReadPos(id);
    if (present == -1) return std::string("ReadPos failed");
    const int acceleration = static_cast<int>(DEFAULT_ACCELERATION);
    if (auto r = check(write_position(idx, present, 0, acceleration), "position"); r.has_value()) return r;
  }
  return check(servo_->EnableTorque(id, 1), "EnableTorque");
}

std::string FeetechHardwareInterface::fault_text(size_t idx, int error_byte) const
{
  const auto byte = static_cast<uint8_t>(error_byte);
  return joints_[idx].is_hls ? hls::decode_servo_error(byte) : conversions::decode_servo_error(byte);
}

/** @brief Seed servo position commands from the motors' real positions (hold on activate) */
bool FeetechHardwareInterface::seed_servo_commands_from_feedback()
{
  for (size_t idx : servo_motor_indices_) {
    if (joints_[idx].readonly) {
      continue;  // never commanded
    }

    int raw_position = -1;
    for (int attempt = 1; attempt <= configure_ping_retry_attempts_; ++attempt) {
      raw_position = servo_->ReadPos(joints_[idx].motor_id);
      if (raw_position != -1) {
        break;
      }
      if (attempt < configure_ping_retry_attempts_) {
        RCLCPP_WARN(logger_, "Motor %d (joint '%s') position read %d/%d failed, retrying...",
          joints_[idx].motor_id, joints_[idx].name.c_str(), attempt, configure_ping_retry_attempts_);
        std::this_thread::sleep_for(std::chrono::milliseconds(configure_ping_retry_delay_ms_));
      }
    }
    if (raw_position == -1) {
      RCLCPP_ERROR(logger_,
        "hold_position_on_activate: could not read position of motor %d (joint '%s') after %d "
        "attempts - refusing to activate with an unknown command",
        joints_[idx].motor_id, joints_[idx].name.c_str(), configure_ping_retry_attempts_);
      return false;
    }

    double position = conversions::raw_position_to_radians(raw_position, joints_[idx].position_center);
    if (joints_[idx].has_position_limits) {
      position = std::clamp(position, joints_[idx].position_min, joints_[idx].position_max);
    }
    put_cmd(CMD_POSITION, idx, position);
  }
  return true;
}

/** @brief Attempt to recover from communication errors by pinging motors */
bool FeetechHardwareInterface::attempt_error_recovery()
{
  RCLCPP_WARN(logger_, "Attempting error recovery - reinitializing serial connection to %s", serial_port_.c_str());

  if (!servo_) {
    RCLCPP_ERROR(logger_, "Servo interface not available for recovery");
    return false;
  }

  // Close and reopen serial port
  crash_torque_off_.disarm();
  servo_->end();
  if (!servo_->begin(baud_rate_, serial_port_.c_str())) {
    RCLCPP_ERROR(logger_, "Failed to reopen serial port %s during recovery", serial_port_.c_str());
    return false;
  }

  // Restore communication timeout
  servo_->IOTimeOut = communication_timeout_ms_;
  arm_crash_torque_off();

  // Verify and reinitialize all motors, retrying each ping before giving up on it.
  for (size_t i = 0; i < joints_.size(); ++i) {
    bool responded = false;
    for (int attempt = 1; attempt <= recovery_ping_retry_attempts_; ++attempt) {
      if (servo_->Ping(joints_[i].motor_id) != -1) {
        responded = true;
        break;
      }
      if (attempt < recovery_ping_retry_attempts_) {
        RCLCPP_WARN(logger_, "Motor %d (joint '%s') ping %d/%d failed during recovery, retrying...",
          joints_[i].motor_id, joints_[i].name.c_str(), attempt, recovery_ping_retry_attempts_);
        std::this_thread::sleep_for(std::chrono::milliseconds(recovery_ping_retry_delay_ms_));
      }
    }
    if (!responded) {
      RCLCPP_ERROR(logger_, "Motor %d (joint '%s') not responding after serial reinit (%d attempts)",
        joints_[i].motor_id, joints_[i].name.c_str(), recovery_ping_retry_attempts_);
      return false;
    }

    u8 enable_torque = joints_[i].readonly ? 0 : 1;
    if (joints_[i].is_hls) {
      if (auto r = init_hls_motor(i); r.has_value()) {
        RCLCPP_ERROR(logger_, "Failed to reinitialize motor %d (joint '%s') after recovery: %s",
          joints_[i].motor_id, joints_[i].name.c_str(), r->c_str());
        return false;
      }
    } else if (auto r = check(servo_->InitMotor(joints_[i].motor_id, joints_[i].operating_mode, enable_torque), "InitMotor"); r.has_value()) {
      RCLCPP_ERROR(logger_, "Failed to reinitialize motor %d (joint '%s') after recovery: %s",
        joints_[i].motor_id, joints_[i].name.c_str(), r->c_str());
      return false;
    }
  }

  RCLCPP_INFO(logger_, "Successfully recovered communication with all motors");
  return true;
}

/** @brief Emergency stop service callback */
void FeetechHardwareInterface::emergency_stop_callback(
  const std_srvs::srv::SetBool::Request::SharedPtr req,
  std_srvs::srv::SetBool::Response::SharedPtr res)
{
  emergency_stop_requested_ = req->data;

  if (req->data) {
    RCLCPP_WARN(logger_, "Emergency stop ACTIVATE received via /emergency_stop service");
    res->message = "Emergency stop activated";
  } else {
    RCLCPP_INFO(logger_, "Emergency stop RELEASE received via /emergency_stop service");
    res->message = "Emergency stop released";
  }
  res->success = true;
}

/** @brief Queue one-key calibration requests for safe execution in write() */
void FeetechHardwareInterface::one_key_calibration_callback(
  const feetech_hardware_interface::srv::OneKeyCalibration::Request::SharedPtr req,
  feetech_hardware_interface::srv::OneKeyCalibration::Response::SharedPtr res)
{
  PendingCalibrationRequest pending;

  if (req->motor_ids.empty()) {
    // Calibration is a hardware-maintenance utility, independent of operating_mode:
    // CalibrationOfs recenters any STS servo's raw encoder regardless of how
    // feetech_hardware_interface is using it. Empty motor_ids means "all joints".
    for (size_t idx = 0; idx < joints_.size(); ++idx) {
      pending.motor_indices.push_back(idx);
    }
  } else {
    for (uint16_t requested_id : req->motor_ids) {
      auto it = std::find_if(joints_.begin(), joints_.end(),
        [requested_id](const JointConfig & j) { return j.motor_id == static_cast<int>(requested_id); });
      if (it == joints_.end()) {
        res->accepted = false;
        res->message = "Unknown motor_id in request: " + std::to_string(requested_id);
        return;
      }
      const size_t idx = static_cast<size_t>(std::distance(joints_.begin(), it));
      if (std::find(pending.motor_indices.begin(), pending.motor_indices.end(), idx) == pending.motor_indices.end()) {
        pending.motor_indices.push_back(idx);
      }
    }
  }

  if (enable_mock_mode_) {
    // No real servo to query torque state from; mock calibration only simulates
    // the raw-position reset, so torque preservation doesn't apply.
    pending.was_torque_enabled.assign(pending.motor_indices.size(), false);
  } else {
    pending.was_torque_enabled.reserve(pending.motor_indices.size());
    for (size_t idx : pending.motor_indices) {
      const int torque_enable = servo_->readByte(static_cast<u8>(joints_[idx].motor_id), SMS_STS_TORQUE_ENABLE);
      if (torque_enable < 0) {
        res->accepted = false;
        res->message = "Failed to read torque state before calibration for motor_id " + std::to_string(joints_[idx].motor_id);
        return;
      }
      pending.was_torque_enabled.push_back(torque_enable != 0);
    }
  }

  {
    std::lock_guard<std::mutex> lock(calibration_mutex_);
    if (calibration_in_progress_ || pending_calibration_request_.has_value()) {
      res->accepted = false;
      res->message = "Calibration request already in progress or queued.";
      return;
    }
    pending_calibration_request_ = pending;
    calibration_queued_.store(true, std::memory_order_release);
  }

  res->accepted = true;
  res->message = enable_mock_mode_
    ? "Calibration request accepted (mock mode): position will be set to the encoder midpoint."
    : "Calibration request accepted; torque state will be preserved and verification is always enabled.";
}

}  // namespace feetech_hardware_interface

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  feetech_hardware_interface::FeetechHardwareInterface,
  hardware_interface::SystemInterface)
