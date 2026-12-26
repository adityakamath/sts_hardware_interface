# Feetech Hardware Interface (STS and HLS series)

![Project Status](https://img.shields.io/badge/Status-Active-green)
![ROS 2](https://img.shields.io/badge/ROS%202-Lyrical%20%7C%20Kilted%20%7C%20Jazzy-blue?style=flat&logo=ros&logoSize=auto)
![C++](https://img.shields.io/badge/C++-17-blue?style=flat&logo=cplusplus&logoColor=white)
[![CI](https://github.com/adityakamath/feetech_hardware_interface/actions/workflows/ci.yml/badge.svg)](https://github.com/adityakamath/feetech_hardware_interface/actions/workflows/ci.yml)
![License](https://img.shields.io/github/license/adityakamath/feetech_hardware_interface?label=License)

`ros2_control` `SystemInterface` for Feetech STS series (STS3215 and compatible) and HLS series (HLS3950M and compatible) servo motors.

**Status:** Modes 0 (Position), 1 (Velocity) and 2 (PWM/Effort) are tested on physical hardware; torque-magnitude calibration is still in progress. On STS, `/one_key_calibration` is covered by mock-mode unit tests only. [HLS support](#hls-servos) is tested on an HLS3950M, alone and on one bus with an STS3215, under ROS 2 Lyrical.

> [!NOTE]
> **`sts_hardware_interface` is now `feetech_hardware_interface`.** It drives STS and HLS servos. See [Moving from sts_hardware_interface](#moving-from-sts_hardware_interface).
>
> If you use STS servos only and do not want to change your project, use the `sts_only` tag. It keeps the old package name and has no HLS support:
>
> ```bash
> git clone --branch sts_only https://github.com/adityakamath/sts_hardware_interface.git
> ```

## Features

- **Multi-motor:** 1 to 253 motors on one serial bus, with SyncWrite for chains
- **Three operating modes per motor:** Position, Velocity and PWM/Effort, mixable on the same bus (HLS adds constant-current torque control as a fourth)
- **STS and HLS together:** set `motor_series` per joint
- **State feedback:** position, velocity, load, voltage, temperature, current, motion status
- **Safety:** broadcast emergency stop, hardware limits, automatic error recovery
- **EEPROM configuration:** optional per-joint PID and protection parameters written at startup
- **Read-only joints:** joints with no command interface have torque disabled but still report state, so a leader arm can share a bus with follower arms
- **REP-103:** automatic direction inversion for counter-clockwise-positive rotation
- **Mock mode:** hardware-free simulation for development and tests
- **Motor diagnostics node:** health, stall, voltage, current and temperature monitoring

## Quick Start

```bash
cd ~/ros2_ws/src
git clone --recursive https://github.com/adityakamath/feetech_hardware_interface.git
cd ~/ros2_ws
colcon build --packages-select feetech_hardware_interface
```

The [Quick Start guide](docs/quick-start.md) covers the example launch files and hardware setup.

## Moving from sts_hardware_interface

The package is now `feetech_hardware_interface`, because it drives both STS and HLS servos.

| Old | New |
|---|---|
| Package `sts_hardware_interface` | `feetech_hardware_interface` |
| Plugin `sts_hardware_interface/STSHardwareInterface` | `feetech_hardware_interface/FeetechHardwareInterface` |
| Service type `sts_hardware_interface/srv/OneKeyCalibration` | `feetech_hardware_interface/srv/OneKeyCalibration` |
| Parameter node `sts_hardware_interface_node` | `feetech_hardware_interface_node` |
| Headers `sts_hardware_interface/...` | `feetech_hardware_interface/...` |

The old plugin name still loads, so URDFs need no change. Change `package.xml` dependencies, `FindPackageShare` and `$(find ...)` calls, service clients and YAML keys for the parameter node. To stay on the old STS-only package, use the [`sts_only`](https://github.com/adityakamath/feetech_hardware_interface/tree/sts_only) tag.

## URDF Configuration

```xml
<ros2_control name="sts_system" type="system">
  <hardware>
    <plugin>feetech_hardware_interface/FeetechHardwareInterface</plugin>
    <param name="serial_port">/dev/ttyACM0</param>
    <param name="baud_rate">1000000</param>
    <param name="use_sync_write">true</param>
  </hardware>

  <joint name="wheel_joint">
    <param name="motor_id">1</param>
    <param name="operating_mode">1</param>

    <command_interface name="velocity"/>
    <!-- acceleration is optional for velocity mode.
         With use_sync_write=true and proportional_acc_max != 0 (default): proportional acceleration always wins; this interface is ignored.
         With use_sync_write=true and proportional_acc_max == 0: per-joint commanded acceleration is used.
         With use_sync_write=false: per-joint commanded acceleration is always used. -->
    <!-- <command_interface name="acceleration"/> -->

    <!-- State interfaces (optional declarations for documentation) -->
    <state_interface name="position"/>
    <state_interface name="velocity"/>
    <state_interface name="effort"/>
    <state_interface name="temperature"/>
    <!-- Optional: All 7 state interfaces can be enabled if needed -->
  </joint>
</ros2_control>
```

## Emergency Stop

Emergency stop functionality is available via ROS 2 service (`std_srvs/SetBool`). The service names here (`emergency_stop`, `one_key_calibration`) and the diagnostics topic below are relative: with no namespace they are `/emergency_stop` etc., and under a robot namespace (e.g. `/robot1`) they become `/robot1/emergency_stop`.

```bash
# Activate emergency stop (stops ALL motors, disables torque)
ros2 service call /emergency_stop std_srvs/srv/SetBool "{data: true}"

# Release emergency stop
ros2 service call /emergency_stop std_srvs/srv/SetBool "{data: false}"
```

Activating stops all motors immediately and disables torque.

Releasing turns the torque back on without a jump. The driver first sets each servo's goal to its present position, so an arm that sagged or that you moved by hand stays where it is. It then holds each joint at its present position until the controller's position command is within about 2° (0.035 rad) of it, and only then follows the command. If a servo does not accept the goal, the driver stays in the emergency stop, logs an error and tries again in the next cycle. Mock mode is unchanged.

A controller keeps its old command during an emergency stop, so a trajectory controller that is still running tries to continue its old move after the release. Cancel its goal and deactivate it during the stop, and activate it again after the release (`so_arm_ros2` does this).

## When the driver stops without a clean shutdown

A servo does not release its torque when the host stops talking. What happens depends on how the driver process ends ([details](docs/design.md#torque-off-when-the-process-dies)):

| How the driver ends | Torque |
|---|---|
| Ctrl+C (SIGINT), SIGTERM, or a normal stop of the launch | Off. The shutdown callbacks run. |
| SIGHUP (closed terminal), SIGQUIT, or a crash (SIGSEGV, SIGABRT, SIGBUS, SIGFPE, SIGILL) | Off. A signal that was ignored before (SIGHUP under `nohup`) stays ignored. |
| SIGKILL, power loss or a crash of the host, a USB drop, a hung driver | **Stays on.** Nothing can run. The arm stays stiff and holds its last goal. |

If the torque stayed on, the arm keeps holding its pose. To release it, start the driver and call the `emergency_stop` service (see above), or cut the servo power. A new start of the driver turns the torque on again.

A torque-off during a crash lets the arm fall under gravity. This is the same as a normal stop, so park the arm at rest before you stop the stack.

## One-Key Midpoint Calibration

Tested on hardware with HLS only. This service sets a servo's current position as its midpoint (`CalibrationOfs`). It is only relevant for position-mode (Mode 0) joints, since only position control uses the midpoint; the service itself does not reject other modes.

- Service: `/one_key_calibration`
- Type: `feetech_hardware_interface/srv/OneKeyCalibration`
- Request fields: `motor_ids` only

```bash
# Calibrate all configured joints
ros2 service call /one_key_calibration feetech_hardware_interface/srv/OneKeyCalibration "{motor_ids: []}"

# Calibrate selected joints by motor ID (use Mode 0 joints)
ros2 service call /one_key_calibration feetech_hardware_interface/srv/OneKeyCalibration "{motor_ids: [1, 2]}"
```

Behavior:

- Empty `motor_ids` means "all configured joints", including any in Modes 1 and 2, where it has no useful effect. List the Mode 0 motor IDs explicitly to avoid that.
- Torque state is preserved per motor:
  - If torque was enabled before calibration, it is disabled for calibration and restored afterwards.
  - If torque was disabled before calibration, it remains disabled.
- Verification is always performed after each calibration write.
- **Mock mode:** the request is accepted (not rejected) and simulates the servo's `CalibrationOfs` command — the joint's position state is set to the encoder midpoint (raw step 2048) without moving. Torque preservation and verification don't apply, since there's no real servo to query.

## Motor Diagnostics Node

This package provides a real-time diagnostics node for STS and HLS motors, monitoring temperature, voltage, current, and detecting internal stalls using feedback from the hardware interface.

**Features:**
- Publishes standard ROS 2 diagnostics to `diagnostics` (`/diagnostics` without a namespace)
- Detects over-temperature, over-current, under/over-voltage, and stall conditions
- Configurable thresholds via YAML
- Can be run standalone or alongside any setup of this hardware interface

**Usage:**

To launch the diagnostics node with the default config:

```bash
ros2 launch feetech_hardware_interface motor_diagnostics.launch.py
```

To use a custom config file:

```bash
ros2 launch feetech_hardware_interface motor_diagnostics.launch.py config_file:=/path/to/your_config.yaml
```

**Configuration Example:**

See [`config/motor_diagnostics_config.yaml`](config/motor_diagnostics_config.yaml):

```yaml
motor_diagnostics_node:
  ros__parameters:
    effort_threshold: 0.5          # normalized effort (0.0–1.0) - threshold for stall detection
    current_threshold: 1.5         # A - current threshold for stall detection
    voltage_min: 6.0               # V - minimum acceptable supply voltage
    voltage_max: 14.0              # V - maximum acceptable supply voltage
    temp_warn: 60.0                # °C - temperature warning threshold
    temp_error: 75.0               # °C - temperature error threshold
    current_max: 3.0               # A - maximum acceptable motor current
    state_topic: state_interfaces_broadcaster  # name of the state_interfaces_broadcaster controller (relative, so it follows the namespace)
    frame_id: base_link            # TF frame named in the diagnostics header; motor_diagnostics.launch.py sets <frame_prefix>base_link from its frame_prefix argument
```

**Node Details:**
- **Node name:** `motor_diagnostics_node`
- **Subscribed topics:** `state_interfaces_broadcaster/names` (control_msgs/Keys, latched) and `state_interfaces_broadcaster/values` (control_msgs/Float64Values), from the `state_interfaces_broadcaster` controller that the bundled launch files spawn. Works the same on Kilted and Lyrical; the topic prefix is the `state_topic` parameter
- **Published topics:** `diagnostics` (diagnostic_msgs/DiagnosticArray)
- **Parameters:** See config YAML above

This node is recommended for all robots using STS or HLS motors to ensure safe operation and early detection of hardware issues.

## Hardware Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `serial_port` | string | *required* | Serial port path (e.g., `/dev/ttyACM0`). The driver takes an exclusive lock on it while it is configured: a second driver on the same port is refused with `Serial port not available: <port> is in use by another process`. A program that does not take the lock (a serial terminal, STSLab) can still open the port, so close it first. |
| `baud_rate` | int | 1000000 | Baud rate: 9600-1000000 |
| `communication_timeout_ms` | int | 100 | Serial timeout: 1-1000 ms |
| `read_cycle_budget_ms` | int | 15 | Time budget for the per-cycle SyncRead replies across all motors: 1-1000 ms. Motors not reached in time keep their last state. |
| `use_sync_write` | bool | true | Enable SyncWrite for multi-motor setups |
| `enable_mock_mode` | bool | false | Simulation mode (no hardware) |
| `proportional_vel_max` | int | 0 | **SyncWrite only.** Velocity value [0–smallest per-joint `max_velocity_steps` among servo-mode joints] assigned to the joint with the largest `\|target_position - current_position\|` delta. All others are scaled proportionally so every joint arrives at its target at the same time. Set to `0` to disable (falls back to per-joint commanded velocity, or raw 0 = hardware max speed if the interface is not declared). Has no effect when `use_sync_write=false`. |
| `proportional_vel_deadband` | double | 0.01 | **SyncWrite only.** Minimum max-delta (rad) below which all joints revert to their commanded velocity (steady-state hold, avoids noise-driven re-scaling). Has no effect when `use_sync_write=false` or `proportional_vel_max=0`. |
| `proportional_acc_max` | int | 100 | **SyncWrite only.** Acceleration value [0–254] assigned to the wheel with the largest `\|target_velocity - current_velocity\|` delta. All others are scaled proportionally so every wheel finishes ramping at the same time. Set to `0` to disable (falls back to per-joint commanded acceleration, or 0 if the interface is not declared). Has no effect when `use_sync_write=false`. |
| `proportional_acc_deadband` | double | 0.05 | **SyncWrite only.** Minimum max-delta (rad/s) below which acceleration 0 is sent to all wheels (steady-state cruise, avoids noise-driven jitter). Has no effect when `use_sync_write=false` or `proportional_acc_max=0`. |
| `reset_states_on_activate` | bool | true | Reset position/velocity states to zero on activation for clean odometry |
| `hold_position_on_activate` | bool | false | Seed each commanded position-mode joint's `position` command from the motor's real position on activation, so the servo holds still instead of moving to the initial 0.0 command until a controller writes its own. Independent of `reset_states_on_activate`. On real hardware, activation fails if a motor's position cannot be read (retried using `configure_ping_retry_attempts`/`configure_ping_retry_delay_ms`). |

## Joint Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `motor_id` | int | *required* | Motor ID on serial bus (1-253) |
| `motor_series` | string | `sts` | `sts` or `hls`. Checked against the servo's model number at startup |
| `operating_mode` | int | 1 | 0=Position (closed-loop), 1=Velocity (closed-loop), 2=PWM (open-loop) on STS. HLS: 2=constant current, 3=PWM. See [HLS servos](#hls-servos) |
| `min_position` | double | 0.0 | Min position limit (radians, Mode 0 only). Also written to the servo as its own limit, see below. |
| `max_position` | double | 6.283 | Max position limit (2π radians, Mode 0 only). Also written to the servo as its own limit, see below. |
| `position_center_steps` | int | 4095 | Raw encoder step mapped to 0 rad, 0–4095 (Mode 0 only). Default gives [0, 2π) range; set to 2048 for approximately [−π, +π] range. |
| `initial_position` | double | *(omit → 0.0)* | Where the joint is sent at startup, in radians (Mode 0 only; ignored with a warning in Modes 1 and 2). Checked against `min_position`/`max_position` when those are set; an invalid value stops the interface from starting. Mock mode starts here too. Omit to send it to 0.0. |
| `max_velocity_steps` | int | 3400 | Motor's max velocity in steps/s, model-dependent (Modes 0 and 1). Set per joint so different STS models can share a bus (STS3215: 3400, STS3032: 2900, STS3235: 3400); for a geared variant, steps/s = rpm × 4096 / 60. Joints on one bus may also use different `operating_mode` values. Also sets the default for `max_velocity` below. |
| `max_velocity` | double | derived from `max_velocity_steps` | Max velocity limit (rad/s, Modes 0 and 1, optional) |
| `max_effort` | double | 1.0 | Maximum allowed effort command ((0.0, 1.0], Mode 2 only). Safety limiter that restricts command range without scaling. |
| `p_coefficient` | int | *(omit)* | Proportional gain written to servo EEPROM on startup (0–255). Mode 0 → position P (addr 21); Mode 1 → velocity P (addr 37); Mode 2 → ignored. Omit to preserve existing EEPROM value. |
| `d_coefficient` | int | *(omit)* | Derivative gain written to servo EEPROM on startup (0–255). Mode 0 only → position D (addr 22); Mode 1/2 → ignored (velocity controller is PI only). Omit to preserve existing EEPROM value. |
| `i_coefficient` | int | *(omit)* | Integral gain written to servo EEPROM on startup (0–255). Mode 0 → position I (addr 23); Mode 1 → velocity I (addr 39); Mode 2 → ignored. Omit to preserve existing EEPROM value. |
| `protection_current` | int | *(omit)* | Hardware current cutoff written to EEPROM (0–65535, 6.5 mA/unit; e.g. 462 ≈ 3.0 A). When exceeded, the servo firmware cuts torque independently of ROS. All modes, addr 28/29. Omit to preserve existing EEPROM value. |
| `overload_torque` | int | *(omit)* | Load percentage threshold that triggers overload protection, written to EEPROM (0–254). All modes, addr 36. Omit to preserve existing EEPROM value. |
| `return_delay` | int | *(omit)* | Servo response delay written to EEPROM (0–254, 2 µs/unit). All modes, addr 7. Omit to preserve existing EEPROM value. |
| `deadband` | int | *(omit)* | Position insensitive-area written to EEPROM (0–255). Mode 0 only → addr 26 (CW_DEAD) and addr 27 (CCW_DEAD), both written to the same value (not independently tunable); Mode 1/2 → ignored (no position dead-zone concept). Omit to preserve existing EEPROM value. |
| `internal_max_vel` | int | *(omit)* | Internal velocity cap register written to EEPROM (0–254), addr 84. Firmware-dependent on STS models. Omit to preserve existing EEPROM value. |
| `internal_max_acc` | int | *(omit)* | Internal acceleration cap register written to EEPROM (0–254), addr 85. Firmware-dependent on STS models. Omit to preserve existing EEPROM value. |
| `internal_acc_coeff` | int | *(omit)* | Internal acceleration-profile coefficient written to EEPROM (0–254), addr 86. Firmware-dependent on STS models. Omit to preserve existing EEPROM value. |
| `internal_control_period` | int | *(omit)* | Internal control-loop period register written to EEPROM (1–254), addr 81. Firmware-dependent on STS models. Omit to preserve existing EEPROM value. |

### Mixed motor types on one bus

All STS motors (STS3215, STS3235, STS3250 and others) speak the same protocol and share one register map, so different models can sit on one bus. Everything that depends on the motor is a per-joint parameter: `max_velocity_steps`, `p_coefficient`/`d_coefficient`/`i_coefficient`, `protection_current`, `overload_torque`, `position_center_steps` and `operating_mode`. The interface does not look the specs up: you type them per joint from the datasheet of the motor you fitted, at your supply voltage.

| Spec on the datasheet | Parameter | Conversion |
|---|---|---|
| No-load speed (rpm, or seconds per 60°) | `max_velocity_steps` | steps/s = rpm × 4096 / 60 = 682.7 / (seconds per 60°). It caps every speed command, in position mode too |
| Stall current (A) | `protection_current` | units = amps / 0.0065. The servo cuts its own torque above it |
| (a load threshold you choose) | `overload_torque` | 0–254, percent of load; the servo's own overload protection |

On STS the torque is not a parameter: the interface never sets or limits it (for HLS, see `current_limit` and `torque_limit` under [HLS servos](#hls-servos)). The stall and rated torque below only tell the models apart and show what each can hold. Examples at 12 V, from the manufacturer's tables (check your exact part: gear-ratio variants of one model differ):

| Motor | Stall torque | Rated (continuous) torque | No-load speed | Stall current |
|---|---|---|---|---|
| STS3215 (1:345) | 30 kg·cm = 2.942 N·m | 10 kg·cm = 0.98 N·m | 0.222 s/60° ≈ 45 rpm ≈ 3072 steps/s | 2.7 A |
| STS3235 | 30 kg·cm = 2.942 N·m | 10 kg·cm = 0.98 N·m | 0.222 s/60° ≈ 45 rpm ≈ 3072 steps/s | 2.7 A |
| STS3250 | 50 kg·cm = 4.903 N·m | 16 kg·cm = 1.57 N·m | 0.133 s/60° ≈ 75 rpm ≈ 5120 steps/s | not in the datasheet |

The stall torque is a peak, not a continuous rating. Keep the torque that a joint must hold against gravity well below the rated (continuous) torque of its motor, and rely on `protection_current` and `overload_torque` as the servo-side overload guard.

At startup the interface reads each motor's model number and firmware version after the ping (read-only, nothing is written) and logs them, for example `Motor 3 (joint 'elbow_flex_joint'): model 0x0309 (9.3), firmware 3.10`. Use it, with the table above, to check that the specs typed for a joint belong to the motor that is fitted: a joint whose log line shows another model than its neighbours is the one to check. The model number does not distinguish every gear-ratio variant of a motor, so the specs always come from your configuration.

**Servo angle limits:** At startup, each Mode 0 joint that sets `min_position`/`max_position` also has them written to the servo as its own limits, replacing any left by another tool (for example a LeRobot calibration), which can stop a joint short of its range without any error. Restart the hardware interface after `/one_key_calibration`. Details are in [design.md](docs/design.md#configuration-parameters).

**Readonly joints:** A joint with **no `<command_interface>` entries** is treated as readonly. It still requires `motor_id` and `operating_mode` (the mode register is written to EEPROM so state feedback is interpreted correctly), but torque is disabled at activation and the joint is excluded from all write loops. All 7 state interfaces are still exported and read every cycle.

## HLS servos

HLS servos use the same protocol and feedback as STS but differ in units, registers and modes. Set `motor_series` to `hls` on each HLS joint. STS and HLS joints can share one bus and any mix of modes. Startup fails if `motor_series` does not match the servo, because an HLS servo driven as STS runs far faster than commanded.

| `operating_mode` | HLS behaviour | Command interfaces |
|---|---|---|
| 0 | Position, with a current limit | `position`; optional `velocity`, `acceleration`, `current_limit` |
| 1 | Velocity, with a current limit | `velocity`, `acceleration`; optional `current_limit` |
| 2 | Constant current (torque). Effort 1.0 = the joint's `current_limit` | `effort` |
| 3 | Open-loop PWM. Effort 1.0 = 100 % duty | `effort` |

| Joint parameter (HLS only) | Default | Description |
|---|---|---|
| `current_limit` | the servo's protection current | Amperes. Limit in modes 0 and 1, full scale in mode 2. The `current_limit` command can only lower it |
| `torque_limit` | *(omit)* | 0 to 1, written to the servo's torque-limit register (not persistent) |
| `multi_turn` | false | Mode 0: absolute position over several turns (±32767 steps). The turn count resets at power-off |

Differences from STS:

- `max_velocity_steps` defaults to 5100 (HLS3950M, 75 rpm at 12 V). Speed resolution is 50 steps/s.
- One `acceleration` unit is about 100 steps/s². 0 means the maximum.
- `overload_torque`, `return_delay` and `internal_*` do not exist on HLS; the driver warns and ignores them, so a URDF written for STS still starts after a motor swap. `deadband` is 0-16 and `protection_current` 0-2047. PID gains are also written to RAM, so they apply at once.
- A current limit that is too low limits speed too: an HLS3950M needs about 1 A to run near full speed with no load.

**Warnings:**

- **Mode 2: effort 0 switches the torque off.** The shaft is free and coasts to a stop; nothing holds it.
- **Mode 2: set `max_velocity`** to limit a free or lightly loaded shaft. Above it the driver stops driving the shaft faster. Without it the shaft reaches full speed.
- **In position mode, `min_position`/`max_position` are stored in the servo's EEPROM.** A new HLS servo has no limits (multi-turn); after this they stay until another tool changes them.
- **Wheel joints:** do not set `min_position`/`max_position` on a mode 1 joint, or its position state stops at that value (also true for STS).
- **Multi-turn joints must be `revolute`** with wide limits. Controllers wrap the angle of a `continuous` joint.
- **After `/one_key_calibration`** a position-mode joint holds its new position until the controller command is within about 2 degrees of it (STS and HLS). Send a goal at the reported position first; a goal that does not pass through that position is ignored.
- **In modes 2 and 3 the current limit register stays at 0 after shutdown**, because writing it would turn the torque on. This driver and the SDK set it with every position or velocity command; a tool that does not must set it, or power-cycle the servo.

### Replace an STS motor with an HLS motor

A URDF without `motor_series` drives STS servos as before. To put an HLS servo on a joint:

1. Give it the old motor's bus ID and set `motor_series` to `hls`. Startup fails without it.
2. Check `max_velocity_steps`. An STS value (3400) still works and limits the HLS to that speed.
3. In mode 2, `effort` is constant current on HLS and PWM duty on STS. Use mode 3 for PWM.
4. Keep `deadband` at 16 or less. The STS-only registers are ignored with a warning.
5. Check the mechanical zero and the travel before you enable a controller. The new servo has its own position offset; `/one_key_calibration` sets it.

### Examples

```bash
# One HLS servo, one launch file per mode
ros2 launch feetech_hardware_interface single_hls_motor_position.launch.py multi_turn:=true
ros2 launch feetech_hardware_interface single_hls_motor_velocity.launch.py
ros2 launch feetech_hardware_interface single_hls_motor_current.launch.py current_limit:=1.0
ros2 launch feetech_hardware_interface single_hls_motor_pwm.launch.py

# One STS and one HLS servo on one bus. Set the limits to your mechanism's range
ros2 launch feetech_hardware_interface mixed_series.launch.py sts_id:=3 hls_id:=1
```

`current_limit` is not claimed by the example controllers. To command it, add a `forward_command_controller` with `interface_name: current_limit`.

## Command Interfaces

**Mode 0 (Position/Servo):**
- `position` - Target position (radians)
- `velocity` *(optional)* - Maximum speed for the position move (rad/s). Behaviour depends on `proportional_vel_max` and `use_sync_write`:
  - `use_sync_write=true` and `proportional_vel_max != 0`: proportional velocity always wins; this command interface is ignored.
  - `use_sync_write=true` and `proportional_vel_max == 0`: per-joint commanded max speed is used (0 = hardware max speed).
  - `use_sync_write=false`: per-joint commanded max speed is always used directly, `proportional_vel_max` has no effect.
- `acceleration` *(optional)* - Acceleration (0-254, unitless protocol value). When omitted: ACC 100 (`DEFAULT_ACCELERATION`). ACC 0 is not "instant" on STS servos - the servo then ignores the commanded speed and creeps at a fixed slow rate.

**Mode 1 (Velocity):**
- `velocity` - Target velocity (rad/s)
- `acceleration` *(optional)* - Acceleration (0-254, unitless protocol value). Behaviour depends on `proportional_acc_max` and `use_sync_write`:
  - `use_sync_write=true` and `proportional_acc_max != 0` (default): proportional acceleration always wins; this command interface is ignored.
  - `use_sync_write=true` and `proportional_acc_max == 0`: per-joint commanded acceleration is used.
  - `use_sync_write=false`: per-joint commanded acceleration is always used directly, `proportional_acc_max` has no effect.

**Mode 2 (STS: PWM/Effort, HLS: constant current):**
- `effort` - STS: PWM duty cycle (-1.0 to +1.0 representing ±100% duty cycle). HLS: fraction of the joint's `current_limit`

**Mode 3 (HLS only, PWM):**
- `effort` - PWM duty cycle (-1.0 to +1.0)

HLS joints in modes 0 and 1 also accept an optional `current_limit` command (amperes).

## State Interfaces

The hardware always exports all 7 state interfaces for every joint (regardless of operating mode):

- `position` - Current position (radians)
- `velocity` - Current velocity (rad/s)
- `effort` - Motor load percentage (-1.0 to +1.0, normalized)
- `voltage` - Supply voltage (volts)
- `temperature` - Internal temperature (°C)
- `current` - Motor current draw (amperes)
- `is_moving` - Motion status (1.0 = moving, 0.0 = stopped)

**Note:** Unlike command interfaces (which must match the operating mode), all state interfaces are always exported regardless of URDF configuration. URDF state interface declarations are optional but recommended for documentation.

## Documentation

- **[Quick Start guide](docs/quick-start.md)** - Detailed setup and usage instructions
- **[Design documentation](docs/design.md)** - Implementation details and design decisions

## Dependencies

- **[ROS 2](https://docs.ros.org/en/kilted/)**: CI-tested on Lyrical, Kilted and Jazzy
- **[ros2_control](https://control.ros.org/)** and **[ros2_controllers](https://control.ros.org/)**
- **[SCServo_Linux](https://github.com/adityakamath/SCServo_Linux)** — vendored in `include/SCServo_STS`, trimmed to STS/SMS and HLS support. See the [upstream README](https://github.com/adityakamath/SCServo_Linux/blob/main/README.md) and [docs](https://github.com/adityakamath/SCServo_Linux/tree/main/docs) for the full multi-protocol SDK documentation.

## License

Apache License 2.0 - See [LICENSE](LICENSE) file.
