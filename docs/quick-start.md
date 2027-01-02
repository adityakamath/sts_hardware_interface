# Quick Start Guide

Complete setup and usage instructions for the STS Hardware Interface.

---

## Installation

### 1. Clone the Repository

```bash
cd ~/ros2_ws/src
git clone https://github.com/adityakamath/sts_hardware_interface.git
```

### 2. Build the Package

```bash
cd ~/ros2_ws
colcon build --packages-select sts_hardware_interface
source install/setup.bash
```

---

## Hardware Setup

### 1. Connect Motors

- Connect Feetech STS servos to USB-to-serial adapter (RS485 or TTL)
- Use daisy-chain topology to connect multiple motors on a single bus
- This hardware interface supports **1 to 253 motors** on a single serial bus
- Default baud rate: 1000000
- Ensure each motor has a unique ID (1-253)

### 2. Configure Motor IDs

Use the Feetech debugging software or vendor tools to:

- Assign unique IDs to each motor
- Set appropriate baud rate
- Verify motors respond to commands

### 3. Find Serial Port

```bash
# List available serial ports
ls /dev/tty*

# Common ports: /dev/ttyUSB0, /dev/ttyACM0
```

### 4. Set Serial Port Permissions

```bash
# Give user access to serial port
sudo chmod 666 /dev/ttyACM0

# Or add user to dialout group (permanent solution, requires logout)
sudo usermod -aG dialout $USER
```

---

## Running the Examples

This package provides ready-to-use example launch files that demonstrate different use cases.

### Example 1: Single Motor (Velocity Mode)

The simplest example with one motor in velocity mode.

**What it includes:**

- URDF: [config/single_motor_velocity.urdf.xacro](../config/single_motor_velocity.urdf.xacro)
- Controllers: [config/single_motor_velocity_controllers.yaml](../config/single_motor_velocity_controllers.yaml)
- Launch file: [launch/single_motor_velocity.launch.py](../launch/single_motor_velocity.launch.py)

**How to run:**

```bash
# With real hardware
ros2 launch sts_hardware_interface single_motor_velocity.launch.py serial_port:=/dev/ttyACM0

# With custom motor ID (default is 1)
ros2 launch sts_hardware_interface single_motor_velocity.launch.py serial_port:=/dev/ttyACM0 motor_id:=5

# In mock mode (no hardware required)
ros2 launch sts_hardware_interface single_motor_velocity.launch.py use_mock:=true

# With the velocity deadman: the wheel stops by itself if the computer goes silent
ros2 launch sts_hardware_interface single_motor_velocity.launch.py velocity_deadman:=0.4
```

> **Velocity deadman:** it puts the servo in step mode and saves that on the servo. Read [Velocity deadman](../README.md#velocity-deadman) before using it. To try it, raise the wheel, command a speed, then freeze the driver with `pkill -STOP -f ros2_control_node`: the wheel stops. `pkill -CONT -f ros2_control_node` resumes it.

> **Note:** `joint_state_publisher_gui` is **not** used with these launch files. When the
> `ros2_control` stack is running, `joint_state_broadcaster` already publishes to `/joint_states`
> and drives `robot_state_publisher`. Adding `joint_state_publisher_gui` on top would conflict
> with that and have no effect. Use `joint_state_publisher_gui` only when launching
> `robot_state_publisher` alone (no `ros2_control`), e.g. for pure URDF visualization.

**What it does:**

1. Loads robot description with one continuous joint (`wheel_joint`)
2. Starts `ros2_control` node with velocity controller
3. Spawns `joint_state_broadcaster` and `velocity_controller`

**Mock Mode Behavior:**

When running in mock mode (`use_mock:=true`), the hardware interface simulates realistic sensor feedback:

- **Voltage:** ~12V with load-dependent voltage drop of up to 0.5V (11.5-12V range)
- **Temperature:** Ambient 25°C + thermal heating from velocity/load (typically 25-40°C)
- **Current:** Proportional to motor effort (up to ~1A at maximum effort)
- **Emergency stop:** Clears all command interfaces to match real hardware behavior

**Test the motor:**

```bash
# Command velocity (rad/s)
ros2 topic pub /velocity_controller/commands std_msgs/msg/Float64MultiArray "data: [2.0]"

# Monitor joint state
ros2 topic echo /joint_states

# Monitor additional state (voltage, temperature, current, is_moving)
ros2 topic echo /state_interfaces_broadcaster/values
 
# (Optional) Monitor motor diagnostics in real time
ros2 launch sts_hardware_interface motor_diagnostics.launch.py
ros2 topic echo /diagnostics
  # Or view in rqt:
  rqt_robot_monitor
```

### Example 2: Single Motor (Position Mode)

The simplest example with one motor in position (servo) mode, using a joint trajectory controller for precise angle targeting.

**What it includes:**

- URDF: [config/single_motor_position.urdf.xacro](../config/single_motor_position.urdf.xacro)
- Controllers: [config/single_motor_position_controllers.yaml](../config/single_motor_position_controllers.yaml)
- Launch file: [launch/single_motor_position.launch.py](../launch/single_motor_position.launch.py)

**How to run:**

```bash
# With real hardware
ros2 launch sts_hardware_interface single_motor_position.launch.py serial_port:=/dev/ttyACM0

# With custom motor ID (default is 1)
ros2 launch sts_hardware_interface single_motor_position.launch.py serial_port:=/dev/ttyACM0 motor_id:=5

# In mock mode (no hardware required)
ros2 launch sts_hardware_interface single_motor_position.launch.py use_mock:=true

# With GUI for manual control (optional)
ros2 launch sts_hardware_interface single_motor_position.launch.py use_mock:=true gui:=true
```

**What it does:**

1. Loads robot description with one revolute joint (`arm_joint`) limited to 0–2π radians (default range; set `position_center_steps: 2048` in the URDF for a ±π range)
2. Starts `ros2_control` node with joint trajectory controller
3. Spawns `joint_state_broadcaster` and `arm_controller`

**Test the motor:**

```bash
# Command a position trajectory (radians)
ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory "{
    trajectory: {
      joint_names: ['arm_joint'],
      points: [{positions: [1.57], time_from_start: {sec: 2}}]
    }
  }"

# Monitor joint state
ros2 topic echo /joint_states

# Monitor additional state (voltage, temperature, current, is_moving)
ros2 topic echo /state_interfaces_broadcaster/values

# (Optional) Monitor motor diagnostics in real time
ros2 launch sts_hardware_interface motor_diagnostics.launch.py
ros2 topic echo /diagnostics
  # Or view in rqt:
  rqt_robot_monitor
```

### Example 3: Mixed Mode (Multiple Motors)

Demonstrates six motors (two per mode) in different operating modes on the same serial bus.

**What it includes:**

- URDF: [config/mixed_mode.urdf.xacro](../config/mixed_mode.urdf.xacro)
- Controllers: [config/mixed_mode_controllers.yaml](../config/mixed_mode_controllers.yaml)
- Launch file: [launch/mixed_mode.launch.py](../launch/mixed_mode.launch.py)

**Motors configured:**

- Motors 1–2 (`arm_joint_1`, `arm_joint_2`): **Mode 0** - Position/servo control (closed-loop)
- Motors 3–4 (`wheel_joint_1`, `wheel_joint_2`): **Mode 1** - Velocity control (closed-loop)
- Motors 5–6 (`gripper_joint_1`, `gripper_joint_2`): **Mode 2** - PWM/effort control (open-loop)

**How to run:**

```bash
# With real hardware (requires 6 motors with IDs 1–6)
ros2 launch sts_hardware_interface mixed_mode.launch.py serial_port:=/dev/ttyACM0

# In mock mode
ros2 launch sts_hardware_interface mixed_mode.launch.py use_mock:=true

# With GUI for manual control (optional, requires desktop environment)
ros2 launch sts_hardware_interface mixed_mode.launch.py use_mock:=true gui:=true
```

**What it does:**

1. Loads robot description with six joints in three modes (two per mode)
2. Starts `ros2_control` node with SyncWrite enabled for efficiency
3. Spawns multiple controllers:
   - `joint_state_broadcaster` - publishes joint states
   - `wheel_controller` - velocity control for two wheel joints
   - `arm_controller` - trajectory control for two arm joints
   - `gripper_controller` - effort control for two gripper joints

**Test each motor:**

```bash
# Wheel (velocity command)
# Wheel (velocity command - two wheels)
ros2 topic pub /wheel_controller/commands std_msgs/msg/Float64MultiArray "data: [3.0, 3.0]"

# Arm (position trajectory - two arm joints)
ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory "{
    trajectory: {
      joint_names: ['arm_joint_1', 'arm_joint_2'],
      points: [{positions: [1.0, 1.0], time_from_start: {sec: 2}}]
    }
  }"

# Gripper (effort command - two grippers)
ros2 topic pub /gripper_controller/commands std_msgs/msg/Float64MultiArray "data: [0.5, 0.5]"
 
# (Optional) Monitor motor diagnostics in real time
ros2 launch sts_hardware_interface motor_diagnostics.launch.py
ros2 topic echo /diagnostics
  # Or view in rqt:
  rqt_robot_monitor
```

---

### Example 4: Single Motor (PWM / Effort Mode)

Demonstrates open-loop PWM control (Mode 2) with a single motor. Unlike Modes 0 and 1 there is no closed-loop feedback — the motor runs at the commanded duty cycle directly.

**What it includes:**

- URDF: [config/single_motor_pwm.urdf.xacro](../config/single_motor_pwm.urdf.xacro)
- Controllers: [config/single_motor_pwm_controllers.yaml](../config/single_motor_pwm_controllers.yaml)
- Launch file: [launch/single_motor_pwm.launch.py](../launch/single_motor_pwm.launch.py)

**How to run:**

```bash
# With real hardware
ros2 launch sts_hardware_interface single_motor_pwm.launch.py serial_port:=/dev/ttyACM0

# With a custom motor ID
ros2 launch sts_hardware_interface single_motor_pwm.launch.py serial_port:=/dev/ttyACM0 motor_id:=5

# Cap maximum duty cycle to 50 % for safety
ros2 launch sts_hardware_interface single_motor_pwm.launch.py serial_port:=/dev/ttyACM0 max_effort:=0.5

# In mock mode (no hardware required)
ros2 launch sts_hardware_interface single_motor_pwm.launch.py use_mock:=true
```

**What it does:**

1. Loads robot description with one continuous joint (`pwm_joint`)
   - Joint type is `continuous` (no position limits) to prevent `JointSaturationLimiter` from clamping effort commands
2. Starts `ros2_control` node with mock or real hardware
3. Spawns two controllers:
   - `joint_state_broadcaster` - publishes position, velocity and effort to `/joint_states`
   - `state_interfaces_broadcaster` - publishes effort, voltage, temperature, current and is_moving to `/state_interfaces_broadcaster/values`
   - `pwm_controller` (`effort_controllers/JointGroupEffortController`) - accepts duty-cycle commands on `/pwm_controller/commands`

**Mock Mode Behavior:**

When running in mock mode (`use_mock:=true`), the hardware interface simulates realistic PWM-driven feedback:

- **Velocity:** Proportional to commanded effort (`velocity = effort × 10.0`); direction sign is preserved
- **Effort state:** Reflects absolute motor load
- **Temperature:** Increases with load (25–40 °C range)
- **Current:** Proportional to effort (up to ~1 A at maximum effort)
- **Voltage:** Drops slightly under load (11.5–12 V range)

**Test the motor:**

```bash
# Forward at 50 % duty cycle
ros2 topic pub /pwm_controller/commands std_msgs/msg/Float64MultiArray "data: [0.5]"

# Reverse at 50 % duty cycle
ros2 topic pub /pwm_controller/commands std_msgs/msg/Float64MultiArray "data: [-0.5]"

# Stop
ros2 topic pub --once /pwm_controller/commands std_msgs/msg/Float64MultiArray "data: [0.0]"

# Monitor all state interfaces (effort, velocity, is_moving, voltage, temperature, current)
ros2 topic echo /state_interfaces_broadcaster/values
```

> **Direction validated on physical hardware:** a sign-inversion bug in `effort_to_raw_pwm` was found and fixed; torque-magnitude calibration is still in progress.

---

## Launch File Arguments

| Argument | Type | Default | Available In | Description |
| --- | --- | --- | --- | --- |
| `serial_port` | string | `/dev/ttyACM0` | All | Serial port path |
| `baud_rate` | int | `1000000` | All | Communication baud rate |
| `use_mock` | bool | `false` | All | Enable mock mode (no hardware) |
| `motor_id` | int | `1` | single_motor_velocity, single_motor_position, single_motor_pwm | Motor ID on serial bus |
| `velocity_deadman` | double | `0` (off) | single_motor_velocity | Seconds of travel the servo keeps queued (0.2–2.0) |
| `max_effort` | double | `1.0` | single_motor_pwm | Maximum PWM duty cycle cap (0.0, 1.0] |

---

## Testing and Monitoring

### 1. Verify Hardware Connection

```bash
ros2 control list_hardware_interfaces
```

Expected output shows available command and state interfaces for each joint.

### 2. Monitor Joint States

**Standard state** (`/joint_states`):

```bash
ros2 topic echo /joint_states  # position, velocity, effort
```

**Additional state** (`/state_interfaces_broadcaster/{names,values}`):

```bash
ros2 topic echo /state_interfaces_broadcaster/values  # Order given by /state_interfaces_broadcaster/names
```

The bundled controller YAMLs already enable this. To change it, list the `<joint>/<interface>` keys you want in your controller YAML (`/dynamic_joint_states` is not published on Lyrical and newer, so the same setup is used on Kilted):

```yaml
state_interfaces_broadcaster:
  ros__parameters:
    interfaces:
      - wheel_joint/voltage
      - wheel_joint/temperature
      - wheel_joint/current
      - wheel_joint/is_moving
      - wheel_joint/effort
```

See [config/mixed_mode_controllers.yaml](../config/mixed_mode_controllers.yaml) for complete example.

### 3. Check Controller Status

```bash
# List all controllers
ros2 control list_controllers

# Check specific controller state
ros2 control list_hardware_components
```

### 4. Emergency Stop Testing

```bash
# Activate emergency stop (stops ALL motors, disables torque)
ros2 service call /emergency_stop std_srvs/srv/SetBool "{data: true}"

# Release emergency stop
ros2 service call /emergency_stop std_srvs/srv/SetBool "{data: false}"

# Monitor emergency stop events (service introspection - full request/response content)
ros2 topic echo /emergency_stop/_service_event
```

### 5. One-Key Midpoint Calibration (Position Mode)

```bash
# Calibrate all configured joints
ros2 service call /one_key_calibration sts_hardware_interface/srv/OneKeyCalibration "{motor_ids: []}"

# Calibrate selected joints by motor ID
ros2 service call /one_key_calibration sts_hardware_interface/srv/OneKeyCalibration "{motor_ids: [1, 2]}"
```

Notes:

- Calibration is only relevant for Mode 0 (position) joints, since only position control uses the midpoint. The service is created whenever the hardware interface is configured and does not reject other modes.
- `motor_ids: []` targets all configured joints, including Mode 1 and 2 ones where it has no useful effect; list the Mode 0 motor IDs explicitly.
- A request containing a motor ID that is not configured is rejected, as is a request made while another calibration is queued or running.
- Torque state is preserved automatically per motor and post-write verification is always enabled.
- **Untested:** this calibration path is currently untested on physical hardware.

### 6. Monitor Motor Diagnostics

The `motor_diagnostics_node` provides real-time health monitoring for all motors. It subscribes to `/state_interfaces_broadcaster/{names,values}` and publishes aggregated diagnostic status to `/diagnostics`, which can be viewed in rqt or echoed in the terminal.

**How to launch:**

```bash
ros2 launch sts_hardware_interface motor_diagnostics.launch.py
```

**View diagnostics:**

```bash
ros2 topic echo /diagnostics
# Or use rqt for a graphical view:
rqt_robot_monitor
```

**Customize thresholds:**
Edit `config/motor_diagnostics_config.yaml` to set warning/error levels for voltage, temperature, and current.

**Typical uses:**
- Early detection of hardware faults (overheating, low voltage)
- Continuous monitoring in the field
- Integration with fleet management dashboards

---

## Troubleshooting

### Motors Not Responding

**Problem:** Motors don't move or hardware interface fails to start.

**Solutions:**

1. **Check serial port permissions:**
   ```bash
   sudo chmod 666 /dev/ttyACM0
   ```

2. **Verify motor IDs match configuration:**
   - Use vendor tools to check actual motor IDs
   - Ensure URDF `motor_id` parameters match physical motors

3. **Test baud rate:**
   - Try different baud rates: `baud_rate:=115200`
   - Verify motor baud rate matches configuration

4. **Test in mock mode:**
   ```bash
   ros2 launch sts_hardware_interface single_motor_velocity.launch.py use_mock:=true
   ```
   If mock mode works, issue is hardware/communication related.

5. **Check diagnostics for hardware faults:**
  ```bash
  ros2 launch sts_hardware_interface motor_diagnostics.launch.py
  ros2 topic echo /diagnostics
  ```
  Look for warnings about voltage, temperature, or current.

### Communication Errors

**Problem:** Frequent "Failed to read feedback" or "Failed to write command" errors.

**Solutions:**

1. **Check cable quality and connections:**
   - Ensure solid connections at both ends
   - Try a different USB-to-serial adapter
   - Check for loose daisy-chain connections

2. **Reduce controller update rate:**
   ```yaml
   controller_manager:
     ros__parameters:
       update_rate: 50  # Reduce from 100 Hz
   ```

3. **Enable SyncWrite for multi-motor setups:**
   ```xml
   <param name="use_sync_write">true</param>
   ```

4. **Test with single motor first:**
   - Isolate communication issues by testing one motor
   - Add motors incrementally

5. **Use diagnostics to identify issues:**
  ```bash
  ros2 launch sts_hardware_interface motor_diagnostics.launch.py
  ros2 topic echo /diagnostics
  ```
  Diagnostics may report communication or hardware errors.

6. **Too many motors on one SyncWrite bus:** past 31 motors (7-byte payloads), SyncWrite
   silently sends nothing rather than erroring - split across multiple `serial_port`s instead.

7. **Read the decoded servo error in the log:** failed reads/writes now log the servo's status
   byte decoded into a named fault (e.g. `overheat error`, `voltage error`, `overload error`)
   instead of a raw integer - this often tells you which of the above solutions to try first.

### Position Jumps or Drift

**Problem:** Motor position jumps unexpectedly or drifts over time.

**Solutions:**

1. **Verify position and velocity limits:**
   ```xml
   <param name="min_position">0.0</param>
   <param name="max_position">6.283</param>  <!-- 2π radians -->
   <param name="max_velocity">5.22</param>   <!-- rad/s, optional -->
   ```

2. **Check position range:**
   - Default range is [0, 2π) radians (center at step 4095)
   - For [−π, +π] range, set `position_center_steps: 2048` in joint parameters
   - Commands outside the encoder range are clamped (not wrapped)

3. **Monitor encoder values:**
   ```bash
   ros2 topic echo /joint_states
   ```

### Emergency Stop Stuck

**Problem:** Motors won't accept commands after emergency stop.

**Solutions:**

1. **Release emergency stop:**
   ```bash
   ros2 service call /emergency_stop std_srvs/srv/SetBool "{data: false}"
   ```

2. **Restart controller manager:**
   ```bash
   ros2 control reload_controller_libraries
   ```

3. **Check motor error states:**
   ```bash
   ros2 topic echo /state_interfaces_broadcaster/values
   ```

### Mock Mode Not Working

**Problem:** Mock mode fails to start or behave correctly.

**Solutions:**

1. **Verify mock mode is enabled:**
   ```bash
   ros2 launch sts_hardware_interface single_motor_velocity.launch.py use_mock:=true
   ```

2. **Check for conflicting hardware:**
   - Ensure real hardware is disconnected
   - Serial port should not be in use

3. **Monitor simulated state:**
   ```bash
   ros2 topic echo /joint_states
   ros2 topic echo /state_interfaces_broadcaster/values  # Check voltage, temperature, current
   ```
   Mock mode simulates realistic velocity integration and sensor feedback (voltage 11.5-12V with load-dependent drop, temperature 25-40°C, current proportional to effort up to ~1A).

---

## Running the Test Suite

The package includes a full test suite that runs without physical hardware — no serial port or motors needed.

### Prerequisites

- No special hardware required; all tests use mock mode
- No other ROS 2 nodes (e.g. a Zenoh router, other `controller_manager` instances) running in the same namespace when executing the launch integration tests

### Run All Tests

```bash
# Build first (required before running tests)
colcon build --packages-select sts_hardware_interface

# Run all tests
colcon test --packages-select sts_hardware_interface

# View detailed pass/fail output
colcon test-result --verbose
```

### Test Groups

| Test File | Type | Tests | What Is Covered |
|---|---|---|---|
| `test_step_deadman.cpp` | C++ unit | 8 | What the velocity deadman queues each cycle |
| `test_conversions.cpp` | C++ unit | 33 | All unit conversion math (steps↔radians with configurable center, velocity, effort, speed, acceleration, clamping, ±∞ edge cases) |
| `test_hardware_interface.cpp` | C++ unit | 113 | Mock-mode lifecycle, parameter validation, read/write behavior for all three operating modes, emergency stop |
| `test_single_motor_velocity.launch.py` | Launch integration | 6 | Full controller_manager stack — single velocity-mode motor in mock mode |
| `test_single_motor_position.launch.py` | Launch integration | 5 | Full controller_manager stack — single position-mode motor in mock mode |
| `test_mixed_mode.launch.py` | Launch integration | 6 | Six-motor mixed-mode stack (position, velocity, PWM) in mock mode |
| `test_motor_diagnostics.launch.py` | Launch integration | 6 | Motor diagnostics node integration with hardware interface feedback |

### Run Specific Test Groups

```bash
# C++ unit tests only (fast, no ROS nodes required)
colcon test --packages-select sts_hardware_interface \
  --ctest-args -R "test_conversions|test_hardware_interface|test_step_deadman"

# Launch integration tests only
colcon test --packages-select sts_hardware_interface \
  --ctest-args -R "test_single_motor_velocity|test_single_motor_position|test_mixed_mode|test_motor_diagnostics"
```

### Interpreting Results

```
Summary: X tests, 0 errors, 0 failures, Y skipped
```

- **Skipped** (not failed): the `cppcheck` linter reports skipped files (the vendored SCServo SDK).
- **Run on their own ROS domain:** the launch tests start a real `controller_manager`, so run them with a free `ROS_DOMAIN_ID` (for example `env ROS_DOMAIN_ID=87 colcon test ...`) while another ROS 2 session is running.
- All other tests must pass. If any fail, run `colcon test-result --verbose` and check the per-test logs in `log/latest_test/`.

---

## Next Steps

### For Basic Users

- Modify `motor_id` values to match your hardware
- Adjust `baud_rate` if using different motor configuration
- Test emergency stop behavior for safety validation

### For Advanced Users

- Create custom URDF configurations for your robot
- Implement custom controllers using ros2_control framework
- Configure mixed-mode operation for complex mechanisms
- See the [Design document](design.md) for detailed implementation information

### For Developers

- Enable mock mode for hardware-free development
- Study example configurations in `config/` directory
- Review the [Design document](design.md) for system design details
- Contribute improvements via GitHub pull requests

---

## Additional Resources

- [sts_hardware_interface README](https://github.com/adityakamath/sts_hardware_interface/blob/main/README.md)
- [Design documentation](design.md)
- [ros2_control documentation](https://control.ros.org/)
- [Feetech STS3215 documentation](https://www.feetechrc.com/2020-05-13_56655.html)
- [Original FTServo_Linux SDK](https://github.com/ftservo/FTServo_Linux)
- [SCServo_Linux SDK](https://github.com/adityakamath/SCServo_Linux) — `sts_hardware_interface` vendors a trimmed, STS/SMS-only copy in `include/SCServo_STS`; see the upstream [README](https://github.com/adityakamath/SCServo_Linux/blob/main/README.md) and [docs](https://github.com/adityakamath/SCServo_Linux/tree/main/docs) for the full multi-protocol SDK
