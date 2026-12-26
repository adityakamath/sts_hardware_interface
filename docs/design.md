---
layout: page
title: System Design
---

System design and implementation guide for the Feetech STS and HLS series servo motor hardware interface.

## Overview

The Feetech Hardware Interface is a `ros2_control` SystemInterface plugin that connects ROS 2 controllers to Feetech STS and HLS series servo motors, alone or mixed on one bus. Tested with STS3215 and HLS3950M motors, it supports other models of both series (STS3032, STS3235, etc.) through configurable motor-specific parameters. It provides position, velocity, and effort control modes with full state feedback, safety features, and hardware-free simulation. HLS adds a constant-current mode; see [HLS series](#hls-series).

**Key Features:**

- **Scalable multi-motor support:** Control 1 to 253 motors on a single serial bus
- Three operating modes per motor (Position/Servo, Velocity, PWM/Effort)
- Mixed-mode operation on the same serial bus
- Efficient multi-motor coordination with SyncWrite
- Full 7-interface state feedback (position, velocity, effort, voltage, temperature, current, motion status)
- Hardware-level emergency stop
- Automatic error recovery
- Mock mode for hardware-free development
- **Motor diagnostics node:** Real-time health monitoring and diagnostics publishing for all connected motors

---

## System Architecture

```mermaid
flowchart TB
    C["ros2_control controllers<br/>position, velocity, effort"]
    W["FeetechHardwareInterface::write()"]
    SDK["SMS_STS SDK object<br/>same serial frames,<br/>register meanings differ by series"]
    R["FeetechHardwareInterface::read()"]
    BUS["half-duplex serial bus<br/>STS and HLS servos"]
    B["joint_state_broadcaster<br/>state_interfaces_broadcaster"]
    D["motor_diagnostics_node"]
    C -- "commands" --> W
    W --> SDK
    SDK -- "writes, SyncRead request" --> BUS
    BUS -- "SyncRead replies" --> R
    R -- "7 state interfaces" --> B
    B --> D
    D --> DG["/diagnostics"]
```

**Architecture Layers:**
1. **ROS 2 Controllers** - Standard ros2_control controllers (JointTrajectoryController, VelocityController, EffortController)
2. **Hardware Interface** - SystemInterface plugin bridging controllers to motor protocol; also serves `emergency_stop` and `one_key_calibration`
3. **Communication Layer** - SCServo protocol over RS485/TTL serial (half-duplex daisy-chain)
4. **Physical Motors** - Feetech STS and HLS series servo motors with unique IDs (1-253)
5. **Diagnostics Node** - Monitors joint state and publishes aggregated diagnostics to `/diagnostics`

---

## Lifecycle State Machine

```mermaid
flowchart TB
    S((" ")) -- on_init --> U(["Unconfigured"])
    U -- on_configure --> I(["Inactive"])
    I -- on_activate --> A(["Active"])
    A -- on_deactivate --> I
    I -- on_cleanup --> U
```

`read()` and `write()` run only in **Active**. `on_shutdown` goes from any of the three states to **Finalized**.

**Key transitions:**
- **on_init()** → parses URDF params; detects read-only joints (no `<command_interface>` entries → `torque=0`, excluded from all write loops); builds servo/velocity/PWM mode index groups
- **on_configure()** → creates `/emergency_stop` service (even in mock mode); opens serial port; pings all motors and logs each motor's model number and firmware version (read-only); writes optional EEPROM params (PID coefficients, `protection_current`, `overload_torque`, `return_delay`, `deadband`, `internal_*` registers) per joint; writes each Mode 0 joint's `min_position`/`max_position` into the servo's angle-limit registers when they differ (see [Servo angle limits](#configuration-parameters))
- **on_configure()** → creates `/one_key_calibration` (`feetech_hardware_interface/srv/OneKeyCalibration`) unconditionally — calibration is mode-agnostic
- **on_activate()** → `InitMotor(motor_id, mode, torque)` per joint — commanded joints: `torque=1`; read-only joints: `torque=0`. With `hold_position_on_activate=true`, each commanded position-mode joint's `position` command is then seeded from the motor's real position (retried per motor; activation fails if a position cannot be read) so the servo holds still instead of moving to the initial 0.0 command
- **Active cycle** → `read()` sends one SyncRead request for every motor's feedback block, then collects each motor's reply (7 state interfaces); the whole read is time-boxed by `read_cycle_budget_ms`, and a motor that is skipped keeps its last state; `write()` uses SyncWrite per mode group when `use_sync_write=true` and >1 joint/group, else individual writes; read-only joints excluded from all write groups
- **on_deactivate()** → `stop_motor()` per joint (individual writes), `EnableTorque(0)` all joints; returns to INACTIVE — may call `on_activate()` again or `on_cleanup()` to close serial
- **on_cleanup() / on_shutdown()** → disables torque, closes serial port

---

## Operating Modes

Each motor is configured independently: STS has three modes, HLS has four. `motor_series` and `operating_mode` together select the command interfaces:

```mermaid
flowchart LR
    J["joint"] --> S{"motor_series"}
    S -- sts --> A{"operating_mode"}
    S -- hls --> B{"operating_mode"}
    A -- 0 --> A0["position<br/>+ velocity, acceleration"]
    A -- 1 --> A1["velocity<br/>+ acceleration"]
    A -- 2 --> A2["effort = PWM duty"]
    B -- 0 --> B0["position<br/>+ velocity, acceleration, current_limit"]
    B -- 1 --> B1["velocity, acceleration<br/>+ current_limit"]
    B -- 2 --> B2["effort = constant current"]
    B -- 3 --> B3["effort = PWM duty"]
```

| Mode | Use Case | Command Interfaces | Position Limits | Velocity Semantics |
| --- | --- | --- | --- | --- |
| **0: Position** | Arm joints, precise positioning | position, velocity†(optional), acceleration†(optional) | 0 to 2π radians (configurable) | Maximum speed during position move |
| **1: Velocity** | Wheels, continuous rotation | velocity, acceleration†(optional) | Unlimited | Target velocity for continuous rotation |
| **2: PWM/Effort** (STS) | Force control, grippers, open-loop | effort (-1.0 to +1.0) | N/A | N/A (open-loop, no feedback control) |
| **2: Constant current** (HLS) | Torque control, grippers | effort (fraction of `current_limit`) | N/A | N/A (optional `max_velocity` guard) |
| **3: PWM** (HLS) | Open-loop | effort (-1.0 to +1.0) | N/A | N/A |

† Optional interfaces

**Important Notes:**

- **Velocity semantics**: The `velocity` command interface has different meanings in different modes:
  - **Mode 0 (Position)**: Sets the maximum speed when moving to the commanded position
  - **Mode 1 (Velocity)**: Sets the target continuous rotation speed

- **Mode 2 (PWM/Effort) on STS**: This is open-loop control with NO velocity or acceleration parameters. It directly controls motor power via PWM duty cycle, bypassing all position and velocity feedback loops.

### HLS series

At configure time the driver reads each servo's model number and refuses a wrong `motor_series`, because a wrong series runs the motor at the wrong speed:

```mermaid
flowchart TD
    A["ping motor"] --> B{"model number read?"}
    B -- yes --> C{"HLS model (major 10)<br/>matches motor_series?"}
    C -- yes --> D["continue: write EEPROM settings"]
    C -- no --> E["configure fails"]
    B -- no --> F{"motor_series = hls?"}
    F -- yes --> E
    F -- no --> G["warn and continue"]
```

The driver holds one SDK object for both series. STS and HLS use the same serial frame (header, ID, length, instruction, parameters, checksum) and byte order, and keep the feedback block at the same addresses (56-70). **Their register maps are not the same.** Several addresses match but mean different things:

| Register | STS | HLS |
|---|---|---|
| 33, mode 2 | PWM | constant current |
| 33, mode 3 | stepper (not used) | PWM |
| 44-45 | goal time; PWM output in mode 2 | current limit (modes 0, 1) or output (modes 2, 3) |
| 46-47, goal speed | steps/s; 0 = maximum in position mode | units of 50 steps/s; 0 = stop |
| 36, 80-86 | overload torque and tuning registers | not used by the driver |

So the driver never treats an HLS servo as STS: it checks the model number against `motor_series` and converts values per series. The HLS register numbers and conversions are in [`hls_conversions.hpp`](../include/feetech_hardware_interface/hls_conversions.hpp), a header of pure functions with its own unit tests.

- **Writes:** an HLS goal is one 7-byte block at register 41 (acceleration, position, current limit, speed). A mixed group sends one SyncWrite per series.
- **Speed 0** means stop on HLS and "maximum" on STS, so a position move without a velocity command is sent the joint's maximum.
- **Register 44** is the current limit (modes 0 and 1) or the output (modes 2 and 3). A write in modes 2 and 3 enables torque, so no code writes it after torque-off.
- **Signs:** in modes 2 and 3 a positive raw value turns towards lower encoder steps, which is positive in ROS, so effort is not negated (STS PWM is).
- **Activation:** torque off, mode (EEPROM written only when it changes), output or goal registers, torque on.
- **Calibration** is instruction `0x0B`, not the STS torque-switch value.
- **Status byte** bits: voltage, magnetic encoder, temperature, current.

### One-Key Midpoint Calibration Service

The hardware interface provides a custom one-key midpoint calibration service. `CalibrationOfs` is a protocol-level servo command — it recenters a motor's raw encoder to step 2048 regardless of how `feetech_hardware_interface` is using that motor, so the service itself is not tied to operating mode. It is only relevant for Mode 0 (position) joints, since only position control uses the midpoint:

- Service: `/one_key_calibration`
- Type: `feetech_hardware_interface/srv/OneKeyCalibration`
- Request: `motor_ids` (`uint16[]`)

Behavior:

- Available for any configured joint, in any operating mode.
- Empty `motor_ids` calibrates all joints.
- Calibration executes on the hardware write thread via a queued request path.
- Torque state is preserved per motor (restore only if it was enabled before calibration).
- A position-mode joint then holds its new position until the controller command is within about 2 degrees of it (as after an emergency stop release), because an old command now means another angle.
- Verification is always performed after calibration writes, checking the raw position lands near step 2048 (the fixed `CalibrationOfs` target) — not the joint's configured `position_center_`, which is a separate, user-defined "0 rad" reference.

```mermaid
flowchart TD
    A["/one_key_calibration request"] --> B["queued, run on the write thread"]
    B --> C{"torque was enabled?"}
    C -- yes --> D["disable torque"] --> E
    C -- no --> E["CalibrationOfs: recenter to raw step 2048"]
    E --> F["read position back"]
    F --> G{"within 25 steps of 2048?"}
    G -- yes --> H["log OK"]
    G -- no --> I["log warning"]
    H --> J{"torque was enabled,<br/>joint commanded, no e-stop?"}
    I --> J
    J -- yes --> K["re-enable torque, hold the new position<br/>until the command is within 0.035 rad"]
    J -- no --> L["leave torque off"]
```

If disabling torque or `CalibrationOfs` fails on a motor, that motor is skipped and the request is reported as completed with errors.

**⚠️ Untested:** Mock-mode behavior has unit test coverage (see Testing below), but this service has not been validated on real hardware, and neither mode has been exercised through the full launch stack.

**Configuration Example:**

```xml
<!-- Mode 0: Position/Servo, default range [0, 2π) -->
<joint name="arm_joint">
  <param name="motor_id">1</param>
  <param name="operating_mode">0</param>
  <param name="min_position">0.0</param>
  <param name="max_position">6.283</param>
</joint>

<!-- Mode 0: Position/Servo with center=2048 for [−π, +π] range -->
<joint name="pan_joint">
  <param name="motor_id">4</param>
  <param name="operating_mode">0</param>
  <param name="position_center_steps">2048</param>
  <param name="min_position">-2.0</param>
  <param name="max_position">2.0</param>
</joint>

<!-- Mode 1: Velocity -->
<joint name="wheel_joint">
  <param name="motor_id">2</param>
  <param name="operating_mode">1</param>
</joint>

<!-- Mode 2: PWM/Effort -->
<joint name="gripper_joint">
  <param name="motor_id">3</param>
  <param name="operating_mode">2</param>
  <param name="max_effort">0.8</param>
</joint>
```

---

## Read-only Joints

A joint with **no `<command_interface>` entries** in the URDF is treated as a readonly joint. This enables teleoperation leader arms, passive sensing joints, or any motor that should only report state without being commanded.

**Behaviour:**

- Torque is disabled at `on_activate()` via `InitMotor(id, mode, 0)` and remains disabled for the entire session, including after emergency stop release.
- The joint is excluded from all mode-grouped write loops (`servo_motor_indices_`, `velocity_motor_indices_`, `pwm_motor_indices_`), so `write()` requires zero per-joint guards.
- All 7 state interfaces are still exported and the motor is still read every cycle — readonly joints appear in `/joint_states` and `/state_interfaces_broadcaster/values` normally.
- No command interfaces are exported, so no controller can claim the joint for commanding.
- `motor_id` and `operating_mode` are still required — `InitMotor` writes the mode register to EEPROM so feedback data (position, velocity) is interpreted correctly.
- EEPROM parameters (`p/d/i_coefficient`, `protection_current`, `overload_torque`, `return_delay`) are still parsed and written if present — this protects the motor even if torque is enabled externally.

**URDF Example (teleoperation leader arm):**

```xml
<!-- Readonly joint: moved by hand, reports position only -->
<joint name="shoulder_pan_leader">
  <param name="motor_id">1</param>
  <param name="operating_mode">0</param>  <!-- position mode for encoder feedback -->
  <!-- no <command_interface> entries -->
  <state_interface name="position"/>
  <state_interface name="velocity"/>
</joint>

<!-- Commanded follower joint on the same bus -->
<joint name="shoulder_pan_follower">
  <param name="motor_id">7</param>
  <param name="operating_mode">0</param>
  <command_interface name="position"/>
  <state_interface name="position"/>
  <state_interface name="velocity"/>
</joint>
```

A teleoperation node subscribes to `/joint_states`, reads the leader joint positions, and publishes them as commands to the follower arm's controller. Both arms share a single hardware interface and serial bus.

---

## State Interfaces

All modes always export the following state interfaces for every joint:

| Interface | Unit | Description | Scaling Factor |
| --- | --- | --- | --- |
| `position` | radians | Current joint angle | 4096 steps = 2π rad |
| `velocity` | rad/s | Current angular velocity | 3400 steps/s max ≈ 5.22 rad/s |
| `effort` | -1.0 to +1.0 | Motor load (absolute, -100% to +100%) | raw × 0.001 |
| `voltage` | volts | Supply voltage | 0.1V per unit |
| `temperature` | °C | Motor temperature | Direct celsius |
| `current` | amperes | Motor current draw | 6.5mA per unit |
| `is_moving` | 0.0 or 1.0 | Motion status (1.0=moving) | Boolean |

**Note:** All state interfaces are always exported regardless of URDF configuration. URDF state interface declarations are optional but recommended for documentation purposes.

### Accessing State Interfaces

The `joint_state_broadcaster` publishes motor state to two topics:

**Standard state (`/joint_states`):**
- Message type: `sensor_msgs/JointState`
- Contains: `position`, `velocity`, and `effort` fields
- Always available without configuration

**Additional state (`/state_interfaces_broadcaster/{names,values}`):**
- Message types: `control_msgs/Keys` (latched, `<joint>/<interface>` names) and `control_msgs/Float64Values` (values in the same order)
- Published by `state_interfaces_broadcaster`, the same on Kilted and Lyrical (`/dynamic_joint_states` is not published on Lyrical and newer)
- **Requires explicit listing of the desired `<joint>/<interface>` keys** in controller YAML:

```yaml
state_interfaces_broadcaster:
  ros__parameters:
    interfaces:
      - wheel_joint/effort
      - wheel_joint/voltage
      - wheel_joint/temperature
      - wheel_joint/current
      - wheel_joint/is_moving
```

See [config/mixed_mode_controllers.yaml](../config/mixed_mode_controllers.yaml) for a complete example.

---

## Configuration Parameters

### Hardware Parameters

Configure these at the `<hardware>` level in your URDF:

| Parameter | Type | Default | Range/Options | Description |
| --- | --- | --- | --- | --- |
| `serial_port` | string | *required* | Valid path | Serial port path (e.g., `/dev/ttyACM0`) |
| `baud_rate` | int | 1000000 | 9600, 19200, 38400, 57600, 115200, 500000, 1000000 | Communication baud rate |
| `communication_timeout_ms` | int | 100 | 1-1000 | Serial communication timeout (ms) |
| `read_cycle_budget_ms` | int | 15 | 1-1000 | Time budget (ms) for the per-cycle SyncRead replies across all motors. Once it is spent, the remaining motors are skipped for that cycle (their last state is kept, and it is not counted as a read error). Without it, each unresponsive motor could block for up to `communication_timeout_ms` and the delays would stack within one cycle. |
| `use_sync_write` | bool | true | true/false | Batch commands for multiple motors |
| `enable_mock_mode` | bool | false | true/false | Simulation mode (no hardware required) |
| `proportional_vel_max` | int | 0 | 0–(smallest per-joint `max_velocity_steps` among servo-mode joints) | **SyncWrite only.** Velocity (steps/s) assigned to the servo joint with the largest \|target_position − current_position\| delta. All others are scaled proportionally so every joint arrives at its target at the same time. Set to `0` to disable (falls back to per-joint commanded velocity, or raw 0 = hardware max speed if the interface is not declared). Has no effect when `use_sync_write=false`. |
| `proportional_vel_deadband` | double | 0.01 | ≥ 0.0 rad | **SyncWrite only.** Minimum max-delta (rad) below which all joints revert to their commanded velocity (avoids noise-driven re-scaling at steady-state). Has no effect when `use_sync_write=false` or `proportional_vel_max=0`. |
| `proportional_acc_max` | int | 100 | 0–254 | **SyncWrite only.** Acceleration value [0–254] assigned to the velocity joint with the largest \|target_velocity − current_velocity\| delta. All others are scaled proportionally so every wheel finishes ramping at the same time. Set to `0` to disable (falls back to per-joint commanded acceleration, or ACC=0 if the interface is not declared). Has no effect when `use_sync_write=false`. |
| `proportional_acc_deadband` | double | 0.05 | ≥ 0.0 rad/s | **SyncWrite only.** Minimum velocity delta (rad/s) below which ACC=0 is sent to all wheels (avoids jitter during steady-state cruise). Has no effect when `use_sync_write=false` or `proportional_acc_max=0`. |
| `reset_states_on_activate` | bool | true | true/false | Reset position/velocity states to zero on activation for clean odometry |
| `hold_position_on_activate` | bool | false | true/false | Seed each commanded position-mode joint's `position` command from the motor's real position on activation, so the servo holds still instead of moving to the initial 0.0 command until a controller writes its own. Independent of `reset_states_on_activate`. On real hardware, activation fails if a motor's position cannot be read (retried using `configure_ping_retry_attempts`/`configure_ping_retry_delay_ms`). |

**Protocol Constants (hardcoded, same for STS and HLS motors):**

- `max_acceleration`: 254 (protocol limit for acceleration byte)
- `max_position`: 4095 (12-bit encoder, 0-4095 steps)
- `max_pwm`: 1000 (PWM duty cycle range)

### Joint Parameters

Configure these per `<joint>` in your URDF:

| Parameter | Type | Default | Range | Description |
| --- | --- | --- | --- | --- |
| `motor_id` | int | *required* | 1-253 | Motor ID on serial bus |
| `operating_mode` | int | 1 | 0, 1, 2 | 0=Position, 1=Velocity, 2=PWM |
| `min_position` | double | 0.0 | any | Min position limit (radians, Mode 0 only). Also written to the servo's own angle-limit registers, see below. |
| `max_position` | double | 6.283 | any | Max position limit (radians, Mode 0 only). Also written to the servo's own angle-limit registers, see below. |

**Servo angle limits.** In `on_configure()`, each Mode 0 joint that is not read-only and has position limits gets those limits written into the servo's min/max angle-limit registers (addrs 9 and 11), so the servo itself enforces them. Positive radians are fewer steps, so `max_position` becomes the servo's *minimum* (`radians_to_raw_position` with the joint's `position_center_steps`, clamped to 0–4095). The registers are read first and written only when they differ, so a normal start does no EEPROM writes, and the log shows the old and new values when it does. This overrides limits left in EEPROM by another tool, such as a LeRobot calibration: a stale minimum otherwise stops a joint short of its URDF range with no error, because the servo refuses the move. A range that leaves no servo range (`min` ≥ `max` in steps) fails `on_configure()`. After `/one_key_calibration` recenters a servo, restart the hardware interface so the limits are rewritten in the new frame.

**Initial position.** A position command defaults to 0.0 rad (`cmd_default()`), and `write()` sends it as a target until a controller writes its own, so activating the interface sends every joint to zero. `initial_position` replaces that default for Mode 0 joints: it only seeds the command when the handles are first bound, and writes nothing to EEPROM. It is validated in `on_init()` (finite, and inside `min_position`/`max_position` when those are set; an out-of-range or non-numeric value fails init), and ignored with a warning in Modes 1 and 2. In mock mode the simulated joint's state also starts there, when `reset_states_on_activate` is true, instead of at zero. `hold_position_on_activate` seeds the command from the motor's real position after this, so on real hardware it wins when both are set. **Untested on hardware:** the mock path is covered by tests and a live mock run, but how the real arm behaves when a controller activates right after (for example one that holds the measured position) has not been checked yet.
| `position_center_steps` | int | 4095 | 0–4095 | Raw encoder step mapped to 0 rad (Mode 0 only). Default gives [0, 2π) range; set to 2048 for approximately [−π, +π] range. |
| `initial_position` | double | *(omit → 0.0)* | finite; within `min_position`..`max_position` when either is set | Initial position command in radians (Mode 0 only; ignored with a warning in Modes 1 and 2). Position commands otherwise start at 0.0, so activation sends every joint to zero until a controller writes its own command; this sends the joint here instead. In mock mode the simulated joint also starts here. `hold_position_on_activate` takes precedence on real hardware. |
| `max_velocity_steps` | int | 3400 | > 0 | Motor's maximum velocity in steps/s, model-dependent (Modes 0 and 1). Set per joint so different STS models can share a bus (STS3215: 3400, STS3032: 2900). Also sets the default for `max_velocity` below. |
| `max_velocity` | double | derived from `max_velocity_steps` | > 0.0 | Max velocity limit (rad/s, Modes 0 and 1) |
| `max_effort` | double | 1.0 | (0.0, 1.0] | Maximum allowed effort command (Mode 2 only). Limits command range without scaling. |
| `p_coefficient` | int | *(omit)* | 0–255 | P gain written to EEPROM at startup. Mode 0 → addr 21; Mode 1 → addr 37; Mode 2: ignored. Omit to preserve existing EEPROM value. |
| `d_coefficient` | int | *(omit)* | 0–255 | D gain written to EEPROM at startup. Mode 0 → addr 22 only; Mode 1 and 2: ignored. Omit to preserve existing EEPROM value. |
| `i_coefficient` | int | *(omit)* | 0–255 | I gain written to EEPROM at startup. Mode 0 → addr 23; Mode 1 → addr 39; Mode 2: ignored. Omit to preserve existing EEPROM value. |
| `protection_current` | int | *(omit)* | 0–65535 | Hardware current cutoff written to EEPROM (6.5 mA/unit; e.g. 462 ≈ 3.0 A). When exceeded, the servo firmware itself cuts torque, independently of ROS. All modes, addr 28/29 (uint16). Omit to preserve existing EEPROM value. |
| `overload_torque` | int | *(omit)* | 0–254 | Load percentage threshold that triggers overload protection, written to EEPROM. All modes, addr 36. Omit to preserve existing EEPROM value. |
| `return_delay` | int | *(omit)* | 0–254 | Servo response delay written to EEPROM (2 µs/unit). All modes, addr 7. Omit to preserve existing EEPROM value. |
| `deadband` | int | *(omit)* | 0–255 | Position insensitive-area written to EEPROM (Mode 0 only; ignored with a warning in Modes 1 and 2). Written to both addr 26 (CW_DEAD) and addr 27 (CCW_DEAD). Omit to preserve existing EEPROM value. |
| `internal_max_vel` | int | *(omit)* | 0–254 | Internal velocity cap register written to EEPROM. Firmware-dependent on STS models. Addr 84. Omit to preserve existing EEPROM value. |
| `internal_max_acc` | int | *(omit)* | 0–254 | Internal acceleration cap register written to EEPROM. Firmware-dependent on STS models. Addr 85. Omit to preserve existing EEPROM value. |
| `internal_acc_coeff` | int | *(omit)* | 0–254 | Internal acceleration-profile coefficient written to EEPROM. Firmware-dependent on STS models. Addr 86. Omit to preserve existing EEPROM value. |
| `internal_control_period` | int | *(omit)* | 1–254 | Internal control-loop period register written to EEPROM. Firmware-dependent on STS models. Addr 81. Omit to preserve existing EEPROM value. |

**Notes on EEPROM parameters (`p/d/i_coefficient`, `protection_current`, `overload_torque`, `return_delay`, `deadband`, `internal_max_vel`, `internal_max_acc`, `internal_acc_coeff`, `internal_control_period`):**

- All listed parameters are optional. Omitting a parameter leaves the servo's existing EEPROM value unchanged — there is no software default that gets written.
- Each EEPROM write requires an unlock/lock cycle (`unLockEeprom` → write → `LockEeprom`). All of a motor's settings are written in a single pass in `on_configure()`, once per motor that has any of them set, in the order P, D, I, `protection_current`, `overload_torque`, `return_delay`, `deadband`, then the `internal_*` registers.
- PID coefficients are filtered by mode at `on_init()` time: `d_coefficient` and `deadband` are only stored for Mode 0 joints, and no PID coefficients are stored for Mode 2 joints (these are ignored with a warning), so `on_configure()` does not need mode checks. The parameter names, ranges and applicable modes are defined once, in `eeprom_specs()` in `feetech_hardware_interface.cpp`.
- `protection_current` uses `writeWord` (two bytes at addrs 28/29 atomically); all other EEPROM params use `writeByte`.

---

## Communication Protocol

### Serial Bus Configuration

- **Protocol:** Feetech STS/SCServo packet format (HLS uses the same)
- **Bus type:** Half-duplex RS485 or TTL serial
- **Topology:** Daisy-chain (all motors on one bus)
- **Motor addressing:** Unique IDs from 1-253 (up to 253 motors per bus)
- **Broadcast ID:** 254 (0xFE) - Reserved for emergency stop commands affecting all motors
- **Baud rates:** 9600, 19200, 38400, 57600, 115200, 500000, 1000000 (default: 1000000)

**Scalability:** The hardware interface can manage an entire serial bus of motors, from a single motor to the maximum capacity of 253 motors. Each motor requires a unique ID (1-253), while ID 254 is reserved for broadcast commands that simultaneously affect all motors on the bus.

### SyncWrite Benefits and Tradeoffs

**Enabled (`use_sync_write: true`, default):**
- ✅ **Benefit:** All motors receive commands in single packet (~5ms vs ~15ms for 3 motors)
- ✅ **Benefit:** Atomic updates - all motors commanded simultaneously
- ⚠️ **Tradeoff:** No per-motor error reporting (SyncWrite returns void)
- **Best for:** Multi-motor systems where timing synchronization matters

**Disabled (`use_sync_write: false`):**
- ✅ **Benefit:** Individual error detection per motor command
- ⚠️ **Tradeoff:** Higher latency (~5ms per motor)
- **Best for:** Single motor setups, debugging communication failures

**Proportional Acceleration (SyncWriteSpe path only):**
When `use_sync_write: true` and multiple velocity-mode motors are active, the hardware interface uses per-wheel ACC scaling to keep all wheels in sync during velocity transitions. Each cycle it computes `delta_i = |target_velocity_i - current_velocity_i|` — where `target_velocity` is the limit-clamped value actually written to the servo, read from the joint's velocity state (`ST_VELOCITY`) populated by the preceding `read()` — and assigns ACC proportionally to the maximum delta across all wheels:

```
delta_i  = |target_velocity_i - current_velocity_i|   (rad/s, clamped target)
ACC_i    = clamp(round(delta_i / max_delta * proportional_acc_max), 1, 254)
T        = max_delta / (proportional_acc_max * 100)    -- same for every wheel
```

This is particularly important for multi-wheel drive geometries (e.g. LeKiwi/omni drives) where different wheels have structurally different delta magnitudes for the same robot-level command. The per-wheel deltas are stored in a pre-allocated `velocity_sync_deltas_` buffer between passes to avoid recomputation. Below `proportional_acc_deadband` rad/s max delta (steady-state cruise), all wheels receive `ACC=0` (hardware-native slew, no ramp imposed). When `proportional_acc_max=0`, the hardware interface falls back to per-joint commanded acceleration (or ACC=0 if the acceleration interface is not declared). The individual-write fallback path is unchanged.

**Proportional Velocity (SyncWritePosEx path only):**
When `use_sync_write: true` and multiple position-mode motors are active, the hardware interface uses per-joint speed scaling to keep all joints in sync during position moves. Each cycle it computes `delta_j = |target_position_j - current_position_j|` and assigns speed proportionally to the maximum delta across all joints:

```
delta_j  = |target_position_j - current_position_j|   (rad, clamped target)
speed_j  = clamp(round(delta_j / max_delta * proportional_vel_max), 1, max_velocity_steps_j)
```

The joint with the largest delta receives `proportional_vel_max` (steps/s); all others are scaled down so every joint arrives at its target at the same time. Per-joint `velocity_max` is respected as an upper bound. Below `proportional_vel_deadband` rad max delta (steady-state hold), all joints revert to their commanded speed. When `proportional_vel_max=0`, the hardware interface falls back to per-joint commanded speed (or raw 0 = hardware max speed if the velocity interface is not declared). The individual-write fallback path is unchanged.

**Performance Optimization:**
The hardware interface pre-computes motor groupings by operating mode during initialization and pre-allocates all SyncWrite communication buffers. This eliminates per-cycle heap allocations, reducing latency and ensuring deterministic performance at high controller update rates (100+ Hz).

---

## Safety Features

### Emergency Stop

Emergency stop is a **hardware-level broadcast command** that stops all motors simultaneously using broadcast ID 254.

**Service Interface:**
The hardware interface exposes a `/emergency_stop` service (`std_srvs/SetBool`):
```bash
# Activate emergency stop (stops ALL motors, disables torque)
ros2 service call /emergency_stop std_srvs/srv/SetBool "{data: true}"

# Release emergency stop
ros2 service call /emergency_stop std_srvs/srv/SetBool "{data: false}"
```

The service response includes `success: true` and a human-readable `message` confirming whether the stop was activated or released.

**Service Introspection:**
Service introspection is enabled on `/emergency_stop`. Full request and response content is published to `/emergency_stop/_service_event` for passive monitoring without additional instrumentation:
```bash
ros2 topic echo /emergency_stop/_service_event
```

```mermaid
flowchart TD
    A["emergency_stop data: true"] --> B["any STS joint: broadcast velocity zero (ID 254)"]
    B --> C["HLS joints in modes 1-3: clear speed / output, one by one"]
    C --> D["torque off on every joint"]
    D --> E["stopped: all commands skipped"]
    E -- "data: false" --> F["position joints: goal = present position"]
    F -- "a write fails" --> E
    F --> G["torque on, commanded joints only"]
    G -- "a write fails" --> E
    G --> H["hold each joint until its command<br/>is within 0.035 rad"]
    H --> I["running"]
```

This is the real-hardware path; in mock mode the write cycle clears every command to zero while the stop is active (see below).

**Implementation:**
The hardware interface creates a ROS 2 node and service server during `on_configure()`. The service callback directly sets an internal emergency stop flag, which is processed in the `write()` cycle. The node is spun in every `read()` cycle using `spin_some()` to process incoming service calls. Using a service rather than a topic provides delivery confirmation — the caller receives an explicit acknowledgment that the command was received.

**Behavior:**

**Real hardware mode:**

1. If the bus has an STS joint, broadcasts a velocity-zero command (`WriteSpe`, ID 0xFE, acceleration=254). Then clears the speed or output of each HLS joint in modes 1-3
2. **Disables torque on all motors** - motors can be freely moved by hand during emergency stop
3. Blocks all subsequent write commands until released
4. On release: sets each servo's goal to its present position, **re-enables torque**, then holds each joint at its present position until the controller's command is near it (see "Holding the pose after a release") and resumes normal operation
5. Emergency stop state persists until explicit release

**Mock mode:**

1. Continuously clears all command interfaces to zero every write cycle while emergency stop is active
2. Mock simulation in `read()` uses these zero commands, resulting in stopped motors
3. Torque disable/enable is simulated (logged but no hardware action)
4. Emergency stop state persists until explicit release

**Torque Management:**

Motor torque is managed as follows:
- **Enabled during:** Normal operation (after `on_activate()`) — commanded joints only
- **Disabled during:** Emergency stop, deactivation (`on_deactivate()`), cleanup (`on_cleanup()`), shutdown (`on_shutdown()`), error states (`on_error()`), and SIGHUP or a crash signal (see "Torque-off when the process dies")
- **Readonly joints:** Torque is never enabled — not on activation, not after emergency stop release. `on_deactivate()` still sends `EnableTorque(id, 0)` which is a harmless no-op.
- **Purpose:** Disabling torque makes motors freely movable by hand, enabling safe manual intervention during emergency stops or when the system is not operational

**Note:** The broadcast uses a velocity-zero command, which an STS servo applies regardless of the motor's configured operating mode. The error handler (`on_error`) uses per-motor mode-specific stop commands instead.

**Important:** Emergency stop is NOT per-joint - it affects all motors on the bus simultaneously in both real and mock modes.

### Holding the pose after a release

A controller keeps its old command during an emergency stop, and a servo keeps its old goal register. The arm can also move while the torque is off (sag, or by hand). Turning the torque on would pull the arm toward the old goal. At the release, `write()` therefore does this on real hardware:

1. For every non-readonly servo joint it writes goal = present position (`WritePosEx` at 0.5 rad/s, with the commanded acceleration). If one write fails, it logs an error and stays in the emergency stop; the next write cycle tries again.
2. It re-enables the torque (commanded joints only).
3. `EstopHold` (`estop_hold.hpp`, no ROS) holds every joint: the position written to the servo is the present position until the controller's command is within `kEstopHoldTolerance` (0.035 rad, about 2°) of it. Each joint ends its own hold. A NaN command never ends it. After that the command passes through as usual, with the joint limits applied.

Mock mode is unchanged: it already sets the command to the present position during the stop. The controllers themselves still hold their old command; `so_arm_ros2`'s `teleop_manager_node` switches them off and on around the stop.

### Serial port lock

`on_configure()` takes an exclusive advisory lock (`flock(LOCK_EX | LOCK_NB)`) on a separate read-only file descriptor of the serial port (`port_lock.hpp`). A second driver, in the same or another process, is refused with `Serial port not available: <port> is in use by another process`, instead of two processes talking on one bus. The kernel drops the lock when the process dies, also on SIGKILL, and `on_cleanup()` releases it after the port is closed. The lock is advisory: a program that does not call `flock` (a terminal program, STSLab) can still open the port. It is a no-op on Windows.

### Torque-off when the process dies

The torque-enable register (address 40) is servo RAM, and the SDK register map has no host-timeout register, so a servo keeps its torque when the host stops talking. The lifecycle callbacks switch it off, but only if they run. SIGINT and SIGTERM end `ros2_control_node` through rclcpp, which runs them. SIGHUP, SIGQUIT and the crash signals do not, and `crash_torque_off.hpp` covers those: after the port opens, `on_configure()` arms a handler for SIGHUP, SIGQUIT, SIGILL, SIGABRT, SIGBUS, SIGFPE and SIGSEGV. `attempt_error_recovery()` arms it again after it reopens the port, because the file descriptor changes, and `on_cleanup()` and `on_shutdown()` disarm it before the port closes.

The handler calls only async-signal-safe functions. It writes the prebuilt frames `FF FF <id> 04 03 28 00 <checksum>` for every configured motor, each twice (a crash in the middle of a normal write leaves half a frame on the bus, which can swallow the first copy), drains the port with a one-second alarm as the timeout, restores the previous action and raises the signal again, so the process ends the way it would have. An action that was `SIG_IGN` is left alone (SIGHUP under `nohup`). The SDK keeps its port handle protected, so the driver reads it through a small derived class.

It is tested with a pipe (`test_crash_torque_off`) and in a real `ros2_control_node` against a pseudo-terminal, and on an HLS3950M with SIGHUP, SIGSEGV and SIGABRT, and on STS3215 motors with SIGSEGV. Before it writes, the handler replaces the port descriptor with `/dev/null` and writes through a private copy: a handler further down the chain (`backward_ros`) keeps the process alive for seconds, and a goal write from the control loop would turn the torque on again. It does not cover SIGKILL, power loss, a USB drop or a hung driver: nothing can run then.

### Automatic Error Recovery

The hardware interface automatically recovers from communication failures:

**Recovery Trigger:**
- Activates after 5 consecutive read or write errors
- Error messages identify the specific failing motor by ID and joint name for easier diagnostics
- The servo's status byte is decoded into named faults (`voltage error`, `overheat error`,
  `overload error`, or `OK`) via `conversions::decode_servo_error()` instead of logging a raw
  integer — see `sts_conversions.hpp`. This is log-output only; it does not change the 5-error
  recovery threshold above.

**Recovery Process:**
1. Close serial port
2. Reopen serial connection
3. Ping all motors to verify presence
4. Reinitialize each motor with configured operating mode
5. Re-enable torque on commanded joints (readonly joints remain torque-disabled)

```mermaid
flowchart TD
    A["read or write error on a motor"] --> B["error counter + 1"]
    B --> C{"5 consecutive errors?"}
    C -- no --> D["tolerate: keep last state, carry on"]
    C -- yes --> E["close and reopen the serial port"]
    E -- fails --> F["return ERROR"]
    E --> G["ping every motor<br/>(recovery_ping_retry_attempts, recovery_ping_retry_delay_ms)"]
    G -- "a motor never answers" --> F
    G --> H["InitMotor with its operating mode<br/>(torque on for commanded joints, off for read-only)"]
    H -- fails --> F
    H --> I["counter reset to 0, resume"]
    F --> J["on_error: stop every motor and disable torque"]
```

Read and write errors are counted separately, and a successful read resets the read counter. A motor skipped because `read_cycle_budget_ms` ran out is not counted as an error.

**Recovery Failure:**
- If recovery fails, hardware interface transitions to ERROR state
- Manual intervention required (restart controller_manager or hardware interface)

### Motor Diagnostics

The `motor_diagnostics_node` provides real-time health monitoring for all motors managed by the hardware interface. It subscribes to `/state_interfaces_broadcaster/{names,values}` and publishes aggregated diagnostic status to the standard `/diagnostics` topic, enabling integration with ROS 2 diagnostic tools and dashboards.

**Features:**
- Monitors voltage, temperature, current, motion status, and effort for each joint
- Detects internal motor stalls (motor not moving with high effort or current)
- Detects and reports out-of-range or abnormal values (e.g., over-temperature, low voltage, over-current)
- Aggregates per-motor status into a single diagnostics message
- Publishes at a configurable rate (default: 2 Hz)
- Compatible with rqt_robot_monitor and other ROS 2 diagnostic consumers

**Architecture:**
- **Input:** `control_msgs/Keys` and `control_msgs/Float64Values` from `/state_interfaces_broadcaster/{names,values}` (state_interfaces_broadcaster)
- **Output:** `diagnostic_msgs/DiagnosticArray` on `/diagnostics`
- **Config:** YAML file for thresholds and warning levels (see `config/motor_diagnostics_config.yaml`)

**Usage:**
1. Launch the diagnostics node:
  ```bash
  ros2 launch feetech_hardware_interface motor_diagnostics.launch.py
  ```
2. View diagnostics in rqt:
  ```bash
  rqt_robot_monitor
  ```
3. Customize thresholds by editing `config/motor_diagnostics_config.yaml`.

**Typical Applications:**
- Early detection of hardware faults (overheating, power issues)
- Continuous monitoring in field robots and research platforms
- Integration with fleet management and remote monitoring systems

See the [README](../README.md#motor-diagnostics-node) for more details and configuration options.

---

## Mock Mode (Simulation)

Test controllers without hardware by setting `enable_mock_mode: true` in hardware configuration.

### Simulation Behavior

**Mode 0 (Position):**
- First-order position control with velocity limiting
- Simulates smooth approach to target position
- Respects commanded maximum velocity

**Mode 1 (Velocity):**
- Direct velocity integration to position
- Immediate velocity response

**Mode 2 (PWM/Effort):**
- PWM scaled to velocity (effort × 10.0 rad/s)
- Simplified torque-to-velocity model

**Additional Simulations:**
- **Load:** Based on velocity percentage (higher speed = higher load percentage)
- **Motion detection:** `is_moving` threshold at 0.01 rad/s
- **Voltage:** Physics-based simulation (nominal 12V with load-dependent drop of up to 0.5V, range 11.5-12V)
- **Temperature:** Thermal model (ambient 25°C + heating from velocity and load, typically 25-40°C range)
- **Current:** Proportional to effort (up to ~1A at maximum load)

**Emergency Stop Behavior:**
Mock mode emergency stop clears the velocity, position and effort command interfaces. Acceleration is left unchanged: it has no effect once those are cleared, and position-mode joints rely on a non-zero default (`DEFAULT_ACCELERATION`, 100) when no `acceleration` interface is declared.

Mock mode provides realistic command/state behavior for controller development without hardware.

---

## Unit Conversions

STS and HLS motors use step-based units internally (HLS speed and current units differ, see [HLS series](#hls-series)). The hardware interface converts between motor units and ROS 2 standard units.

### REP-103 Compliance: Direction Inversion

**Critical Implementation Detail:** STS and HLS motors use clockwise-positive rotation, while ROS 2 follows [REP-103](https://www.ros.org/reps/rep-0103.html) which specifies counter-clockwise positive rotation. The hardware interface automatically inverts the direction for **position** and **velocity** to ensure REP-103 compliance:

- **Position:** Motor position is inverted relative to a configurable center: `radians = (center - raw_position) × (2π / 4096)`, where `center` defaults to 4095 and is configurable per joint via `position_center_steps`
- **Velocity:** Motor velocity sign is negated during conversion
- **Effort/PWM:** Currently NOT inverted (Mode 2 untested - may require inversion)

This inversion is transparent to controllers - they always work with REP-103 compliant values.

### Position Conversion

The position conversion uses a configurable center parameter — the raw encoder step that maps to 0 radians.

**Why a configurable center?** The original implementation hardcoded step 4095 as 0 rad, giving a [0, 2π) range. This caused two problems for joints needing a [−π, +π] range (such as pan-tilt mechanisms): (1) feedback was always reported as a positive angle even when the servo was on the negative side of center, and (2) negative angle commands used `fmod`-based wrapping that silently mapped them to the wrong end of the encoder, causing the servo to traverse nearly a full revolution instead of moving the short way. The configurable center fixes both by unifying read and write into a single consistent formula.

- **Motor units:** 0-4095 steps (12-bit resolution)
- **ROS 2 units:** Depends on `position_center_steps`: default (4095) gives [0, 2π), center=2048 gives approximately [−π, +π]
- **Conversion:** `radians = (center - steps) × (2π / 4096)` — includes REP-103 direction inversion; `center` defaults to 4095 (configurable per joint via `position_center_steps`)
- **Note:** Commands outside the encoder range are clamped to [0, 4095] steps (not wrapped). A center of 2048 produces a slight asymmetry: the range is approximately (not exactly) [−π, +π] because 4096 steps cover exactly 2π but the encoder has only 4096 discrete positions (0–4095), leaving one encoder step of asymmetry at the ±π boundary.

### Velocity Conversion
- **Motor units:** ±3400 steps/s maximum
- **ROS 2 units:** ±5.22 rad/s maximum
- **Conversion:** `rad/s = steps/s × (2π / 4096)`

### Effort/Load Conversion

- **Motor units (State):** -1000 to +1000 (unitless load percentage: -100% to +100% in 0.1% increments)
- **ROS 2 units (State):** -1.0 to +1.0 (normalized motor load, not affected by max_effort)
- **State Conversion:** `effort = load_raw × 0.001`
- **Motor units (Command):** -1000 to +1000 (unitless PWM duty cycle: -100% to +100%, Mode 2 only)
- **ROS 2 units (Command):** `-max_effort` to `+max_effort` (default: -1.0 to +1.0)
- **Command Conversion:** `pwm = effort × 1000` (where effort is already limited by max_effort)
- **Note:** These are unitless values representing duty cycle (command) and load percentage (state). Negative values = reverse direction, positive = forward direction.
- **Note:** max_effort is a safety limiter that restricts the command range, not a scaling factor
- **Note:** PWM mode (Mode 2) is currently untested. The effort/PWM conversions may need sign inversion to properly match REP-103 guidelines.

### Acceleration Conversion

- **Motor units:** 0-254 (protocol constant, unitless)
- **ROS 2 units:** 0-254 (passed directly, no conversion)
- **Motor interpretation:** Each unit = 100 steps/s² of acceleration
- **Availability:** Command interface for Modes 0 and 1 only (not applicable to Mode 2)
- **Note:** Acceleration commands are clamped to the 0-254 range. Higher values produce faster acceleration ramping. Setting to 0 disables acceleration limiting (maximum acceleration).

### Other State Conversions
- **Voltage:** `volts = raw × 0.1` (raw 100 = 10.0V)
- **Current:** `amperes = raw × 0.0065` (raw 100 = 0.65A)
- **Temperature:** Direct celsius value

---

## ROS 2 Controller Compatibility

This hardware interface is compatible with any ros2_control controller that uses the standard command and state interfaces. Below are common examples (non-exhaustive list):

| Controller | Package | Use Case | Compatible Modes |
| --- | --- | --- | --- |
| `JointTrajectoryController` | joint_trajectory_controller | Arm manipulation, precise positioning | Mode 0 |
| `JointGroupVelocityController` | velocity_controllers | Wheels, continuous motion | Mode 1 |
| `JointGroupEffortController` | effort_controllers | Force control, grippers | Mode 2 |
| `DiffDriveController` | diff_drive_controller | Differential drive robots | Mode 1 |
| `MecanumDriveController` | mecanum_drive_controller | Mecanum wheel robots | Mode 1 |
| `OmniDriveController` | admittance_controller | Omni-directional robots | Mode 1 |
| `ForwardCommandController` | forward_command_controller | Direct control, testing | All modes |

**Lyrical:** the `velocity_controllers` and `effort_controllers` packages are not used on Lyrical; use `ForwardCommandController` for Modes 1 and 2 there (see the `*_lyrical.yaml` configs).

**Note:** This interface is also compatible with custom controllers that follow the ros2_control standards.

**Controller Configuration Requirements:**
- All controllers require `joint_state_broadcaster` to be running
- Position controllers (Mode 0) need `position` and `velocity` command interfaces
- Velocity controllers (Mode 1) need `velocity` command interface
- Effort controllers (Mode 2) need `effort` command interface

---

## Example Configurations

### Single Motor (Velocity Mode)

See [config/single_motor_velocity.urdf.xacro](../config/single_motor_velocity.urdf.xacro):
- One motor in velocity mode
- Disabled SyncWrite (single motor)
- Configurable motor ID via launch argument

### Single Motor (Position Mode)

See [config/single_motor_position.urdf.xacro](../config/single_motor_position.urdf.xacro):
- One motor in position (servo) mode
- Disabled SyncWrite (single motor)
- Configurable motor ID via launch argument
- Position limited to 0–2π radians

### Mixed Mode (Multi-Motor)

See [config/mixed_mode.urdf.xacro](../config/mixed_mode.urdf.xacro):
- Six motors in three modes (two per mode)
- Enabled SyncWrite for coordination
- Demonstrates position, velocity, and effort control

---

### HLS and Mixed Series

`single_hls_motor_{position,velocity,current,pwm}.launch.py` use the controllers of the matching STS single-motor example (current and PWM use the PWM one). `mixed_series.launch.py` runs one STS and one HLS servo under one trajectory controller. See [HLS servos](../README.md#hls-servos).

---

## Troubleshooting

| Issue | Possible Causes | Solutions |
| --- | --- | --- |
| **Motors not responding** | Serial port permissions; wrong motor ID; baud rate mismatch; communication wiring | `sudo chmod 666 /dev/ttyACM0`; verify motor IDs with vendor tools; check `baud_rate` matches motor config; test with `enable_mock_mode: true` |
| **Position drift/jumps** | Incorrect position limits; position wrapping at 2π; encoder issues | Verify `min_position`/`max_position` range; check position limits match mechanism; monitor raw encoder values |
| **Communication errors** | Controller update rate too high; too many motors on bus; cable quality issues | Decrease controller `update_rate`; enable `use_sync_write: true`; reduce number of state interfaces; test with single motor first |
| **SyncWrite silently sends nothing** | Motor count on one bus exceeds SyncWrite's packet-length ceiling (255 bytes → 31 motors at 7 bytes/motor) | Split motors across multiple `serial_port`s/controllers, or disable `use_sync_write` for that group |
| **Emergency stop stuck** | Emergency stop not released; hardware error state | Call `/emergency_stop` service with `data: false`; restart controller_manager; check motor error states |
| **Consecutive errors** | Loose connections; power supply issues; motor firmware errors | Check serial cable connections; verify motor power supply (6-12V); monitor error recovery attempts — the log line now names the fault (e.g. `overheat error`, `voltage error`, `overload error`) instead of a raw error code, decoded via `conversions::decode_servo_error()` |

---

## Testing

The package ships with a comprehensive test suite covering unit conversion math, mock-mode hardware interface behavior, and end-to-end integration with `controller_manager`. All tests run without physical hardware — either as pure C++ unit tests with no ROS dependency, or as launch tests that use mock mode.

### Test Architecture

```
test/
├── test_conversions.cpp              # Pure unit tests — zero ROS dependency
├── test_hardware_interface.cpp       # Mock-mode hardware interface tests
├── test_single_motor_velocity.launch.py  # Integration: single motor (velocity mode)
├── test_single_motor_position.launch.py  # Integration: single motor (position mode)
├── test_mixed_mode.launch.py             # Integration: six motors in mixed modes
└── test_motor_diagnostics.launch.py      # Integration: motor diagnostics node
```

**Separation of concerns:**

- **C++ unit tests** (`ament_add_gtest`) are compiled and run as standalone executables, without `controller_manager`. `test_conversions.cpp` is pure logic with no ROS dependency; `test_hardware_interface.cpp` drives `FeetechHardwareInterface` directly in mock mode (lifecycle, services, read/write) with a small client node.
- **Launch tests** (`add_launch_test`) spin up the real `controller_manager` node in mock mode and validate the live system against expected ROS 2 topic and service behavior.

---

### Unit Tests: `test_conversions.cpp`

**7 tests** (one per group of related functions) covering all unit conversion functions in isolation.

**What is tested:**
- `steps_to_radians` and `radians_to_steps` — forward and inverse conversions, boundary values (0, full-range), mid-range linearity
- `steps_to_rad_per_sec` and `rad_per_sec_to_steps` — velocity conversions, sign correctness under REP-103 direction inversion
- `raw_load_to_effort` — load normalization from ±1000 protocol units to ±1.0
- `raw_voltage_to_volts`, `raw_current_to_amperes`, `raw_temperature_to_celsius` — sensor state conversions
- `clamp_velocity_steps`, `clamp_acceleration`, `clamp_effort` — limit enforcement edge cases
- `decode_servo_error` — status-byte-to-fault-string decoding: zero byte → `OK`, each documented
  bit individually and combined, and undocumented bits surfaced as `unknown bits 0xNN`
- Rounding and floating-point precision across all conversions

**Key design:** No ROS headers are included. Tests compile and run with a plain C++ test binary, so they are fast, deterministic, and require no ROS 2 environment.

---

### Unit Tests: `test_hardware_interface.cpp`

**52 tests** exercising the full `FeetechHardwareInterface` in mock mode, covering every branch of the lifecycle. Related checks share one test, for example one test per group of parameters in the table below.

**Parameter validation (`on_init`):**

| Test Group | What Is Covered |
|---|---|
| `serial_port` | Missing parameter → `RETURN_ERROR` |
| `baud_rate` | Missing, non-integer strings → `RETURN_ERROR` |
| `communication_timeout_ms` | Missing, non-integer strings, out-of-range → `RETURN_ERROR` |
| `max_velocity_steps` (per joint) | Missing (defaults to 3400), non-positive, non-integer strings → `RETURN_ERROR` |
| `proportional_acc_max` | Non-integer strings, out-of-range [0–254] → `RETURN_ERROR` |
| `proportional_acc_deadband` | Non-number strings, negative values → `RETURN_ERROR` |
| `proportional_vel_max` | Non-integer strings, negative, or exceeding the smallest per-joint `max_velocity_steps` among servo-mode joints → `RETURN_ERROR` |
| `proportional_vel_deadband` | Non-number strings, negative values → `RETURN_ERROR` |
| `motor_id` | Missing per joint, out-of-range (0, 254, 255) → `RETURN_ERROR`; duplicate IDs → `RETURN_ERROR` |
| `operating_mode` | Values 0, 1, 2 (valid); invalid values (non-integer or out of range) → `RETURN_ERROR`; missing parameter → defaults to velocity (1) |
| Position limits | `min_position`, `max_position` non-number strings → `RETURN_ERROR` |
| Velocity limits | `max_velocity` non-number strings → `RETURN_ERROR` |
| Effort limits | `max_effort` non-number strings → `RETURN_ERROR` |
| `p_coefficient` / `d_coefficient` / `i_coefficient` | Out-of-range [0–255], non-integer strings → `RETURN_ERROR`; `d_coefficient` ignored (not rejected) outside Mode 0; all three ignored (not rejected) in Mode 2 |
| `protection_current` | Out-of-range [0–65535], non-integer strings → `RETURN_ERROR` |
| `overload_torque` / `return_delay` | Out-of-range [0–254], non-integer strings → `RETURN_ERROR` |
| `deadband` | Out-of-range [0–255], non-integer strings → `RETURN_ERROR`; ignored (not rejected) outside Mode 0 |
| Readonly joints | Joint with zero `<command_interface>` entries → `RETURN_SUCCESS`; exports state interfaces but no command interfaces; excluded from write loops |

**Lifecycle transitions:**

All standard `hardware_interface::SystemInterface` lifecycle transitions are exercised with valid mock-mode configuration:

```
on_init → on_configure → on_activate → on_deactivate
                      ↘ on_shutdown  ↗ on_cleanup → on_error
```

Each transition is asserted to return `CallbackReturn::SUCCESS`. The `reset_states_on_activate = false` path is tested separately (states persist across deactivate/reactivate cycles). The real-hardware part of `hold_position_on_activate` (per-motor `ReadPos` with retries, `ERROR` on failure) needs a serial device and is not covered by the mock-mode tests.

**Read/Write behavior (mock mode):**

| Scenario | What Is Verified |
|---|---|
| Velocity mode read | Position integrates from velocity command; `is_moving` set correctly |
| Position mode (servo) read | Position steps toward target per cycle; snaps to target when within one step |
| Position mode negative error | Correct direction of step when current > target |
| PWM mode read | Effort command scaled to velocity (×10.0 rad/s) and integrated |
| `reset_states_on_activate = false` | Position state preserved after reactivation |
| `hold_position_on_activate = true` | Position command is seeded from the joint's state on re-activation, replacing a stale command; independent of `reset_states_on_activate` |
| `hold_position_on_activate` unset / `false` | Position command is left untouched on activation |
| `hold_position_on_activate = true`, velocity joint | Velocity command is not affected |
| Multi-joint | Two joints in different modes updated independently |
| Write cycle | Command interfaces written without errors in all modes |

**Emergency stop (mock mode):**

- Activating emergency stop clears all command interfaces to zero
- Releasing emergency stop restores normal write behavior
- Service callback is invoked directly without a live ROS node (tests the internal callback function)

**One-key calibration (mock mode):**

- `/one_key_calibration` is created unconditionally — calibration is mode-agnostic, so no joint configuration can prevent it
- Requests for any operating mode are accepted, including explicitly-addressed Mode 1/2 motor IDs (unlike the real-hardware path's torque/verification steps, there's no servo to query, so those are skipped)
- Unknown `motor_id` in the request is still rejected — validation runs before the mock/real branch
- Acceptance queues the request for `write()`, which simulates the servo's `CalibrationOfs` command: the joint's position state is set to the encoder midpoint (raw step 2048, converted through `position_center_`) without moving — this is the only test coverage of the calibration *execution* path, since real-hardware execution needs physical hardware (see the caveat at the top of `README.md`)

---

### Integration Tests: `test_single_motor_velocity.launch.py`

Spins up the `single_motor_velocity` example launch configuration in mock mode and validates:

| Test | What Is Checked |
|---|---|
| `test_joint_states_published` | `/joint_states` topic publishes `sensor_msgs/JointState` messages |
| `test_joint_state_has_wheel_joint` | `/joint_states` message contains `wheel_joint` in the name list |
| `test_controller_manager_available` | `/controller_manager/list_controllers` service is reachable |
| `test_velocity_controller_active` | `velocity_controller` reaches `active` state (polled up to 30 s) |
| `test_emergency_stop_service_available` | `/emergency_stop` service is reachable |
| `test_emergency_stop_introspection_topic` | `/emergency_stop/_service_event` topic receives a `std_srvs/srv/SetBool_Event` after a service call |

**Notable implementation details:**

- `test_velocity_controller_active` uses a **polling loop** (100 ms intervals, 30 s deadline) rather than a fixed sleep, making it robust to system load variation.
- `test_emergency_stop_introspection_topic` triggers a service call to generate an introspection event, then waits for the `/_service_event` topic to respond. Introspection events are published with a per-service message type (`<Service>_Event`, here `SetBool_Event`); there is no generic `ServiceEvent` message. The test releases the emergency stop afterwards so it cannot affect later tests.

---

### Integration Tests: `test_single_motor_position.launch.py`

Spins up the `single_motor_position` example launch configuration in mock mode and validates:

| Test | What Is Checked |
|---|---|
| `test_joint_states_published` | `/joint_states` topic publishes `sensor_msgs/JointState` messages |
| `test_joint_state_has_arm_joint` | `/joint_states` message contains `arm_joint` in the name list |
| `test_controller_manager_available` | `/controller_manager/list_controllers` service is reachable |
| `test_arm_controller_active` | `arm_controller` reaches `active` state (polled up to 30 s) |
| `test_emergency_stop_service_available` | `/emergency_stop` service is reachable |

**Notable implementation details:**

- `test_arm_controller_active` uses the same **polling loop** pattern (100 ms intervals, 30 s deadline) as the velocity test, since `JointTrajectoryController` may take slightly longer to activate than a simple group controller.

---

### Integration Tests: `test_mixed_mode.launch.py`

Spins up the `mixed_mode` example in mock mode (six motors: two position, two velocity, two PWM) and validates:

| Test | What Is Checked |
|---|---|
| `test_joint_states_published` | `/joint_states` publishes `sensor_msgs/JointState` messages |
| `test_all_joints_present` | `/joint_states` contains all six joints (`arm_joint_1/2`, `wheel_joint_1/2`, `gripper_joint_1/2`) |
| `test_all_three_controllers_active` | `arm_controller`, `wheel_controller`, and `gripper_controller` all reach `active` state |
| `test_joint_state_broadcaster_active` | `joint_state_broadcaster` is `active` |
| `test_emergency_stop_service_available` | `/emergency_stop` service is reachable in mixed-mode configuration |
| `test_state_interfaces_published` | `/state_interfaces_broadcaster/values` publishes `control_msgs/Float64Values` messages |

---

### Integration Tests: `test_motor_diagnostics.launch.py`

Spins up the `motor_diagnostics` and `single_motor_velocity` launch files together in mock mode and validates:

| Test | What Is Checked |
|---|---|
| `test_diagnostics_published` | `/diagnostics` topic publishes `diagnostic_msgs/DiagnosticArray` messages within 30 s |
| `test_diagnostics_ok_status` | Diagnostics level is `OK` under nominal mock conditions |
| `test_diagnostics_warn_temperature` | Injecting temperature=65°C (above `temp_warn=60`) produces a `WARN` status |
| `test_diagnostics_error_temperature` | Injecting temperature=80°C (above `temp_error=75`) produces an `ERROR` status |
| `test_diagnostics_warn_voltage` | Injecting voltage=5V (below `voltage_min=6`) produces a `WARN` status |
| `test_diagnostics_warn_current` | Injecting current=4A (above `current_max=3`) produces a `WARN` status |

**Notable implementation details:**

- Each fault test subscribes to `/diagnostics` and publishes injected `Float64Values` (plus matching `Keys`) in a loop, spinning concurrently until a matching diagnostic level + keyword is received. This avoids races with the hardware interface's continuous nominal data stream.
- Thresholds used in assertions match those in `config/motor_diagnostics_config.yaml`.
- `test_diagnostics_ok_status` waits specifically for an `OK`-level message rather than trusting the first one that arrives: `motor_diagnostics_node` is stateless (each `/diagnostics` message reflects only the `/state_interfaces_broadcaster/values` message that produced it), but all test methods share one running node stack, and `unittest` runs them in alphabetical order — so a fault-injecting test (e.g. `test_diagnostics_error_temperature`) can still have messages in flight right as this test starts.

---

### HLS Tests

`test_hls_conversions.cpp` covers the HLS packing and unit conversions. The `Hls*` cases in `test_hardware_interface.cpp` cover parameter checks in mock mode. `test_single_hls_motor_position.launch.py`, `test_single_hls_motor_velocity.launch.py` and `test_mixed_series.launch.py` start the matching examples in mock mode.

### Running the Tests

```bash
# Build with test targets
colcon build --packages-select feetech_hardware_interface

# Run all tests
colcon test --packages-select feetech_hardware_interface

# View results (verbose output shows individual test pass/fail)
colcon test-result --verbose

# Run only the C++ unit tests (faster, no ROS nodes)
colcon test --packages-select feetech_hardware_interface \
  --ctest-args -R "test_conversions|test_hardware_interface"

# Run only the launch integration tests
colcon test --packages-select feetech_hardware_interface \
  --ctest-args -R "test_single_motor_velocity|test_single_motor_position|test_mixed_mode|test_motor_diagnostics"
```

**Prerequisites:**
- No hardware required — all tests use mock mode
- Launch tests must not share a ROS domain with another running session: they start their own `controller_manager`, so a live one on the same `ROS_DOMAIN_ID` makes them fail and can disturb that session. Use a free domain, e.g. `env ROS_DOMAIN_ID=87 colcon test ...`; a running Zenoh router is fine.
- `colcon build` must complete successfully before running tests

---

## Additional Resources

- [feetech_hardware_interface README](https://github.com/adityakamath/feetech_hardware_interface/blob/main/README.md)
- [Quick Start guide](quick-start.md)
- [ros2_control documentation](https://control.ros.org/)
- [Feetech STS3215 documentation](https://www.feetechrc.com/2020-05-13_56655.html)
- [Original FTServo_Linux SDK](https://github.com/ftservo/FTServo_Linux)
- [SCServo_Linux SDK](https://github.com/adityakamath/SCServo_Linux) — `feetech_hardware_interface` vendors a trimmed STS/SMS and HLS copy in `include/SCServo_STS`; see the upstream [README](https://github.com/adityakamath/SCServo_Linux/blob/main/README.md) and [docs](https://github.com/adityakamath/SCServo_Linux/tree/main/docs) for the full multi-protocol SDK