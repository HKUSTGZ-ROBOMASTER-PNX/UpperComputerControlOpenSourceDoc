# rm_rack_pinions_onefixed_controller

`rm_rack_pinions_onefixed_controller` is a `ros2_control` chainable controller for a single-motor rack-pinion lifting mechanism where one rack side is fixed and the motor body moves together with the other rack side.

本文档统一使用两类量：

- `motor-side raw *`：硬件接口上的原始电机侧量
- `pinion-domain converted effort`：按 `e_pinion = e_motor / (2 * r)` 换算到滑动 pinion 域的控制量

## Mechanism Model

The controller converts motor-side states to pinion-side states with:

- `s_motor_linear = r * theta_motor_unwrapped`
- `s_pinion = zero_pinion_position + 2 * r * theta_motor_unwrapped`
- `v_pinion = 2 * r * omega_motor`
- `e_pinion = e_motor / (2 * r)`

And converts the final pinion-domain converted command back to the motor command with:

- `e_motor_command = e_pinion_command * 2 * r`

## Required Hardware Interfaces

Command interface:

- `motor/effort`

State interfaces:

- `motor/position`
- `motor/velocity`
- `motor/effort`

## Exported Interfaces

State interfaces:

- `<controller_name>/<pinion_name>/position`
- `<controller_name>/<pinion_name>/velocity`
- `<controller_name>/<pinion_name>/effort`

Reference interface:

- `<controller_name>/<pinion_name>/effort`

Chainable mode consumes only this exported pinion-domain converted effort reference.

## Command And State Topics

Command topics:

- non-chainable only:
  - `~/rise` (`std_msgs/msg/Bool`)
  - `~/down` (`std_msgs/msg/Bool`)
- available in both chainable and non-chainable mode:
  - `~/zero` (`std_msgs/msg/Bool`)
  - `~/force_zero` (`std_msgs/msg/Bool`)

Trigger semantics:

- `~/rise` and `~/down` are edge-triggered on `false -> true`
- `~/zero` and `~/force_zero` trigger on every received `true`

State topics:

- `~/is_zero` (`std_msgs/msg/Int8`)
- `~/state` (`std_msgs/msg/Int8`)

Enum mappings:

- `RackZeroState`
  - `-1`: `ZERO_FAILED`
  - `0`: `ZEROING`
  - `1`: `ZEROED`
  - `2`: `UNZEROED`
- `MotionMode`
  - `0`: `STOPPED`
  - `1`: `HOLDING`
  - `2`: `RISING`
  - `3`: `DOWNING`
  - `4`: `DIRECT_EFFORT`
  - `5`: `ZEROING`
  - `6`: `ERROR`

`~/is_zero` is published every control cycle. `~/state` is published only when the normal control path completes successfully.

## Runtime Tuning Topics

All runtime tuning topics use `std_msgs/msg/Float32`. They are created only when the controller is configured with `chainable=false`; switching chained mode at runtime does not rebuild subscribers. Non-finite values are ignored.

Topic-to-parameter mapping:

- `<controller>/<pinion>/kp` -> `speed_pid_kp`
- `<controller>/<pinion>/ki` -> `speed_pid_ki`
- `<controller>/<pinion>/kd` -> `speed_pid_kd`
- `<controller>/<pinion>/dead_band` -> `speed_pid_dead_band`
- `<controller>/<pinion>/integral_limit` -> `speed_pid_integral_limit`
- `<controller>/<pinion>/max_output` -> `speed_pid_max_output`
- `<controller>/<pinion>/derivative_on_measurement` -> `speed_pid_derivative_on_measurement`
- `<controller>/<pinion>/friction_co` -> `friction_co`
- `<controller>/<pinion>/static_friction` -> `static_friction`
- `<controller>/<pinion>/gravity_ff` -> `gravity_pinion_effort_ff`
- `<controller>/<pinion>/support_ff` -> `support_pinion_effort_ff`

Runtime constraints:

- negative `dead_band`, `integral_limit`, and `max_output` samples are ignored
- `derivative_on_measurement` treats any nonzero `Float32` sample as `true`

## Non-Chainable Behavior

### Zeroing

Before `ZEROED`, motion commands are ignored.

Normal zeroing:

- writes `zeroing_motor_effort` directly to the motor-side raw effort command path
- checks zero stability using:
  - `abs(current_motor_position - previous_motor_position) < zero_position_tolerance`
  - `abs(motor_state_effort - finalized_zeroing_motor_command) < zero_effort_threshold`
- requires `zero_stable_count` consecutive stable control cycles
- fails if elapsed zeroing time exceeds `zero_timeout`

Force zero:

- resets the unwrap counter immediately
- sets current pinion position to `zero_pinion_position`

### Raise

`raise` uses two stages:

1. `RISING_PID`
   - output:
     - `pid_output`
     - `+ friction_ff`
     - `+ gravity_ff`
   - `friction_ff = friction_co * pinion_state_velocity + static_friction * sign(target_pinion_velocity)`
   - `rise_timeout > 0` enables a timeout in seconds; timeout switches immediately to `HOLDING`
   - motor-disable detection is active
2. `HOLDING`
   - output:
     - `holding_pinion_effort`
     - `+ gravity_ff`

`RISING_PID` also switches automatically to `HOLDING` after `rise_to_holding_frames` control cycles.

### Down

`down` uses three stages:

1. `DOWN_PID`
   - output:
     - `pid_output`
     - `+ friction_ff`
     - `+ gravity_ff`
   - low-speed blockage is accumulated when `abs(pinion_state_velocity) < down_block_velocity_tolerance`
   - after `down_block_detect_frames` consecutive low-speed cycles, switches to `DOWN_SUPPORT_PID`
2. `DOWN_SUPPORT_PID`
   - output:
     - `pid_output`
     - `+ friction_ff`
     - `+ gravity_ff`
     - `+ support_ff`
   - uses the same low-speed blockage logic
   - after another `down_block_detect_frames` consecutive low-speed cycles, switches to `DOWN_SUPPORT_HOLD`
3. `DOWN_SUPPORT_HOLD`
   - output:
     - `gravity_ff`
     - `+ support_ff`

`down_timeout > 0` enables a timeout in seconds. Timing starts when entering `DOWN_PID` and continues through `DOWN_SUPPORT_PID` without resetting. `DOWN_SUPPORT_HOLD` does not use `down_timeout`. Timeout switches immediately to `HOLDING`.

### Motor Disable Detection

Motor-disable detection is active in:

- `RISING_PID`
- `DOWN_PID`
- `DOWN_SUPPORT_PID`
- `DOWN_SUPPORT_HOLD`

The controller stores the previous cycle's finalized command:

- `pre_pinion_command_effort`
- `pre_motor_command_effort`

Disable is confirmed when:

- previous finalized motor command is nonzero, and
- `abs(pre_motor_command_effort - motor_state_effort) > zero_effort_threshold`
- for `disable_detect_frames` consecutive control cycles

On detection, the controller immediately switches to `HOLDING`.

### Finalization Order

For normal zeroed control cycles, command post-processing is centralized and runs in this order:

1. pinion clamp using `max_abs_pinion_effort`
2. travel-limit rewrite
3. pinion-to-motor conversion
4. motor clamp using `max_abs_motor_effort`

For active zeroing, only motor-side saturation is applied.

Travel safety, when enabled, restricts valid pinion motion to:

- `[zero_pinion_position, zero_pinion_position + max_pinion_travel]`

If travel-limit rewriting happens:

- in chainable mode, the controller falls back to `0.0`
- in non-chainable mode, the controller falls back to `holding_pinion_effort + gravity_ff`

It does not keep `support_ff` or `friction_ff` in the safety fallback.

## Debug Topics

When `debug_mode=true`, the controller publishes these topics under `~/debug/*`.

All numeric debug topics use `std_msgs/msg/Float32` except where noted.

- `motion_mode` (`std_msgs/msg/Int8`)
  - publishes `MotionMode` numeric values
- `pinion_command_effort`
  - final pinion-domain converted command after pinion saturation, travel-limit rewrite, motor conversion, and motor-side saturation back-propagation
- `motor_command_effort`
  - final motor-side raw effort command after pinion->motor conversion and motor saturation
- `motor_expand_position`
  - unwrapped motor-side position
- `motor_linear_position`
  - `pinion_radius * motor_expand_position`
- `pinion_position`
  - final exported pinion position in meters
- `pinion_velocity`
  - final exported pinion velocity in m/s
- `pinion_effort`
  - measured pinion-domain converted effort derived from `motor_state_effort / (2 * r)`
- `limit_blocked` (`std_msgs/msg/Bool`)
  - `true` only when travel safety rewrote the command
- `target_pinion_velocity`
  - active PID target in m/s; `0` outside PID motion stages
- `friction_ff`
  - active friction feedforward term; `0` outside PID motion stages
- `friction_viscous_term`
  - `friction_co * pinion_state_velocity`; `0` outside PID motion stages
- `friction_static_term`
  - `static_friction * sign(target_pinion_velocity)`; `0` outside PID motion stages
- `gravity_ff`
  - active gravity feedforward term; `0` when not used in the current control path
- `support_ff`
  - active support feedforward term; `0` outside support stages
- `down_stage` (`std_msgs/msg/Int8`)
  - `0`: inactive / reset
  - `1`: `DOWN_PID`
  - `2`: `DOWN_SUPPORT_PID`
  - `3`: `DOWN_SUPPORT_HOLD`
- `down_block_counter` (`std_msgs/msg/Int32`)
  - current consecutive low-speed counter
- `pid/error`
  - velocity PID error in m/s
- `pid/p_term`
  - P contribution in pinion-domain converted effort
- `pid/i_term`
  - I contribution in pinion-domain converted effort
- `pid/d_term`
  - D contribution in pinion-domain converted effort
- `pid/output`
  - final PID correction only; does not include `friction_ff`, `gravity_ff`, or `support_ff`
- `pid/integral_state`
  - internal integral state before multiplying by `ki`

When the normal control path completes and debug publishing runs, inactive feature terms publish `0` unless otherwise stated. If the control cycle returns before `should_publish_on_exit` is set, no new debug sample is published for that cycle.

## Key Parameters

See [src/rm_rack_pinions_onefixed_controller.yaml](/home/pnx/code/RMController/core/rm_rack_pinions_onefixed_controller/src/rm_rack_pinions_onefixed_controller.yaml) for the full list.

The main behavior-shaping parameters are:

- geometry and conversion:
  - `pinion_radius`
  - `maximum_rotational_range`
  - `zero_pinion_position`
  - `max_pinion_travel`
- zeroing:
  - `zeroing_motor_effort`
  - `zero_timeout`
  - `zero_position_tolerance`
  - `zero_effort_threshold`
  - `zero_stable_count`
- motion/session control:
  - `rise_to_holding_frames`
  - `rise_target_pinion_velocity`
  - `down_target_pinion_velocity`
  - `rise_timeout`
  - `down_timeout`
  - `disable_detect_frames`
- feedforward:
  - `friction_co`
  - `static_friction`
  - `gravity_pinion_effort_ff`
  - `support_pinion_effort_ff`
  - `holding_pinion_effort`
- blockage detection:
  - `down_block_velocity_tolerance`
  - `down_block_detect_frames`
- PID:
  - `speed_pid_kp`
  - `speed_pid_ki`
  - `speed_pid_kd`
  - `speed_pid_dead_band`
  - `speed_pid_integral_limit`
  - `speed_pid_max_output`
  - `speed_pid_derivative_on_measurement`
- saturation/safety:
  - `max_abs_pinion_effort`
  - `max_abs_motor_effort`
  - `disable_travel_safety`

## Example Configuration

```yaml
controller_manager:
  ros__parameters:
    update_rate: 1000

    rack_controller:
      type: RM_hardware_interface/RMRackPinionsOnefixedController

rack_controller:
  ros__parameters:
    motor: motor
    pinion_name: pinion
    chainable: false
    debug_mode: true
    pinion_radius: 0.01
    maximum_rotational_range: 6.283185307179586
    max_pinion_travel: 0.20
    zero_pinion_position: 0.0
    auto_zero_on_start: false
    zeroing_motor_effort: -0.2
    zero_timeout: 5.0
    zero_position_tolerance: 0.001
    zero_effort_threshold: 0.5
    zero_stable_count: 50
    rise_topic: ~/rise
    down_topic: ~/down
    rise_to_holding_frames: 50
    rise_target_pinion_velocity: -0.05
    rise_timeout: 0.0
    down_target_pinion_velocity: 0.05
    down_timeout: 0.0
    disable_detect_frames: 3
    friction_co: 0.0
    static_friction: 0.0
    gravity_pinion_effort_ff: 0.0
    support_pinion_effort_ff: 0.0
    down_block_velocity_tolerance: 0.001
    down_block_detect_frames: 50
    speed_pid_kp: 50.0
    speed_pid_ki: 0.0
    speed_pid_kd: 0.0
    speed_pid_dead_band: 0.0
    speed_pid_integral_limit: 0.0
    speed_pid_max_output: 0.0
    speed_pid_derivative_on_measurement: false
    holding_pinion_effort: 0.0
    max_abs_pinion_effort: 20.0
    max_abs_motor_effort: 1.0
```
