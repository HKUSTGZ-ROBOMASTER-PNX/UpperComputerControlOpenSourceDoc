# 06 现有 hardware interface 功能与使用

本章介绍仓库中已经实现的硬件接口和 CAN 设备插件。主入口统一是 `RM_hardware_interface/RM_CanDeviceHardwareInterface`。

## 1. RM_CanDeviceHardwareInterface

插件声明：

```text
core/rm_candevice_hardware_interface/rm_candevice_hardware_interface.xml
```

插件名：

```text
RM_hardware_interface/RM_CanDeviceHardwareInterface
```

常用硬件参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `can_port` | `can0` | SocketCAN 接口名 |
| `read_all_frames` | `false` | `true` 读取全部帧，`false` 读取按 ID 去重后的最新帧 |
| `enable_topic` | `enable` | 订阅 Bool，使能/失能所有设备 |
| `zero_topic` | `zero` | 订阅 Bool，触发设备归零 |
| `debug` | `false` | 发布 CAN 原始帧和循环耗时调试 topic |
| `disable_send_times` | `5` | 失能时重复发送失能帧次数 |
| `disable_send_interval_ms` | 未配置时回退 `10` ms | 失能帧间隔；头文件初值为 `1`，但 `on_init` 未配置分支回退到 `10` |

注意：根 README 中的 `command_frequence` 和旧插件名 `RM_DJIMotorHardwareInterface` 不应作为当前主接口使用。当前代码解析的是上表参数。

## 2. DJI 电机插件

插件名：

```text
RM_hardware_interface/DJIMotor
```

支持型号：`GM6020`、`C610`、`C620`。

典型配置：

```xml
<joint name="fl_joint">
  <param name="type">RM_hardware_interface/DJIMotor</param>
  <param name="can_id">1</param>
  <param name="motor_type">C620</param>
  <param name="reduction_ratio">19.0</param>
  <param name="reverse">false</param>
  <param name="send_peer_times">1</param>
</joint>
```

常用接口：

| 类别 | 接口 |
| --- | --- |
| command | 默认 `effort`；`current_control=true` 时导出 `current` |
| state | `position`、`velocity`、`effort`、`current`、部分型号 `temperature` |

常用可选参数：

| 参数 | 说明 |
| --- | --- |
| `current_control` | `true` 时命令接口从 `effort` 变为 `current` |
| `torque_constant` | 电流/力矩换算系数 |
| `reverse_effort` | 只反转 effort/current 方向 |
| `max_motor_temperature` | 电机温度保护阈值 |
| `velocity_lpf_cutoff_hz` | 速度低通滤波截止频率 |

整机 v3 底盘四个轮电机使用 C620，位于 `chasis_hardware/can0`。

单 DJI 3508 PID demo 位于：

```text
src/RM/RMController/core/test/rm26_single_3508_pid_demo
```

该 demo 的 xacro 只配置一个 `joint_1`，设备插件为 `RM_hardware_interface/DJIMotor`，`motor_type` 为 `C620`，controller 为 `RM_hardware_interface/RMZeroSpeedPositionController`。它适合在接入整车前单独验证 CAN 口、C620 ID、DJI 插件反馈解析和 PID 输出方向。

## 3. DM 电机插件

插件名：

```text
RM_hardware_interface/DMMotor
```

也可在 xacro 中写短名：

```xml
<param name="type">DM</param>
```

关键参数：

| 参数 | 说明 |
| --- | --- |
| `can_id` | 电机 CAN ID |
| `MST_ID` 或 `master_id` | 主机 ID/反馈 ID |
| `control_model` | `MIT`、`V/velocity`、`P/position`、`E/effort` |
| `max_position/min_position` | 位置限幅 |
| `max_velocity/min_velocity` | 速度限幅 |
| `max_torque/min_torque` | 力矩限幅 |
| `max_kp/max_kd` | MIT 模式刚度/阻尼上限 |
| `reverse` | 方向反转 |
| `send_peer_times` | 降频发送 |
| `synchronousbelt_ratio` | 同步带传动比，v3 的 `j0` 配置中实际使用 |
| `velocity_lpf_cutoff_hz` | 速度低通滤波截止频率 |
| `max_motor_temperature` | 电机温度保护阈值 |

接口随控制模式变化：

| 模式 | command interface |
| --- | --- |
| `MIT` | `position_des`、`velocity_des`、`torque_ff`、`kp`、`kd` |
| `V/velocity` | `velocity` |
| `P/position` | `position`、`velocity` |
| `E/effort` | `effort` |

状态接口通常包括：`position`、`velocity`、`effort`、`temperature`、`temperature_rotor`、`error_label`。

整机 v3 中：

- `j0..j4` 为 DM MIT 模式。
- `j5_joint_motor`、`j6_joint_motor`、`end_joint` 为 effort 模式，用于末端差动和夹爪。

## 4. IMU 插件

插件名：

```text
RM_hardware_interface/RM_IMU_G431ICM42688
```

配置为 `<sensor>`。该插件依赖连续帧顺序，测试配置要求 `read_all_frames=true`，否则按 ID 去重可能破坏 `0xC5/0xC6` 这类成对帧处理。

常用参数：

| 参数 | 说明 |
| --- | --- |
| `base_link` | TF 父坐标系 |
| `child_link` | TF 子坐标系 |
| `debug` | 调试输出 |
| `pair_timeout_ms` | 成对帧超时 |

IMU 插件不向 ros2_control 导出 state interface 或 command interface，正式输出是 `base_link -> child_link` TF；`debug=true` 时额外发布四元数等调试 topic。因为它依赖 `0xC5/0xC6` 这类成对帧，实际使用时应让所属硬件组配置 `read_all_frames=true`。

## 5. 超级电容插件

插件名：

```text
RM_hardware_interface/RMSuperCap
```

典型配置：

```xml
<sensor name="power_sensor">
  <param name="type">RM_hardware_interface/RMSuperCap</param>
  <param name="can_id">0xB4</param>
  <param name="send_can_id">0xC5</param>
  <param name="power_limit">45</param>
  <param name="debug">true</param>
</sensor>
```

状态接口：`cap_state`、`cap_voltage`、`input_power`、`cap_power`。

代码实际导出的 command interface 只有 `fly_extra`、`battery_consumption`；`power_limit` 是参数，不是 command interface。`can_id` 与 `send_can_id` 必填，`power_limit` 未配置时源码默认 `50.0`。README 中部分 command interface 描述和代码不完全一致，使用时以源码为准。

## 6. 整机 v3 硬件配置

关键文件：

```text
src/RM/RMController/core/test/rm26_version3_engineering_model_moveit/config/rm26_version3_engineering_model.ros2_control.xacro
```

硬件组：

| ros2_control name | CAN 口 | 设备 |
| --- | --- | --- |
| `chasis_hardware` | `can0` | `fl/fr/rl/rr_joint` C620，`power_sensor` 超级电容 |
| `supporter_hardware` | `can1` | `image_pitch_motor` C610 |
| `j0j3_hardware` | `can2` | `j0..j3` DM MIT |
| `j4j6end_hardware` | `can3` | `j4` DM MIT，`j5/j6/end` DM effort |

## 7. 调试 topic

`debug=true` 时硬件接口发布：

- `~/read_can_frame`
- `~/write_can_frame`
- `~/read_time_interval`
- `~/write_time_interval`
- `~/read_time_use`
- `~/write_time_use`

这些 topic 适合定位 CAN 口是否有反馈、控制循环是否抖动、写帧是否异常。

## 8. 已知风险

- `RMHardwearInterface` 拼写保留源码现状。
- 个别 README 和代码不一致，报告中以源码为准。
- IMU 这类需要完整帧序列的设备不能使用默认去重读取模式。
