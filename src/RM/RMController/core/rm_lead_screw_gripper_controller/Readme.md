# rm_lead_screw_gripper_controller

丝杆夹爪控制器（纯力矩控制模式），基于 ROS 2 `controller_interface` 开发，用于力矩驱动型丝杆夹爪的开合与保持。

![](./assert/image.png)

## 功能概览
- **自动置零**：输出 `zero_effort`，检测堵转/失能，成功后进入工作态；支持强制置零。
- **张开 / 夹紧**：接收 Bool 命令进入 OPENING / CLOSING，带看门狗超时自动回到 IDLE。
- **保持力矩**：夹紧完成后进入 HOLDING，持续输出 `hold_effort`。
- **外部力矩控制**：在 IDLE 下直接转发 `effort_command` 的力矩值。
- **调试输出**：可选发布电机/夹爪状态及命令的调试话题。

默认正力矩为夹爪收紧方向；`inverted=true` 时读写同时反向。

## 状态机
- **置零状态**：`ZERO_INPROGRESS` → 堵转判定成功转 `ZERO_OK`；失能或超时转 `ZERO_FAIL`；`ZERO_FORCE` 直接重置计数器。
- **夹爪状态**（置零成功后生效）  
  - `OPENING`：持续输出 `open_effort`，位置稳定达到帧数后停并回 IDLE。  
  - `CLOSING`：输出 `close_effort`，位置稳定后转 `HOLDING`。  
  - `HOLDING`：输出 `hold_effort`，新命令才退出。  
  - `IDLE`：等待外部力矩或看门狗超时输出 0。

## 话题接口
**订阅**
- `~ /open` (`std_msgs/Bool`)：true 进入张开态（需持续发送避免超时）。
- `~ /close` (`std_msgs/Bool`)：true 进入夹紧态。
- `~ /effort_command` (`std_msgs/Float64`)：在 IDLE 下直接作为电机力矩。
- `~ /zero` (`std_msgs/Bool`)：true 触发置零流程。
- `~ /force_zero` (`std_msgs/Bool`)：true 直接将当前位置设为零点。

**发布**
- `~ /zero_state` (`std_msgs/Int8`)：-1 失败 / 0 进行中 / 1 成功 / 2 强制置零。
- 调试（`debug_mode=true` 时）：`debug/motor_position`、`debug/motor_velocity`、`debug/motor_effort`、`debug/gripper_position`、`debug/gripper_velocity`、`debug/gripper_effort`、`debug/command`、`debug/motor_command`（均 `std_msgs/Float32`）。

## 关键参数
- `motor_name`：电机名，用于填充接口默认值。  
- `ratio`：丝杆传动比（电机圈数/夹爪旋转单位）。  
- `inverted`：读写方向反转。  
- 力矩：`open_effort`、`close_effort`、`hold_effort`、`max_effort`。  
- 置零：`zero_effort`、`zero_timeout`、`zero_effort_min`、`zero_position`、`auto_zero_on_start`。  
- 堵转判定：`stall_position_tolerance`、`stall_detect_frames`、`zero_position_tolerance`。  
- 看门狗：`time_out`（秒）。  
- 话题名可通过 `open_command_topic` 等覆盖默认的 `~/<name>`。

完整参数定义见 `src/rm_lead_screw_gripper_controller.yaml`（生成参数库）。

## 配置示例（ros2_control）
```yaml
controller_manager:
  ros__parameters:
    update_rate: 1000
    gripper_controller:
      type: RM_hardware_interface/RMLeadScrewGripperController

gripper_controller:
  ros__parameters:
    motor_name: motor
    ratio: 15.0
    open_effort: -0.6
    close_effort: 0.6
    hold_effort: 0.05
    max_effort: 3.0
    zero_effort: -0.6
    zero_timeout: 5.0
    zero_effort_min: 0.1
    stall_position_tolerance: 0.001
    stall_detect_frames: 200
    time_out: 0.1
    debug_mode: true
```

## 快速上手
1) 构建  
```bash
source /opt/ros/<distro>/setup.bash
colcon build --packages-select rm_lead_screw_gripper_controller
source install/local_setup.bash
```
2) 启动示例（含 ros2_control 与示例 URDF）  
```bash
ros2 launch rm_lead_screw_gripper_controller test_launch.py
```
3) 发送命令  
```bash
ros2 topic pub /gripper_controller/open std_msgs/Bool "data: true" -r 10
ros2 topic pub /gripper_controller/close std_msgs/Bool "data: true" -1
ros2 topic pub /gripper_controller/effort_command std_msgs/Float64 "data: 0.5" -r 20
ros2 topic pub /gripper_controller/zero std_msgs/Bool "data: true" -1
ros2 topic pub /gripper_controller/force_zero std_msgs/Bool "data: true" -1
```

## 目录速览
- `include/rm_lead_screw_gripper_controller/...`：控制器类与工具类（圆周计数器等）。
- `src/`：控制循环、回调、参数描述。
- `test/`：示例 URDF、ros2_control 配置、演示 launch。
- `rm_lead_screw_gripper_controller.xml`：pluginlib 插件声明。

## 注意事项
- 力矩输出在 `[-max_effort, max_effort]` 夹紧。  
- 置零失败会输出 0 力矩并停在 `ZERO_FAIL`，需重新触发置零或强制置零。  
- OPENING/CLOSING 需周期性命令或低于 `time_out` 的频率刷新，否则看门狗会回到 IDLE。

## 许可证
BSD-3-Clause（见 `package.xml`）。
