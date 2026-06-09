# 01 整体框架介绍

RM26 工程机器人上位机控制框架可以分为四层：通信桥接层、ros2_control 硬件层、ros2_control 控制器层、裁判系统/图传应用层。四层通过 ROS 2 topic/service/action、ros2_control command/state interface、SocketCAN CAN 口连接在一起。

## 1. 总体数据方向

```text
裁判系统/图传串口
        |
        v
rm_manager -> rm_message typed topics -> remote_controller / UI / 应用节点
                                               |
                                               v
                                      /mcknum_controller/reference_unstamped
                                      /enable_chasis / /enable_arm
                                               |
                                               v
controller_manager + ros2_control_node <---- ros2_control controllers
        |
        v
RM_CanDeviceHardwareInterface
        |
        v
SocketCAN can0..canN
        |
        +--> ecat2can/vcan/EtherCAT-CAN 从站 --> 物理 CAN
        +--> Sland CAN/slcan/原生 SocketCAN USB2CAN --> 物理 CAN
```

## 2. 包之间的依赖关系

### HardwareInterface 侧

`RMHardwearInterface-20260609-opensource` 的核心包是 `rm_candevice_hardware_interface`。它依赖：

- `hardware_interface`：实现 ros2_control `SystemInterface`。
- `pluginlib`：加载硬件插件和 CAN 设备插件。
- `candriver`：封装 Linux SocketCAN raw socket。
- `rm_hardware_interface`：定义 `RawCan`、`MotorState`、`MotorCommand` 等调试消息。
- `synchronousbelt`、`turncounter`：用于电机位置/传动换算。

主硬件插件是：

```xml
<plugin>RM_hardware_interface/RM_CanDeviceHardwareInterface</plugin>
```

它不是单一电机硬件接口，而是一个聚合式 `SystemInterface`：在 `<ros2_control>` 中读取多个 `<joint>`、`<sensor>` 或 `<gpio>`，再根据每个组件的 `type` 参数加载具体 `CANDeviceInterface` 插件。

### Controller 侧

`RMController-20260609-opensource` 包含三类内容：

- ros2_control 控制器插件：如 `RMMitController`、`RMChasisPowerController`、`RMSpeedEffortController`、`RMHalfDifferentialEffortController`、`rm_joint_trajectory_controller/JointTrajectoryController`。
- 应用节点：如 `rm_custom_controller`、`rm26_energy_unit_pap`、`rm_arm_pose_sender`、`arm_trajectory_record_replay`。
- 模型与整机 launch：当前整机控制主入口是 `core/test/rm26_version3_engineering_model_moveit/launch/control.launch.py`。

多数自研控制器继承 `controller_interface::ChainableControllerInterface`，通过导出的 reference interface 串联。典型底盘链路是：

```text
mecanum_drive_controller
  -> chasis_pid_controller/RMSpeedEffortController
  -> chasis_power_controller/RMChasisPowerController
  -> fl_joint/fr_joint/rl_joint/rr_joint effort
```

典型机械臂链路是：

```text
trajectory/action/topic input
  -> arm_control_group_controller/rm_joint_trajectory_controller
  -> rm_mit_controller reference interfaces
  -> DM MIT or effort command interfaces
```

### RMManager 侧

`RMManager-20260609-opensource` 负责与 RoboMaster 裁判系统和图传链路通信。它不直接驱动 `controller_manager`，而是把裁判/图传数据发布成 ROS topic，再由 `remote_controller` 和应用节点转换为控制器输入或硬件使能 topic：

- `rm_manager`：串口读取、帧解析、CRC 校验、typed topic 发布。
- `rm_message`：裁判系统、图传、自定义控制器、UI 相关 msg/srv 定义。
- `remote_controller`：把 `/rm_manager/remote_control` 映射为底盘速度、按钮 topic、使能 topic。
- `rm_ui` 与 `rm26_ui_hub`：把上层 UI 绘制请求打包为 `SendMessage`，由 `rm_manager` 发向裁判系统或图传链路。

### ecat2can 侧

`ecat_interface-main` 中 `rm_ecat2can` 负责 EtherCAT 与 SocketCAN 的桥接。主机侧通常创建 `vcan` 口 `can0..can7`，ros2_control 的硬件接口写这些 `canX`，`rm_ecat2can` 再把 CAN 帧通过 EtherCAT PDO 转到物理 CAN 从站。

如果暂时没有 EtherCAT-CAN 从站，可用 Sland CAN 或其他 USB2CAN 设备生成 SocketCAN 接口，直接把 `can_port` 指向该接口。

## 3. 控制周期

`control.launch.py` 启动 `controller_manager/ros2_control_node`，参数 `update_rate: 1000`。每个控制周期的基本顺序是：

1. `controller_manager` 调用硬件 `read()`，从 SocketCAN 获取设备反馈。
2. controller 读取 state interface，计算 command/reference。
3. 链式 controller 在 reference interface 和真实 command interface 之间传递命令。
4. 硬件 `write()` 汇总每个 CAN 设备插件输出的 `can_frame`，经 SocketCAN 发出。

## 4. 关键约束

- ROS 2 Jazzy 官方目标系统是 Ubuntu 24.04 Noble；不要按 Humble/Ubuntu 22.04 写部署文档。
- `<ros2_control>` 中声明的 joint 必须在 URDF 中存在，否则 ros2_control 资源管理会失败。
- `controller_manager` 的 controller 类型字段必须使用插件 XML 中的 `class name`。
- 链式 controller 要按 ros2_control Jazzy 的 `ChainableControllerInterface` 写法实现，不能重写 final 的 `update()`。
- CAN 层底层统一是 Linux SocketCAN；vcan、slcan、原生 USB2CAN、ecat2can 只是不同的 SocketCAN 接口来源。
