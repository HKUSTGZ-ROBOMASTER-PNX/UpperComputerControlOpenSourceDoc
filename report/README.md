# RM26 工程机器人上位机开源报告

本报告面向 RM26 工程机器人上位机控制框架的二次开发者。读完后应能完成三件事：

- 在 Ubuntu 24.04 + ROS 2 Jazzy 环境中编译并启动现有整机控制框架。
- 理解 CAN 通信接入、Sland CAN、ros2_control hardware/controller、rm_manager 之间的数据流。
- 基于现有框架编写一个简单的 hardware interface、CAN 设备插件或 controller。

## 源码目录

当前仓库已将四个源码快照整理到无发布后缀的目录中：

| 源码目录 | 主要内容 | 报告重点 |
| --- | --- | --- |
| `src/RM/RMHardwearInterface/` | `RM_CanDeviceHardwareInterface`、DJI/DM 电机、SocketCAN 驱动封装 | 硬件接口、CAN 设备开发、现有设备用法 |
| `src/RM/RMController/` | ros2_control 控制器、MoveIt 模型、整机 v3 launch、机械臂与底盘应用节点 | controller 编写、整车数据流、机械臂与底盘功率控制 |
| `src/RM/RMManager/` | 裁判系统/图传串口解析、`rm_message`、UI、遥控器映射 | 裁判系统通信、遥控输入、UI 绘制 |
| `src/ecat_interface/` | 后续 EtherCAT-CAN 硬件适配预留、vcan manager、SocketCAN 工具 | 后续通信桥接硬件适配；当前 demo 可先使用 vcan、Sland CAN 或原生 SocketCAN |

注意：源码中 `RMHardwearInterface`、`chasis`、`rm_speed_effor_controller` 等拼写均为仓库真实名称。报告中保留这些拼写，避免读者按标准英文拼写查找失败。

## 推荐阅读顺序

1. [整体框架介绍](01_overall_architecture.md)
2. [部署、构建与启动](02_deploy_build_run.md)
3. [CAN 通信与 Sland CAN](03_can_and_sland_can.md)
4. [如何编写 hardware interface](04_write_hardware_interface.md)
5. [基于 CANDeviceInterface 开发 CAN 设备](05_can_device_interface_development.md)
6. [现有 hardware interface 功能与使用](06_existing_hardware_interface_usage.md)
7. [如何编写 controller](07_write_controller.md)
8. [整车 control.launch.py 数据流](08_control_launch_data_flow.md)
9. [机械臂控制与底盘功率控制特点](09_arm_and_chassis_power_features.md)
10. [rm_manager、裁判系统与图传](10_rm_manager_referee_vtm.md)
11. [未来展望与致谢](11_future_outlook_and_acknowledgements.md)

## 官方资料

- ROS 2 Jazzy 官方安装文档：<https://docs.ros.org/en/jazzy/Installation.html>
- ros2_control Jazzy 文档：<https://control.ros.org/jazzy/doc/getting_started/getting_started.html>
- ros2_control 硬件组件编写：<https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/writing_new_hardware_component.html>
- ros2_control controller 编写：<https://control.ros.org/jazzy/doc/ros2_controllers/doc/writing_new_controller.html>
- RoboMaster 规则/资料中心：<https://bbs.robomaster.com/wiki/20204847>
