# 审阅记录

本文件记录报告审阅、修订、远程验证和飞书同步结果。

## 初稿来源

- 本地源码快照：`_source/`，由四个 zip 解压得到，已被 `.gitignore` 排除。
- 关键入口：`report/README.md` 到 `report/10_rm_manager_referee_vtm.md`。

## 分章审阅

### 架构/部署/CAN（Descartes）

- 结论：未发现 P0。
- 已处理：`report/02_deploy_build_run.md` 增加重复 `candriver` 包名处理，说明 `COLCON_IGNORE`/overlay 两种构建方式。
- 已处理：补齐 MoveIt、`generate_parameter_library`、`trac_ik_kinematics_plugin`、`python3-vcstool` 等前置依赖提醒，并强调以 rosdep 输出为准。
- 已处理：`report/03_ecat2can_and_sland_can.md` 修正 ecat2can 工作区 source 路径、核心源码路径，并补充 vcan manager 与真实 Sland/SocketCAN 同名冲突风险。
- 已处理：`report/01_overall_architecture.md` 修正 `rm_manager` 数据流，明确它通过 typed topics、`remote_controller` 和应用节点间接影响控制器/硬件使能。

### Hardware/CAN（Pasteur）

- 结论：未发现 P0。
- 已处理：`report/04_write_hardware_interface.md` 增加 Jazzy `hardware_interface::SystemInterface::on_init(info)` 基类调用示例，并调整接口导出表述。
- 已处理：`report/05_can_device_interface_development.md` 将 `target_receive_headers` 改为空白分隔，拆清 `CANDeviceInterface` 纯虚接口和按需导出的 ros2_control 接口。
- 已处理：`report/06_existing_hardware_interface_usage.md` 补充 DJI/DM 可选参数、IMU TF 输出行为和超级电容默认值/command interface 边界。

### Controller/Data Flow（Hubble）

- 结论：未发现 P0。
- 已处理：`report/07_write_controller.md` 补充 `on_set_chained_mode(bool)`，并为已有控制器表增加基类列。
- 已处理：`report/08_control_launch_data_flow.md` 将 v3 底盘实际入口改为 `/mcknum_controller/reference_unstamped`，并记录 `remote_controller` 默认 `TwistStamped` 与 v3 unstamped 配置需要对齐。
- 已处理：`report/08_control_launch_data_flow.md` 与 `report/09_arm_and_chassis_power_features.md` 补全末端差动链路中的 `RMMitController -> effort reference -> RMHalfDifferentialEffortController` 阶段。
- 已处理：补充 `trajectory_sender`、多个 `rm_button_action`、3 个 `rm26_energy_unit_pap` 实例，以及 `auto_up_bench` 当前未加入 `LaunchDescription`。

### RMManager/飞书准备（Avicenna）

- 结论：未发现 P0。
- 已处理：`report/10_rm_manager_referee_vtm.md` 补充 `rm_ui` 的 `sender_id`/`receiver_id` 必填范围和 `sender_topic` 配置要求。
- 已处理：补充 typed topics 带 `/rm_manager/` 前缀、`remote_controller` 通道映射和 `KEYB`/`SHIFT`/`CTRL` 行为。
- 已处理：将官方通信协议引用写为 V1.3.0（2026-03-27，审阅日 2026-06-10 核对），并区分雷达相关裁判 topic 与独立雷达链路。

## 官方资料核对

- ROS 2 Jazzy 安装：Ubuntu 24.04 Noble + Jazzy deb 安装路径。
- ros2_control Jazzy 硬件组件编写：`SystemInterface::on_init(info)`、生命周期回调、Jazzy 接口导出风格。
- ros2_control Jazzy controller 编写：普通 controller 与 `ChainableControllerInterface` 的职责边界。
- RoboMaster 资料中心：通信协议版本以官方资料中心为准，当前报告按 V1.3.0（2026-03-27）提醒读者复核。

## 后续风险

- pnx-m600 验证已完成，详见 `review/remote_verify.md`；实机闭环仍需要真实 CAN、裁判/图传串口和修正绝对轨迹路径后再测。
- 飞书多文件同步已完成，详见 `review/feishu_sync.md`；飞书 docx 导出 Markdown 会规范化表格和相对链接，不能保证字节级一致。
