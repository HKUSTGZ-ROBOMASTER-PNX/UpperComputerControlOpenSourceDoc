# 01 整体框架介绍

RM26 工程机器人上位机控制框架的核心目标是把上层控制算法、硬件设备抽象和底层通信链路解耦。上层 controller 面向 ros2_control 的 `state interface`、`command interface` 和链式 controller 的 `reference interface` 编程，不直接依赖 CAN、EtherCAT、Sland CAN 或某一种 USB2CAN 设备。

当前开源实现中的设备插件主要围绕 CAN 设备展开，并统一通过 Linux SocketCAN 接口名对接底层总线，例如 `can0`、`can1`。但从架构边界看，SocketCAN 只是当前实现的一种通信适配面：ecat2can、Sland CAN、slcan、原生 SocketCAN USB2CAN 都可以作为 `canX` 来源；未来如果接入非 CAN 设备，也应通过新的 hardware interface 或设备插件继续向上暴露相同的 ros2_control 抽象接口。

## 1. 总体数据方向

```text
裁判系统/图传串口
        |
        v
rm_manager -> rm_message typed topics -> remote_controller / UI / 应用节点
                                               |
                                               v
                                      controller reference topics
                                      /enable_chasis / /enable_arm
                                               |
                                               v
controller_manager + ros2_control_node <---- ros2_control controllers
        ^
        | state / command / reference interfaces
        |
        v
RM_CanDeviceHardwareInterface
        |
        v
SocketCAN can0..canN  (当前 CAN 设备接入方式)
        |
        +--> ecat2can/vcan/EtherCAT-CAN 从站 --> 物理 CAN
        +--> Sland CAN/slcan/原生 SocketCAN USB2CAN --> 物理 CAN
```

在 ros2_control 中，`controller_manager` 是运行时装载、配置、激活和调度插件的核心节点。它本身不实现具体机械臂、底盘或电机控制逻辑，也不直接解析某个 CAN 设备协议；这些能力分别由两类插件提供：

- hardware interface 插件：在 `<ros2_control>` 的 `<hardware><plugin>...</plugin></hardware>` 中声明，例如本工程的 `RM_hardware_interface/RM_CanDeviceHardwareInterface`。它负责向 `controller_manager` 暴露 state/command interface，并在 `read()`/`write()` 中把这些接口映射到底层设备通信。
- controller 插件：在 controller YAML 中通过 `type: <plugin_name>` 声明，例如 `rm_joint_trajectory_controller/JointTrajectoryController`、`RM_hardware_interface/RMMitController`、`RM_hardware_interface/RMChasisPowerController`。它们由 `controller_manager` 加载后 claim 对应接口，并在控制周期内读取 state/reference、写出 command/reference。

因此，新增硬件抽象或新增控制器时，核心工作是实现并导出符合 ros2_control/pluginlib 约定的插件，再在 robot description 或 controller YAML 中配置它；通常不需要修改 `controller_manager` 本身。

## 2. 仓库之间的依赖关系

这里的依赖关系按四个开源仓库的边界理解，而不是按每个 `package.xml` 展开包级依赖树。读整车框架时，可以先把四个仓库看成四个职责块：

| 仓库 | 在整车中的角色 | 与其他仓库的连接方式 |
| --- | --- | --- |
| `src/RM/RMController` | 整车 launch、机器人模型、ros2_control controller、机械臂/底盘应用节点 | 通过 `control.launch.py` 组织全系统；在 URDF/xacro 中引用硬件插件；在 controller YAML 中配置控制链；通过 ROS topic/service/action 接收 `RMManager` 提供的裁判/遥控输入 |
| `src/RM/RMHardwearInterface` | ros2_control 硬件抽象与 CAN 设备抽象 | 被 `RMController` 的 `<ros2_control>` 配置加载；向 controller 暴露 state/command interface；向下把这些接口映射到当前 CAN 设备使用的 Linux SocketCAN 口 |
| `src/RM/RMManager` | 裁判系统、图传链路、遥控器、UI 通信 | 被 `RMController` 的整车 launch 拉起；把串口数据转为 ROS topic；接收 UI/自定义消息后写回裁判系统或图传链路 |
| `src/ecat_interface` | EtherCAT-CAN 桥接与 vcan 管理 | 不直接参与 ros2_control 插件加载；它在运行时提供或桥接 `can0..canN` 这类 SocketCAN 接口，供 `RMHardwearInterface` 读写 |

整车主入口在 `RMController` 中：

```text
RMController/control.launch.py
        |
        +--> 启动 controller_manager 和 ros2_control controllers
        +--> 启动 RMManager 仓库中的 rm_manager/remote_controller/UI 相关节点
        +--> 通过 robot_description 加载 RMHardwearInterface 仓库中的硬件插件
```

因此，`RMController` 是运行编排中心，但它不直接碰 CAN 帧；`RMHardwearInterface` 是 ros2_control 与设备通信之间的适配层，但它不关心裁判系统；`RMManager` 提供比赛系统和遥控输入，但不直接拥有硬件资源；`ecat_interface` 位于更底层，只负责让 `can0..canN` 最终连到真实 CAN 总线。

仓库之间最关键的两条运行时边界是：

```text
RMManager
  -- ROS topic/service/action -->
RMController 中的应用节点和 controller 输入

RMController 的 robot_description/controller 配置
  -- pluginlib + ros2_control state/command/reference interface -->
RMHardwearInterface
  -- SocketCAN can0..canN -->
ecat_interface / Sland CAN / 原生 SocketCAN 设备
  -- 物理 CAN -->
DJI/DM 电机等 CAN 设备
```

`ecat_interface` 和 Sland CAN 是同一位置的两种替代路径：整车控制框架只看到 `can_port`，例如 v3 模型中把底盘、云台/辅助机构、机械臂不同 CAN 段分别配置到 `can0`、`can1`、`can2`、`can3`。这些接口可以来自 ecat2can 创建/桥接的 vcan，也可以来自 Sland CAN 这类 USB2CAN 设备注册出的 SocketCAN 口。对于上层 controller 来说，通信链路的变化不应改变它声明和使用的 joint/sensor/gpio interface。

## 3. 控制周期

`control.launch.py` 启动 `controller_manager/ros2_control_node`，参数 `update_rate: 1000`。每个控制周期的基本顺序是：

1. `controller_manager` 调用硬件 `read()`，从 SocketCAN 获取设备反馈。
2. controller 读取 state interface，计算 command/reference。
3. 链式 controller 在 reference interface 和真实 command interface 之间传递命令。
4. 硬件 `write()` 汇总每个 CAN 设备插件输出的 `can_frame`，经 SocketCAN 发出。

## 4. 架构边界与扩展点

- 本报告以 Ubuntu 24.04 Noble + ROS 2 Jazzy 为目标环境。
- 上层 controller 只依赖 ros2_control interface 名称和语义。底层从 ecat2can 换成 Sland CAN，或从 CAN 设备扩展到其他总线设备时，应优先保持 controller 看到的 `position`、`velocity`、`effort`、MIT 扩展接口等不变。
- `<ros2_control>` 中声明的 joint 必须在 URDF 中存在；controller YAML 中引用的接口名必须和 hardware interface 导出的接口一致。
- 当前 `RM_CanDeviceHardwareInterface` 面向 CAN 设备聚合；如果未来接入非 CAN 设备，可以新增 `hardware_interface::SystemInterface`，或者在保持上层接口语义一致的前提下扩展设备插件边界。
- vcan、slcan、原生 USB2CAN、Sland CAN、ecat2can 的区别属于通信接入层。它们的目标都是给硬件层提供可读写的总线接口，而不是让 controller 感知不同通信实现。
