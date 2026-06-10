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
                                      controller reference topics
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

## 2. 仓库之间的依赖关系

这里的依赖关系按四个开源仓库的边界理解，而不是按每个 `package.xml` 展开包级依赖树。读整车框架时，可以先把四个仓库看成四个职责块：

| 仓库 | 在整车中的角色 | 与其他仓库的连接方式 |
| --- | --- | --- |
| `RMController-20260609-opensource` | 整车 launch、机器人模型、ros2_control controller、机械臂/底盘应用节点 | 通过 `control.launch.py` 组织全系统；在 URDF/xacro 中引用硬件插件；在 controller YAML 中配置控制链；通过 ROS topic/service/action 接收 `RMManager` 提供的裁判/遥控输入 |
| `RMHardwearInterface-20260609-opensource` | ros2_control 硬件抽象与 CAN 设备抽象 | 被 `RMController` 的 `<ros2_control>` 配置加载；向 controller 暴露 state/command interface；向下只要求存在 Linux SocketCAN 口 |
| `RMManager-20260609-opensource` | 裁判系统、图传链路、遥控器、UI 通信 | 被 `RMController` 的整车 launch 拉起；把串口数据转为 ROS topic；接收 UI/自定义消息后写回裁判系统或图传链路 |
| `ecat_interface-main` | EtherCAT-CAN 桥接与 vcan 管理 | 不直接参与 ros2_control 插件加载；它在运行时提供或桥接 `can0..canN` 这类 SocketCAN 接口，供 `RMHardwearInterface` 读写 |

整车主入口在 `RMController` 中：

```text
RMController/control.launch.py
        |
        +--> 启动 controller_manager 和 ros2_control controllers
        +--> 启动 RMManager 仓库中的 rm_manager/remote_controller/UI 相关节点
        +--> 通过 robot_description 加载 RMHardwearInterface 仓库中的硬件插件
```

因此，`RMController` 是运行编排中心，但它不直接碰 CAN 帧；`RMHardwearInterface` 是 ros2_control 与 CAN 设备之间的适配层，但它不关心裁判系统；`RMManager` 提供比赛系统和遥控输入，但不直接拥有硬件资源；`ecat_interface-main` 位于更底层，只负责让 `can0..canN` 最终连到真实 CAN 总线。

仓库之间最关键的两条运行时边界是：

```text
RMManager
  -- ROS topic/service/action -->
RMController 中的应用节点和 controller 输入

RMController 的 robot_description/controller 配置
  -- pluginlib + ros2_control interface -->
RMHardwearInterface
  -- SocketCAN can0..canN -->
ecat_interface-main / Sland CAN / 原生 SocketCAN 设备
  -- 物理 CAN -->
电机、IMU、超级电容等 CAN 设备
```

`ecat_interface-main` 和 Sland CAN 是同一位置的两种替代路径：整车控制框架只看到 `can_port`，例如 v3 模型中把底盘、云台/辅助机构、机械臂不同 CAN 段分别配置到 `can0`、`can1`、`can2`、`can3`。这些接口可以来自 ecat2can 创建/桥接的 vcan，也可以来自 Sland CAN 这类 USB2CAN 设备注册出的 SocketCAN 口。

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
