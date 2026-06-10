# 02 部署、构建与启动

本章给出从空 Ubuntu 24.04 + ROS 2 Jazzy 环境部署到启动整机 `control.launch.py` 的流程。实际机器人上建议使用已经配置好实时调度、ROS Jazzy、colcon 和 CAN 工具的工控机或上位机。

## 1. 前置知识

本章默认读者已经有一定 ROS 2 基础，不从节点、话题、服务、action、参数和 launch 的基本概念讲起。阅读本章前，建议至少理解：

- ROS 2 工作区、package、`source install/setup.bash`、`colcon build` 的基本流程。
- ROS graph 中 node、topic、service、action、parameter 的通信逻辑。
- C++ 节点中 callback、executor、callback group 的基本执行模型。
- ROS 2 的 pluginlib 插件机制，包括插件 XML、CMake 导出和运行时按 class name 加载。
- ros2_control 的基本角色：`controller_manager`、hardware component、controller、state interface、command interface、reference interface。

官方学习入口：

| 内容 | 官方文档 |
| --- | --- |
| ROS 2 Jazzy 教程总览 | <https://docs.ros.org/en/jazzy/Tutorials.html> |
| topic 通信 | <https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Topics/Understanding-ROS2-Topics.html> |
| service 通信 | <https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Services/Understanding-ROS2-Services.html> |
| action 通信 | <https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Creating-an-Action.html> |
| pluginlib 插件系统 | <https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Pluginlib.html> |
| executor 与 callback 执行模型 | <https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Executors.html> |
| callback group | <https://docs.ros.org/en/jazzy/How-To-Guides/Using-callback-groups.html> |
| ros2_control Jazzy | <https://control.ros.org/jazzy/index.html> |
| ros2_control controller manager | <https://control.ros.org/jazzy/doc/ros2_control/controller_manager/doc/userdoc.html> |
| ros2_control hardware interface 类型 | <https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/hardware_interface_types_userdoc.html> |

如果上述概念还不熟，建议先完成 ROS 2 官方 beginner tutorials，再回来看本章的部署命令。否则在排查 `controller_manager`、pluginlib 加载失败、topic 类型不匹配、回调未触发等问题时会比较吃力。

## 2. 系统要求

- Ubuntu 24.04 Noble。
- ROS 2 Jazzy。ROS 2 本体按官方 Jazzy 安装流程完成后，再进入本章工作区部署。
- `colcon`、`rosdep`、`vcs`、`unzip`、`git`、`can-utils`、`iproute2`、`usbutils` 等基础工具。
- 可选：实时内核或可用 `SCHED_FIFO` 的权限。`control.launch.py` 为 `ros2_control_node` 配置了 `thread_priority: 99`。

依赖安装原则：

- 能由 ROS 2 package 管理的依赖，统一写在各包 `package.xml` 中，并通过 `rosdep install` 安装。
- 不在 ROS 2 package 管理内的系统工具和调试脚本依赖，在部署阶段用统一 apt 命令安装。
- 不建议在报告中手工维护 `ros-jazzy-*` 依赖清单；ros2_control、MoveIt、Pinocchio、`generate_parameter_library`、`mecanum_drive_controller` 等都应优先由 `rosdep` 根据源码依赖解析。

非 ROS 依赖统一安装命令：

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  unzip git \
  can-utils iproute2 usbutils
```

如果机器首次使用 rosdep：

```bash
sudo rosdep init
rosdep update
```

后续每个工作区都应在源码解压后执行 `rosdep install --from-paths src --ignore-src -r -y`。如果 rosdep 报某个 key 无法解析，优先检查对应包的 `package.xml` 依赖声明是否使用了正确的 rosdep key；临时补装系统包时，也应把命令记录到部署文档或包元数据中，避免只存在于个人 shell 历史里。

## 3. 工作区组织

建议使用两个独立 colcon workspace：`ecat_interface` 单独编译，RM 控制框架单独编译。这样可以把底层通信桥接服务和整车上位机控制框架分开部署，也避免 `ecat_interface` 与 `RMHardwearInterface` 中重复的 `candriver` 包名互相影响。

下面假设当前开源仓库已经克隆到本机，并把仓库内 `src/` 路径记为 `RM26_SOURCE_ROOT`：

```bash
export RM26_SOURCE_ROOT=/path/to/rm26_upper_control_opensource_report/src
```

工作区 1 只放 ecat_interface：

```bash
mkdir -p ~/rm26_ecat_ws/src
ln -s "$RM26_SOURCE_ROOT/ecat_interface" ~/rm26_ecat_ws/src/ecat_interface
```

目录结构：

```text
~/rm26_ecat_ws/
  src/
    ecat_interface/
```

工作区 2 放 RM 上位机控制框架：

```bash
mkdir -p ~/rm26_upper_ws/src/RM
ln -s "$RM26_SOURCE_ROOT/RM/RMHardwearInterface" ~/rm26_upper_ws/src/RM/RMHardwearInterface
ln -s "$RM26_SOURCE_ROOT/RM/RMController" ~/rm26_upper_ws/src/RM/RMController
ln -s "$RM26_SOURCE_ROOT/RM/RMManager" ~/rm26_upper_ws/src/RM/RMManager
```

目录结构：

```text
~/rm26_upper_ws/
  src/
    RM/
      RMHardwearInterface/
      RMController/
      RMManager/
```

这些目录内部都已经是 ROS 2 package 集合，colcon 可以递归发现包。若不希望工作区通过符号链接引用仓库源码，可以把上面的 `ln -s` 换成 `cp -a` 做一份独立副本。

`ecat_interface` 是为了适配战队后续 ecat2can 硬件开源而提供的通信桥接层。当前没有 EtherCAT-CAN 硬件时，可以先使用 Sland CAN、slcan 或原生 SocketCAN 设备替代；后续 ecat2can 硬件开源后，再把工作区 1 作为独立通信服务接入整车，尽请期待。

## 4. 安装依赖并构建

先构建 ecat_interface 工作区：

```bash
cd ~/rm26_ecat_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --cmake-args -DDEBUG=ON
source install/setup.bash
```

再构建 RM 控制框架工作区。若需要在同一终端中使用 ecat2can 相关包，可以先 source `~/rm26_ecat_ws/install/setup.bash`，再对 RM 工作区执行 rosdep 和 colcon：

```bash
cd ~/rm26_upper_ws
source /opt/ros/jazzy/setup.bash
source ~/rm26_ecat_ws/install/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --cmake-args -DDEBUG=ON
source install/setup.bash
```

`rosdep install` 是依赖安装的统一入口。若提示 `ament_python`、`opencv4`、`Eigen3` 这类 key 未解析，通常是包元数据写法和 rosdep key 不完全匹配；优先修正对应 `package.xml` 或 rosdep key。临时补装系统包时，应把命令回写到上面的非 ROS 依赖统一安装命令，或补进对应包的依赖声明。

不建议在当前快照上默认使用 `--symlink-install`。`generate_parameter_library` 生成的 interface library 在 symlink install 阶段可能触发安装错误；普通 `colcon build` 更稳妥。

## 5. CAN 与串口准备

整机默认 `rm26_version3_engineering_model.ros2_control.xacro` 使用：

| 硬件组 | `can_port` | 内容 |
| --- | --- | --- |
| `chasis_hardware` | `can0` | 四个 C620 底盘轮电机、超级电容 |
| `supporter_hardware` | `can1` | 当前启用 `image_pitch_motor`；左右 supporter 电机配置保留但被注释 |
| `j0j3_hardware` | `can2` | 机械臂 j0-j3 DM MIT 电机 |
| `j4j6end_hardware` | `can3` | 机械臂 j4、末端差动电机、夹爪 |

启动前必须让这些 `canX` 在 Linux 下存在。可选路径：

- 使用 ecat2can + vcan：先启动 vcan manager 和 ecat2can。
- 使用 Sland CAN/USB2CAN：将设备配置成 `can0..can3` 或修改 xacro 中的 `can_port`。
- 使用纯 vcan 做无硬件 smoke test：只能验证节点和接口链路，不代表真实电机可控。

## 6. 启动整机控制框架

当前整机控制主入口：

```bash
ros2 launch rm26_version3_engineering_model_moveit control.launch.py
```

该 launch 会启动：

- `robot_state_publisher`：发布 `robot_description`。
- `controller_manager/ros2_control_node`：加载硬件和控制器。
- `controller_manager spawner`：加载 `chasis_power_controller`、`chasis_pid_controller`、`mcknum_controller`、`end_differential_controller`、`rm_mit_controller`、`arm_control_group_controller`、`gripper_controller`、`image_pitch_controller`、`remote_image_pitch_controller`、`joint_state_broadcaster`。
- `remote_controller`、`rm_manager`、若干 `rm_button_action`。
- `rm_custom_controller`、`rm_custom_controller_state`、`rm26_energy_unit_pap`、`rm_arm_pose_sender`、`rm_ui`、`rm26_ui_hub` 等应用节点。

## 7. 启动后检查

```bash
ros2 node list
ros2 control list_hardware_components
ros2 control list_controllers
ros2 topic list | grep -E 'rm_manager|remote_controller|mcknum|joint_states'
ros2 topic echo /joint_states --once
```

若没有真实 CAN/串口，可能看到硬件打开 CAN 口失败、串口打开失败或设备反馈超时。这时检查结果只能说明软件启动链路是否走通，不能代表电机闭环控制已经验证。

## 8. 常见问题

- `can0: No such device`：没有启动 vcan、slcan 或真实 SocketCAN。
- `Permission denied`：CAN 口创建、SOEM raw socket、实时调度需要 root 或 capability。
- `ament_cmake_symlink_install_targets() ... interface library`：`--symlink-install` 可能触发 interface library 安装错误，改用普通 `colcon build`。
- `robot_description` 为空：确认 `robot_state_publisher` 已启动，`ros2_control_node` remap `~/robot_description -> /robot_description` 生效。
- controller 类型找不到：确认对应包已编译并 source 了 `install/setup.bash`。
- `package.xml` 解析失败：按 colcon 或 rosdep 日志定位具体包名和行号；不要只按上层 launch 报错判断。
- `Trajectory file does not exist: /home/pnx/code/RMController/...`：v3 部分应用配置里仍有绝对路径，换工作区部署时需要改成实际路径或关闭对应 `rm26_energy_unit_pap` 节点。
