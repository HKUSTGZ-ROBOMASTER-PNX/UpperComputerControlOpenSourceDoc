# 02 部署、构建与启动

本章给出从空 Ubuntu 24.04 + ROS 2 Jazzy 环境部署到启动整机 `control.launch.py` 的流程。实际机器人上推荐使用 pnx-m600 这类已经装好实时内核、ROS Jazzy、colcon 和 can-utils 的主机。

## 1. 系统要求

- Ubuntu 24.04 Noble。
- ROS 2 Jazzy。
- `colcon`、`rosdep`、`vcs`、`can-utils`、`iproute2`。
- ros2_control：`ros-jazzy-ros2-control`、`ros-jazzy-ros2-controllers`。
- MoveIt 相关包：整机模型和 `control.launch.py` 会依赖 MoveIt 配置工具、模型包、`mecanum_drive_controller` 等。
- 可选：实时内核或可用 `SCHED_FIFO` 的权限。`control.launch.py` 为 `ros2_control_node` 配置了 `thread_priority: 99`。

安装示例：

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-desktop \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-moveit \
  ros-jazzy-moveit-configs-utils \
  ros-jazzy-trac-ik-kinematics-plugin \
  ros-jazzy-generate-parameter-library \
  ros-jazzy-mecanum-drive-controller \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  can-utils iproute2
```

上面只是常见前置依赖，最终以 `rosdep install --from-paths src --ignore-src -r -y` 的输出为准。当前快照还会用到 Pinocchio、MoveIt、`generate_parameter_library`、`trac_ik_kinematics_plugin`、`mecanum_drive_controller` 等包；如果 apt 源里包名变化，按 rosdep 或构建日志补齐。

如果机器首次使用 rosdep：

```bash
sudo rosdep init
rosdep update
```

## 2. 工作区组织

建议把四个源码包解压到同一个 colcon workspace 的 `src/` 下，但要处理重复的 `candriver` 包名。`RMHardwearInterface-20260609-opensource/submodule_lib/candriver` 与 `ecat_interface-main/core/candriver` 都声明 `<name>candriver</name>`，如果原样一起构建，colcon 会因为重复包名失败。

```bash
mkdir -p ~/rm26_upper_ws/src
cd ~/rm26_upper_ws/src
unzip /path/to/RMHardwearInterface-20260609-opensource.zip
unzip /path/to/RMController-20260609-opensource.zip
unzip /path/to/RMManager-20260609-opensource.zip
unzip /path/to/ecat_interface-main.zip

# 二选一保留 candriver。整机控制依赖硬件侧 candriver；
# 如果同一工作区还要编译 ecat2can，可忽略 ecat_interface 内重复副本。
touch ecat_interface-main/core/candriver/COLCON_IGNORE
```

解压后目录类似：

```text
src/
  RMHardwearInterface-20260609-opensource/
  RMController-20260609-opensource/
  RMManager-20260609-opensource/
  ecat_interface-main/
```

这些目录内部都已经是 ROS 2 package 集合，colcon 可以递归发现包。源码快照不建议直接纳入报告仓库 git 管理；报告仓库只管理文档和审阅记录。

另一种更干净的做法是分两个工作区：先构建 `ecat_interface-main`，再在第二个工作区构建 RM 控制框架并 `source` 第一个工作区的 `install/setup.bash`。这种 overlay 方式适合把 ecat2can 作为独立服务部署；同一工作区方式适合一次性 smoke test，但必须如上忽略一个重复 `candriver`。

## 3. 安装依赖并构建

```bash
cd ~/rm26_upper_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --cmake-args -DDEBUG=ON
source install/setup.bash
```

如果某些第三方包没有 apt 版本，需要按构建日志补齐。例如控制器侧会使用 `generate_parameter_library`、MoveIt、Pinocchio、`mecanum_drive_controller` 等。pnx-m600 验证中 `rosdep install` 对当前快照返回了 0，但提示 `ament_python`、`opencv4`、`Eigen3` 三个 rosdep key 未解析；这些属于包元数据写法需要整理，机器上已有对应能力时仍可继续构建。

不建议在当前快照上默认使用 `--symlink-install`。pnx-m600 验证中，`colcon build --symlink-install` 会在 `rm_bool_trigger_service_caller_parameters` 这类 `generate_parameter_library` 生成的 interface library 安装阶段失败，而普通 `colcon build` 可以完成 72 个包构建。

## 4. CAN 与串口准备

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

## 5. 启动整机控制框架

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

## 6. 启动后检查

```bash
ros2 node list
ros2 control list_hardware_components
ros2 control list_controllers
ros2 topic list | grep -E 'rm_manager|remote_controller|mcknum|joint_states'
ros2 topic echo /joint_states --once
```

若没有真实 CAN/串口，可能看到硬件打开 CAN 口失败、串口打开失败或设备反馈超时。这不一定代表编译失败，但不应在报告中宣称实机控制已验证。

## 7. 常见问题

- `can0: No such device`：没有启动 vcan、slcan 或真实 SocketCAN。
- `Permission denied`：CAN 口创建、SOEM raw socket、实时调度需要 root 或 capability。
- `ament_cmake_symlink_install_targets() ... interface library`：当前快照不适合默认 `--symlink-install`，改用普通 `colcon build`。
- `robot_description` 为空：确认 `robot_state_publisher` 已启动，`ros2_control_node` remap `~/robot_description -> /robot_description` 生效。
- controller 类型找不到：确认对应包已编译并 source 了 `install/setup.bash`。
- `package.xml` 解析失败：按 colcon 或 rosdep 日志定位具体包名和行号；不要只按上层 launch 报错判断。
- `Trajectory file does not exist: /home/pnx/code/RMController/...`：v3 部分应用配置里仍有绝对路径，换工作区部署时需要改成实际路径或关闭对应 `rm26_energy_unit_pap` 节点。
