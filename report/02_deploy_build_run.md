# 02 部署、构建与启动

本章给出从空 Ubuntu 24.04 + ROS 2 Jazzy 环境部署到启动整机 `control.launch.py` 的流程。实际机器人上建议使用已经配置好实时调度、ROS Jazzy、colcon 和 CAN 工具的工控机或上位机。

## 1. 环境配置

### 1.1 前置知识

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
| ROS 2 Jazzy deb 安装 | <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html> |
| ros2_control Jazzy | <https://control.ros.org/jazzy/index.html> |
| ros2_control controller manager | <https://control.ros.org/jazzy/doc/ros2_control/controller_manager/doc/userdoc.html> |
| ros2_control hardware interface 类型 | <https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/hardware_interface_types_userdoc.html> |

如果上述概念还不熟，建议先完成 ROS 2 官方 beginner tutorials，再回来看本章的部署命令。否则在排查 `controller_manager`、pluginlib 加载失败、topic 类型不匹配、回调未触发等问题时会比较吃力。

### 1.2 系统要求

- Ubuntu 24.04 Noble。
- ROS 2 Jazzy。ROS 2 本体按官方 Jazzy 安装流程完成后，再进入本章工作区部署。
- `colcon`、`rosdep`、`vcs`、`unzip`、`git`、`can-utils`、`iproute2`、`usbutils` 等基础工具。
- 可选：实时内核或可用 `SCHED_FIFO` 的权限。`control.launch.py` 为 `ros2_control_node` 配置了 `thread_priority: 99`。

如果使用 Docker 或其他容器做干净 Ubuntu 24.04 部署验证，先确认当前用户能操作容器运行时：

```bash
docker info
docker pull ubuntu:24.04
```

如果出现 `/var/run/docker.sock` 权限错误，说明当前用户没有 Docker socket 权限。让管理员把用户加入 `docker` 组并重新登录，或改用具备免密 sudo 的部署账号：

```bash
sudo usermod -aG docker "$USER"
# 退出当前会话并重新登录后再验证
docker info
```

容器 smoke test 还需要额外区分权限和硬件限制：`docker pull`/`docker run` 失败属于容器权限问题；`modprobe vcan`、`ip link add` 失败通常是容器能力不足，需要 `--privileged` 或宿主机侧准备 CAN；`candump` 没有电机反馈属于真实硬件缺失；`rosdep` 或 `colcon` 报包配置错误才优先回到源码和 package metadata 排查。

### 1.3 安装 ROS 2 Jazzy

如果机器或容器里还没有 ROS 2 Jazzy，直接按 ROS 2 官方 Ubuntu deb 安装教程配置 Ubuntu Noble 24.04：<https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>。

完成官方教程后，确认当前终端可以 source Jazzy 环境：

```bash
source /opt/ros/jazzy/setup.bash
ros2 --help
```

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

### 1.4 工作区组织

建议使用两个独立 colcon workspace：`ecat_interface` 作为后续通信适配预留工作区单独编译，RM 控制框架单独编译。这样可以把底层通信桥接服务和整车上位机控制框架分开部署，也避免 `ecat_interface` 与 `RMHardwearInterface` 中重复的 `candriver` 包名互相影响。当前单电机 demo 和本赛季整机 version3 demo 的必需路径是 RM 控制框架工作区；没有对应通信桥接硬件时，可以先跳过 `ecat_interface` 的构建。

下面假设当前开源仓库已经克隆到本机，并把仓库内 `src/` 路径记为 `RM26_SOURCE_ROOT`：

```bash
cd rm26_upper_control_opensource_report
export RM26_SOURCE_ROOT="$PWD/src"
```

可选工作区 1 只放 ecat_interface：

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

`ecat_interface` 是为了适配战队后续自研 EtherCAT-CAN 硬件开源而预留的通信桥接层。当前部署和 demo 不要求构建或启动其中的桥接包；没有对应硬件时，可以先使用 Sland CAN、slcan 或原生 SocketCAN 设备替代。后续硬件开源后，再把工作区 1 作为独立通信服务接入整车，尽请期待。

### 1.5 安装依赖并构建

当前 demo 必需的是 RM 控制框架工作区：

```bash
cd ~/rm26_upper_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --cmake-args -DDEBUG=ON
source install/setup.bash
```

可选：如需预先验证后续通信适配预留工作区，再单独构建 ecat_interface：

```bash
cd ~/rm26_ecat_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --cmake-args -DDEBUG=ON
source install/setup.bash
```

`rosdep install` 是依赖安装的统一入口。若提示 `ament_python`、`opencv4`、`Eigen3` 这类 key 未解析，通常是包元数据写法和 rosdep key 不完全匹配；优先修正对应 `package.xml` 或 rosdep key。临时补装系统包时，应把命令回写到上面的非 ROS 依赖统一安装命令，或补进对应包的依赖声明。

不建议在当前快照上默认使用 `--symlink-install`。`generate_parameter_library` 生成的 interface library 在 symlink install 阶段可能触发安装错误；普通 `colcon build` 更稳妥。

### 1.6 CAN 与串口准备

整机默认 `rm26_version3_engineering_model.ros2_control.xacro` 使用：

| 硬件组 | `can_port` | 内容 |
| --- | --- | --- |
| `chasis_hardware` | `can0` | 四个 C620 底盘轮电机 |
| `supporter_hardware` | `can1` | 当前启用 `image_pitch_motor`；左右 supporter 电机配置保留但被注释 |
| `j0j3_hardware` | `can2` | 机械臂 j0-j3 DM MIT 电机 |
| `j4j6end_hardware` | `can3` | 机械臂 j4、末端差动电机、夹爪 |

启动前必须让这些 `canX` 在 Linux 下存在。可选路径：

- 使用 Sland CAN/USB2CAN：采购临时 USB2CAN 时优先选择支持 SLCAN/slcan 固件或模式的 CANable 类模块；不要选择仅 PCAN 模式的版本。采购参考：<https://e.tb.cn/h.R9i2Tk8acoS17TB?tk=uFwRgdj4tdI>。将设备配置成 `can0..can3`，或修改 xacro 中的 `can_port`。
- 使用纯 vcan 做无硬件 smoke test：只能验证节点和接口链路，不代表真实电机可控。

## 2. 模型获取

整机控制依赖 `robot_description`，而 `robot_description` 通常来自 URDF/xacro。当前工程中的模型文件位于：

```text
src/RM/RMController/core/models/
src/RM/RMController/core/test/rm26_version3_engineering_model_moveit/config/
```

如果要从新的机械结构开始搭建控制框架，可以先从 SolidWorks 导出 URDF，再把导出的 URDF、mesh 和材质文件整理进一个 ROS 2 model package。常用流程是：

1. 在 SolidWorks 中整理装配体坐标系、关节轴、link 命名和零位姿。
2. 使用 SolidWorks URDF Exporter 导出 URDF 与 mesh。插件仓库可参考 <https://github.com/ros/solidworks_urdf_exporter>，安装与导出流程可参考 <https://blog.csdn.net/chengt0312/article/details/132423009>。
3. 将导出的模型放入 `RMController/core/models/<robot_name>/`，mesh 路径改为 package 相对路径，例如 `package://<robot_name>/meshes/...`。
4. 把纯 URDF 拆成更易维护的 xacro：几何模型、惯量、传动、`<ros2_control>`、gazebo/mock 配置尽量分文件管理。
5. 在 `<ros2_control>` 中补充 hardware plugin、joint 的 state/command interface、设备参数和 `can_port`，再在 controller YAML 中配置对应 controller。

从 SolidWorks 导出的 URDF 通常只能作为初稿。正式接入 ros2_control 前，至少要人工检查：

- link 父子关系是否符合真实机构链路。
- joint 轴向、正方向和零位是否正确。
- mesh 是否缩放正确，单位是否是米。
- inertial 的质量、质心、惯量是否可信；若只是 CAD 默认值，机械臂动力学控制前必须重新核对。
- 关节名是否与 controller YAML、MoveIt SRDF、`<ros2_control>` 中的 joint 名一致。

推荐用 <https://viewer.robotsfan.com/> 快速检查 URDF：上传 URDF 和 mesh 后，看 link 树、joint 方向和模型姿态是否正确。这个检查不能替代实机标定，但能很早发现 link 接反、joint 轴错、mesh 路径错这类问题。

运行 ROS 2 后，推荐使用 Foxglove 作为调试界面。Foxglove 官方 ROS 2 入口：<https://docs.foxglove.dev/docs/getting-started/frameworks/ros2>；若使用 `foxglove_bridge` 连接 ROS 2，可参考 <https://docs.foxglove.dev/docs/visualization/connecting/live/ros-foxglove-bridge>。

常用观察项：

- Robot Model：检查 `/robot_description`、TF 树和关节姿态是否一致。
- 3D 面板：观察 `base_link`、机械臂 link、末端 link 的运动方向。
- Plot/State Transitions：观察 `/joint_states`、controller reference、effort/current 输出。
- Topic 面板：检查 `/enable_*`、`/zero_*`、`/mcknum_controller/reference_unstamped`、`/rm_manager/*` 等输入是否实际到达。

如果 Foxglove 中 Robot Model 不显示，优先检查 `robot_state_publisher` 是否发布了 `/robot_description`，TF 是否连续，mesh 路径是否可由当前 ROS 2 环境解析。

## 3. demo

### 3.1 单 DJI 3508 demo

仓库提供了一个独立的单电机 demo：

```text
src/RM/RMController/core/test/rm26_single_3508_pid_demo
```

它用于验证“一个 DJI M3508 + C620 电调 + 一个 SocketCAN 口 + 一个 PID controller”的最小闭环。demo 不新写控制算法，而是复用现有框架：

```mermaid
flowchart TD
  A["rm_controller_interface/msg/PositionSpeedCommand"] --> B["RMZeroSpeedPositionController"]
  B --> C["joint_1/effort"]
  C --> D["RM_CanDeviceHardwareInterface"]
  D --> E["DJIMotor<br/>C620 / M3508"]
  E --> F["can0"]
```

#### 3.1.1 硬件与安全前提

- 电机为 DJI M3508，电调为 C620，电调 CAN ID 先设为 `1`。
- CAN 速率使用 RoboMaster 常见的 `1000000`。如果使用 Sland CAN，先按第 03 章把设备变成 `can0`。
- 第一次运行时让电机空载或离地，附近不要有人手、线束或结构件卷入。
- demo 默认 `current_control=false`，controller 输出 `effort`，DJI 插件再按力矩常数换算成 C620 电流命令。
- demo 的 controller 参数位于 `single_3508_pid_controller.yaml`，运行前按本节后面的参数说明设置。

#### 3.1.2 构建 demo

在 RM 工作区中构建到该 demo 及其依赖：

```bash
cd ~/rm26_upper_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to rm26_single_3508_pid_demo --cmake-args -DDEBUG=ON
source install/setup.bash
```

如果前面已经完整构建过 RM 工作区，只需要重新 source：

```bash
cd ~/rm26_upper_ws
source install/setup.bash
```

#### 3.1.3 准备 can0

原生 SocketCAN 设备：

```bash
sudo ip link set can0 down || true
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
ip -details link show can0
```

Sland CAN 如果枚举为串口，先生成 `can0`：

如果之前已经用 vcan 或旧的 `slcand` 占用了同名 `can0`，先关闭旧接口；否则新的 Sland CAN 可能无法绑定到 `can0`。

```bash
sudo modprobe slcan
sudo slcand -o -c -s8 /dev/ttyACM0 can0
sudo ip link set can0 up
ip -details link show can0
```

上电后先看反馈帧。CAN ID 为 `1` 的 C620/M3508 反馈 ID 应为 `0x201`：

```bash
candump can0
```

如果没有任何反馈，先检查电机供电、CANH/CANL、终端电阻、电调 ID、Sland CAN 速率和接口名。没有反馈时不要继续调 PID。

#### 3.1.4 启动 controller

```bash
ros2 launch rm26_single_3508_pid_demo single_3508_pid.launch.py \
  can_port:=can0 \
  motor_can_id:=1
```

另开一个终端检查：

```bash
cd ~/rm26_upper_ws
source install/setup.bash
ros2 control list_hardware_components
ros2 control list_controllers
ros2 topic echo /joint_states --once
```

期望 `ros2 control list_hardware_components` 中能看到 `single_3508_hardware`，`ros2 control list_controllers` 中能看到 `single_3508_pid_controller`，并且 `/joint_states` 中有 `joint_1`。

#### 3.1.5 使能、归零与发送目标

先把当前轴位置作为零点。这里分两层：`hardware_zero` 重置 DJI 插件的转圈计数，`pid_force_zero` 重置 PID controller 内部的位置计数。

```bash
ros2 topic pub /single_3508/hardware_zero std_msgs/msg/Bool "{data: true}" --once
ros2 topic echo /joint_states --once
ros2 topic pub /single_3508/pid_force_zero std_msgs/msg/Bool "{data: true}" --once
```

使能硬件输出：

```bash
ros2 topic pub /single_3508/enable std_msgs/msg/Bool "{data: true}" --once
```

发送一个小角度目标。`PositionSpeedCommand.position` 是目标位置，单位 rad；`speed` 在 `position_speed` 模式下是位置外环输出的速度限幅，单位 rad/s。命令要持续发布，频率应高于 `reference_timeout` 对应的超时要求。

```bash
ros2 topic pub -r 50 /single_3508/command \
  rm_controller_interface/msg/PositionSpeedCommand \
  "{position: 0.3, speed: 0.8}"
```

停止时先发当前位置附近的保持目标，或直接失能硬件：

```bash
ros2 topic pub /single_3508/enable std_msgs/msg/Bool "{data: false}" --once
```

#### 3.1.6 设置 PID 参数

参数文件位置：

```text
src/RM/RMController/core/test/rm26_single_3508_pid_demo/config/single_3508_pid_controller.yaml
```

该文件中 `single_3508_pid_controller.ros__parameters` 下的参数会传给 `RMZeroSpeedPositionController`。常用参数如下：

| 参数 | 作用 |
| --- | --- |
| `joint` / `motor_name` | controller 绑定的 joint 名称，demo 中均为 `joint_1` |
| `effort_command_name` | 写入硬件的 command interface，demo 中为 `effort` |
| `speed_state_name` / `position_state_name` / `effort_state_name` | controller 读取的 state interface 名称 |
| `control_mode` | 命令解释方式，demo 中为 `position_speed` |
| `command_topic` | 外部目标 topic，demo 中为 `/single_3508/command` |
| `reference_timeout` | 命令超时时间，超过后 controller 不再认为 reference 有效 |
| `pos_Kp` / `pos_Ki` / `pos_Kd` | 位置环 PID 参数 |
| `pos_MaxOut` | 位置环输出限幅 |
| `pos_Integral_Limit` | 位置环积分限幅 |
| `pos_integral_segment_threshold` / `pos_integral_segment_gain` | 位置环分段积分参数 |
| `vel_Kp` / `vel_Ki` / `vel_Kd` | 速度环 PID 参数 |
| `vel_MaxOut` | 速度环输出到 effort 的限幅 |
| `vel_Integral_Limit` | 速度环积分限幅 |
| `friction_coulomb` / `friction_viscous` / `friction_velocity_deadband` | 摩擦补偿参数 |
| `feedforward_torque` | 固定前馈力矩 |
| `pos_min` / `pos_max` | controller 接受的位置目标范围 |
| `auto_zero_on_start` / `zero_position` | 是否启动后自动归零以及归零目标位置 |
| `zero_topic` / `force_zero_topic` / `is_zero_topic` | 归零请求、强制归零和归零状态 topic |
| `zero_timeout` / `zero_position_tolerance` / `zero_velocity_threshold` / `zero_effort` / `zero_stable_count` | 自动归零过程参数 |
| `debug_mode` | 是否发布 controller 调试 topic |

硬件侧参数不在这个 YAML 中，而是在 demo 的 xacro/launch 参数中设置。常用入口包括：

| 参数 | 作用 |
| --- | --- |
| `can_port` | SocketCAN 接口名，启动 launch 时可用 `can_port:=can0` 覆盖 |
| `motor_can_id` | C620 电调 CAN ID，启动 launch 时可用 `motor_can_id:=1` 覆盖 |
| `motor_type` | DJI 电机/电调类型，demo 默认为 C620/M3508 链路 |
| `reverse` | 电机方向反转参数，写在 xacro 的 DJI 电机配置中 |

PID 参数在 `single_3508_pid_controller` 的 `on_configure()` 阶段读取并初始化。修改 `single_3508_pid_controller.yaml` 后，最稳妥的生效方式是停止当前 launch 后重新启动；不要假设运行中的 controller 会自动重新读取 YAML。若只想重载 controller，也需要先 deactivate/unload，再用同一参数文件重新 spawn。

该 demo 只验证单轴 PID 闭环。接入真实机构前，还需要根据机构限位把 `pos_min/pos_max` 改成安全范围，并补上急停、机械限位和上层状态机。

### 3.2 本赛季整机 version3 demo

#### 3.2.1 启动整机控制框架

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

#### 3.2.2 启动后检查

```bash
ros2 node list
ros2 control list_hardware_components
ros2 control list_controllers
ros2 topic list | grep -E 'rm_manager|remote_controller|mcknum|joint_states'
ros2 topic echo /joint_states --once
```

若没有真实 CAN/串口，可能看到硬件打开 CAN 口失败、串口打开失败或设备反馈超时。这时检查结果只能说明软件启动链路是否走通，不能代表电机闭环控制已经验证。

## 4. 常见问题

- `can0: No such device`：没有启动 vcan、slcan 或真实 SocketCAN。
- `Permission denied`：CAN 口创建、SOEM raw socket、实时调度需要 root 或 capability。
- `ament_cmake_symlink_install_targets() ... interface library`：`--symlink-install` 可能触发 interface library 安装错误，改用普通 `colcon build`。
- `robot_description` 为空：确认 `robot_state_publisher` 已启动，`ros2_control_node` remap `~/robot_description -> /robot_description` 生效。
- controller 类型找不到：确认对应包已编译并 source 了 `install/setup.bash`。
- `package.xml` 解析失败：按 colcon 或 rosdep 日志定位具体包名和行号；不要只按上层 launch 报错判断。
- 轨迹文件找不到：当前 v3 launch 已尽量通过 package share 和相对路径解析轨迹文件。新增自动任务配置时不要写本机专属路径，优先把轨迹文件放进对应 package 的 `config/trajectory/` 下并随包安装。
