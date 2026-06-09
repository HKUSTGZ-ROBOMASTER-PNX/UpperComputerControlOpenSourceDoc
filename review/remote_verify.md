# pnx-m600 远程验证记录

验证时间：2026-06-10（Asia/Shanghai）

## 目标

在 pnx-m600 上验证报告中的部署路径至少能完成源码解压、依赖检查、编译和整机 `control.launch.py` 启动检查。

## 远程环境

- SSH：`pnx-m600` 可达。
- 主机名：`pnx-M600`。
- 系统：Ubuntu 24.04.3 LTS Noble。
- ROS：`/opt/ros/jazzy` 存在，本次验证使用 Jazzy。
- 工具：`colcon`、`rosdep`、`slcand`、`slcan_attach`、`candump`、`cansend`、`canbusload` 存在。

## 工作区

- 临时目录：`/home/pnx/rm26_opensource_verify_20260610_014657`
- 本机复制四个 zip 到远端 `src/` 后解压：
  - `RMHardwearInterface-20260609-opensource.zip`
  - `RMController-20260609-opensource.zip`
  - `RMManager-20260609-opensource.zip`
  - `ecat_interface-main.zip`
- 已执行：`touch ecat_interface-main/core/candriver/COLCON_IGNORE`
- `colcon list --base-paths src` 发现 72 个包，未发现重复包名；只保留硬件侧 `candriver`。

## rosdep

命令：

```bash
cd /home/pnx/rm26_opensource_verify_20260610_014657
. /opt/ros/jazzy/setup.sh
rosdep install --from-paths src --ignore-src -r -y
```

结果：返回 0，可解析依赖已安装；同时报告以下未解析 key：

- `arm_gravity_identification`: `ament_python`
- `loop_test`: `opencv4`
- `rm_zero_speed_position_controller`: `Eigen3`

结论：当前快照的部分 `package.xml` rosdep key 写法需要后续清理；在 pnx-m600 现有环境中，这些提示未阻塞普通 colcon 构建。

## 编译

失败路径：

```bash
colcon build --symlink-install --cmake-args -DDEBUG=ON
```

结果：失败于 `rm_bool_trigger_service_caller_parameters` 这类 `generate_parameter_library` 生成的 interface library symlink install：

```text
ament_cmake_symlink_install_targets()
'rm_bool_trigger_service_caller_parameters' is an interface library -
there's nothing to symlink install.
```

通过路径：

```bash
rm -rf build install log
colcon build --cmake-args -DDEBUG=ON
```

结果：构建完成，返回 0。主要 stderr 为 CMake `DEBUG` 未使用 warning、若干 Debug mode 打印，以及 `rm26_energy_unit_pap` 的 C++ warning；未阻塞构建。

## 整机 launch

命令：

```bash
cd /home/pnx/rm26_opensource_verify_20260610_014657
. /opt/ros/jazzy/setup.sh
. install/setup.sh
timeout 35s ros2 launch rm26_version3_engineering_model_moveit control.launch.py
```

结果：限时启动进入运行阶段，返回 1 是 `timeout`/子进程异常的组合，不是编译或包发现失败。日志确认以下节点启动：

- `robot_state_publisher`
- `controller_manager/ros2_control_node`
- `spawner`
- `remote_controller`
- `rm_manager`
- 多个 `rm_button_action`
- `rm_custom_controller`、`rm_custom_controller_state`
- 3 个 `rm26_energy_unit_pap`
- `arm_pose_sender`
- `rm_ui`、`rm26_ui_hub` 相关节点

关键运行时现象：

- `remote_controller` 启动并打印 `cmd_vel_topic: /mcknum_controller/reference`，验证了报告中记录的 stamped/unstamped 输入不一致风险。
- `rm_manager` 因验证机无 `/dev/ttyImage`、`/dev/ttyRef` 报串口打开失败，仍完成节点初始化并持续重试。
- `ros2_control_node` 进入控制循环；由于没有真实 CAN 反馈，硬件组持续报告设备 `read lost count exceeded 1000`。
- `controller_manager` 有 1000 Hz overrun warning，符合非实时/无实机验证环境预期。
- 3 个 `rm26_energy_unit_pap` 节点因配置中的绝对轨迹路径 `/home/pnx/code/RMController/...` 不存在而抛出 `Trajectory file does not exist`。

## 结论

- 编译：当前快照在 pnx-m600 + Ubuntu 24.04 + ROS 2 Jazzy 上使用普通 `colcon build` 可完成。
- 构建限制：当前快照不适合默认 `--symlink-install`；报告已改为普通 `colcon build`，并记录该限制。
- 启动：`control.launch.py` 可启动整机框架和核心节点，但在无真实 CAN/串口、未修正绝对轨迹路径的临时工作区中不能宣称实机闭环通过。
- 需要开源发布前清理的问题：rosdep key、`rm26_energy_unit_pap` 绝对路径、`remote_controller` `TwistStamped` 输出与 v3 `mcknum_controller.use_stamped_vel=false` 的输入类型不一致。
