# rm_custom_controller

基于 ROS 2 的主从同构机械臂自定义控制节点（非 `ros2_control` 控制器）。订阅主臂与从臂状态，生成受速度/加速度/死区限制的分段（拐点）关节轨迹并发布到从臂 `JointTrajectoryController`。

## 主要特性
- **主从映射固定**：启动时按关节名构建索引表，后续不再更改。
- **参数集中管理**：使用 `generate_parameter_library`，配置见 `src/rm_custom_controller.yaml`。
- **轨迹规划**：每关节独立梯形/三角形速度曲线，包含起点、加速末、匀速末（如有）、终点；末点速度置 0。
- **滚动轨迹窗口**：保留近期生成的轨迹点，用于当前状态估计与连续发布；超时或服务切换会清空。
- **起点选择**：若有有效上一条轨迹，使用其末端位置/速度作为新轨迹起点；否则跳过本周期。
- **发布开关**：`auto_publish_command` 关闭时直接返回，不做任何处理；服务切换会重置轨迹缓存。
- **阈值死区**：`gap_thresholds` 支持空/单值/按关节配置，所有关节误差均在阈值内则不生成轨迹。
- **超时与时延**：主从状态超时仅告警；`max_latency` 用于裁剪滚动窗口旧点。
- **关节约束**：读取 MoveIt 风格 `joint_limits`，支持速度/加速度/位置限幅。

## 话题与服务
- 订阅：`master_arm_state_topic`、`slave_arm_state_topic`（均为 `sensor_msgs/JointState`）
- 发布：`slave_arm_trajectory_topic`（`trajectory_msgs/JointTrajectory`）
- 服务：`publish_command_change_service`（`std_srvs/SetBool`）切换自动发布并重置轨迹缓存

## 关键参数（摘录）
- `trajectory_publish_rate`、`master_arm_state_topic`、`slave_arm_state_topic`、`slave_arm_trajectory_topic`
- `master_joint_names`、`slave_joint_names`、`master_joint_init_pos`
- `joint_limits_path`
- `gap_thresholds`（空→全 0.01；长度 1 → 广播；长度等于关节数 → 逐关节）
- `master_state_timeout`、`slave_state_timeout`、`max_latency`
- `auto_publish_command`

完整说明见 `src/rm_custom_controller.yaml`。

## 构建与运行
```bash
colcon build --packages-select rm_custom_controller
source install/setup.bash
ros2 run rm_custom_controller rm_custom_controller_node
```
确保从臂已启动相应的 `joint_trajectory_controller`，并在启动文件中配置上述参数。
