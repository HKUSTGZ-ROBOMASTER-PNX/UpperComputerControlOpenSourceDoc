# rm_arm_pose_sender

轻量级工具节点（待实现）：监听一组 `std_msgs/msg/Bool` 触发话题，将预设的机械臂关节姿态通过 `trajectory_msgs/msg/JointTrajectory` 发送到控制器。当前包仅包含骨架（CMakeLists.txt / package.xml），尚无源代码，请在开发前参考下述约定。

## 目标功能
- 订阅多个布尔触发话题，每个话题对应一套目标关节姿态（可配置）。
- 接收到 `true` 时发布一次 JointTrajectory（位置、可选速度/加速度）；忽略 `false`。
- 支持自定义目标话题（默认建议 `/arm_controller/joint_trajectory`）。
- 可选：节流/去抖动；触发后可选择持续保持或只发一次。

## 建议接口与参数（草案）
- 话题
  - 订阅：`<namespace>/<pose_name>/trigger` (`std_msgs/Bool`)
  - 发布：`<namespace>/command` (`trajectory_msgs/JointTrajectory`)
- 参数
  - `joint_names` (string array)：控制器所需的关节名顺序。
  - `poses` (map)：`pose_name -> [q1, q2, ...]` 目标关节位置。
  - `duration` (double，s)：轨迹到达时间，默认 1.0。
  - `rate_limit` (double，Hz，可选)：触发频率上限，防止重复触发。
  - `topic_prefix` (string，可选)：触发话题前缀，默认节点名。

## 开发提示
- 在 `src/` 下添加节点实现；使用 rclcpp 创建多订阅者或通配订阅（例如 parameters + lambda capture）。
- 发布时构造单点 `JointTrajectory`：`header.stamp = now()`, `points[0].time_from_start = duration`。
- 校验：确保 `poses` 中数组长度与 `joint_names` 一致；触发时缺失 pose 需日志告警并跳过。

## TODO
- [ ] 添加源文件与节点实现
- [ ] 补充示例参数/launch 文件
- [ ] 完善 package.xml 依赖（rclcpp、trajectory_msgs、std_msgs 等）
- [ ] 增加基本测试或示例节点运行说明

> 当前仓库未包含实现代码；本说明用于后续开发对齐。***
