# tf2_target_frame_sender

用于控制调试的 TF2 目标帧发送器。

功能:
- 按设定频率持续发布 `base_frame -> target_frame` 的 TF 变换。
- 支持通过参数设置初始位姿。
- 支持通过 topic 动态修改目标变换（位置 + 欧拉角姿态）。

## 构建

```bash
cd /home/pnx/code/RMController
source source.bash
colcon build --packages-select tf2_target_frame_sender
```

## 运行

### 方式 1: 直接运行

```bash
source source.bash
ros2 run tf2_target_frame_sender tf2_target_frame_sender_node
```

### 方式 2: launch

```bash
source source.bash
ros2 launch tf2_target_frame_sender tf2_target_frame_sender.launch.py
```

## 通过 topic 修改变换（欧拉角）

默认订阅 topic: `~/set_target_euler`（节点名默认 `tf2_target_frame_sender`，因此实际话题为 `/tf2_target_frame_sender/set_target_euler`）

发布示例:

```bash
ros2 topic pub --once /tf2_target_frame_sender/set_target_euler geometry_msgs/msg/TwistStamped "{
  header: {frame_id: 'base_link'},
  twist: {
    linear: {x: 0.42, y: -0.18, z: 0.30},
    angular: {x: 0.0, y: 0.0, z: 1.57}
  }
}"
```

其中 `twist.angular.x/y/z` 分别表示 `roll/pitch/yaw`（单位: rad），节点内部会转换为四元数后发布 TF 与 `PoseStamped` 输出。

## 参数

- `base_frame`：TF 父坐标系。
- `target_frame`：TF 子坐标系（末端目标帧）。
- `target_euler_topic`：欧拉角位姿更新 topic（`TwistStamped`）。
- `publish_rate`：TF 发布频率（Hz）。
- `accept_pose_header_frame_id`：是否允许使用输入消息的 `header.frame_id` 覆盖 `base_frame`。
- `log_pose_update`：是否打印位姿更新日志。
- `init_x/init_y/init_z`：初始位置。
- `init_roll/init_pitch/init_yaw`：初始姿态（RPY, rad）。
