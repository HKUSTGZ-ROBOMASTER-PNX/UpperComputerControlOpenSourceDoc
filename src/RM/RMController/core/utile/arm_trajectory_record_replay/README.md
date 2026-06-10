# arm_trajectory_record_replay

在 `core/control_debug` 下的调试工具包，用于：
- 从 `sensor_msgs/msg/JointState` 录制指定关节轨迹到 YAML 文件。
- 从多个 YAML 轨迹文件加载并挂载多个 `std_srvs/srv/Trigger` 服务，按服务触发发布 `trajectory_msgs/msg/JointTrajectory`。

## Build

```bash
colcon build --packages-select arm_trajectory_record_replay
```

## Recorder Node

可执行文件：`trajectory_recorder_node`

### 参数

- `joint_state_topic` (string, default `/joint_states`)
- `joint_names` (string array, required)
- `output_yaml_path` (string, required)
- `record_velocity_if_available` (bool, default `true`)
- `min_sample_interval_sec` (double, default `0.0`)

### 服务

- `~/start_recording` (`std_srvs/srv/Trigger`)
  - 开始录制并清空旧缓存。
- `~/stop_and_save` (`std_srvs/srv/Trigger`)
  - 停止录制并覆盖写入 `output_yaml_path`。

### 行为

- 仅在录制状态缓存采样。
- 对每个采样只提取配置的 `joint_names`。
- 若某个采样缺失任一目标关节，则丢弃该采样并告警。
- `min_sample_interval_sec > 0` 时按接收时间节流采样。
- 若 JointState 含有完整 velocity，则记录到 YAML 的 `points[].velocities`。

## Player Node

可执行文件：`trajectory_player_node`

### 参数

- `mounts_yaml_path` (string, required)

### 挂载清单格式

```yaml
mounts:
  - name: "left_arm_home"
    service: "~/play_left_arm_home"
    trajectory_topic: "/left_arm_control_group_controller/joint_trajectory"
    trajectory_file: "./trajectories/left_arm_home.yaml"
```

- 每条 mount 会创建一个 `std_srvs/srv/Trigger` 服务。
- `trajectory_file` 支持相对路径（相对 `mounts_yaml_path` 所在目录）。

### 轨迹文件格式

```yaml
format_version: 1
joint_names: [joint_a, joint_b]
source_topic: "/joint_states"
recorded_at: "2026-03-13T00:00:00.000Z"
points:
  - time_from_start: 0.0
    positions: [0.0, 0.0]
    velocities: [0.0, 0.0]  # optional
  - time_from_start: 1.0
    positions: [1.0, 0.5]
```

### 解析校验

- `joint_names` 必须非空。
- `points` 必须非空。
- 每个点必须有 `time_from_start` 和 `positions`。
- `time_from_start` 必须单调不减且非负。
- `positions` 长度必须等于 `joint_names` 长度。
- `velocities` 可选；若存在长度必须等于 `joint_names` 长度。

## Launch

```bash
# recorder（默认加载 config/recorder_example.yaml）
ros2 launch arm_trajectory_record_replay trajectory_recorder.launch.py

# player（默认加载 config/player_mounts_example.yaml）
ros2 launch arm_trajectory_record_replay trajectory_player.launch.py
```

## CLI Example

```bash
# 1) 启动 recorder
ros2 run arm_trajectory_record_replay trajectory_recorder_node --ros-args \
  -p joint_state_topic:=/joint_states \
  -p joint_names:="[left_j0,left_j1,left_j2,left_j3,left_end_differential_controller/left_j4,left_end_differential_controller/left_j5]" \
  -p output_yaml_path:=/tmp/left_arm_recorded_trajectory.yaml

# 2) 开始录制
ros2 service call /trajectory_recorder/start_recording std_srvs/srv/Trigger "{}"

# 3) 停止并保存
ros2 service call /trajectory_recorder/stop_and_save std_srvs/srv/Trigger "{}"

# 4) 启动 player
MOUNTS_YAML="$(ros2 pkg prefix arm_trajectory_record_replay)/share/arm_trajectory_record_replay/config/player_mounts_example.yaml"
ros2 run arm_trajectory_record_replay trajectory_player_node --ros-args \
  -p mounts_yaml_path:="$MOUNTS_YAML"

# 5) 触发某条轨迹发布
ros2 service call /trajectory_player/play_left_arm_home std_srvs/srv/Trigger "{}"
```
