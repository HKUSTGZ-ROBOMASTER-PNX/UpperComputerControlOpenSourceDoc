# ref_state_diff

最小化的 ROS2 Humble 调试节点：订阅一个参考值话题 (`ref`) 和一个状态话题 (`state`)，实时输出两者的差值用于观测控制精度。

## 功能
- 订阅 `std_msgs/msg/Float32` 类型的参考与状态。
- 每当任一侧更新且数据不过期时发布误差：`error = state - ref`。
- 可选发布绝对误差，默认开启。
- 日志节流打印 ref/state/error。

## 参数
- `ref_topic` (string, 默认 `/ref`)
- `state_topic` (string, 默认 `/state`)
- `error_topic` (string, 默认 `/ref_state_error`)
- `abs_error_topic` (string, 默认 `/ref_state_abs_error`)
- `mean_topic` (string, 默认 `/ref_state_error_mean`)
- `variance_topic` (string, 默认 `/ref_state_error_variance`)
- `abs_mean_topic` (string, 默认 `/ref_state_abs_error_mean`)
- `abs_variance_topic` (string, 默认 `/ref_state_abs_error_variance`)
- `publish_abs_error` (bool, 默认 `true`)
- `max_staleness_sec` (double, 默认 `0.5`，<=0 关闭过期检查)
- `log_throttle_sec` (double, 默认 `1.0`)
- `window_duration_sec` (double, 默认 `1.0`，滑动窗口长度，用于均值/方差统计；<=0 关闭统计)

## 编译
```bash
colcon build --packages-select ref_state_diff
```

## 运行
```bash
# 默认话题名
ros2 run ref_state_diff ref_state_diff_node

# 指定话题
ros2 run ref_state_diff ref_state_diff_node --ros-args \
  -p ref_topic:=/rm_position_speed_controller/joint1/reference/position \
  -p state_topic:=/rm_position_speed_controller/joint1/state/position \
  -p window_duration_sec:=2.0
```

也可以使用 launch 文件：
```bash
ros2 launch ref_state_diff ref_state_diff.launch.py \
  ref_topic:=/rm_position_speed_controller/joint1/reference/position \
  state_topic:=/rm_position_speed_controller/joint1/state/position \
  max_staleness_sec:=0.2 \
  window_duration_sec:=2.0
```

## 可视化
- `ros2 topic echo /ref_state_error`
- `ros2 topic echo /ref_state_error_mean`
- `ros2 topic echo /ref_state_error_variance`
- `ros2 topic echo /ref_state_abs_error_mean`
- `ros2 topic echo /ref_state_abs_error_variance`
- `ros2 topic hz /ref_state_error`
- `rqt_plot /ref_state_error /ref_state_abs_error /ref_state_error_mean /ref_state_abs_error_mean`
