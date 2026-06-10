# Call Time Monitor

订阅 `std_msgs/msg/Float32` 类型的话题（默认 `/call_time`），用于监控控制器或硬件接口的调用时间（例如调用耗时或周期间隔）。

功能：
- 保持滑动窗口内的样本（通过 `window_duration_sec` 控制，或通过 `expected_rate` 来估算样本数）
- 周期性输出统计信息（均值、标准差、最小/最大、p50/p90/p99）

参数：
- `topic_name` (string, 默认 `/call_time`)
- `window_duration_sec` (double, 默认 5.0)
- `report_period_sec` (double, 默认 1.0)
- `expected_rate` (double, 默认 0.0，若已知发布频率可设置，以便更精确控制窗口大小)
 - `topic_prefix` (string, 默认 `/call_time_stats`): 统计结果发布的主题前缀，节点会发布下列主题：
	 - `<prefix>/mean` (Float32)
	 - `<prefix>/variance` (Float32)
	 - `<prefix>/stddev` (Float32)
	 - `<prefix>/min` (Float32)
	 - `<prefix>/max` (Float32)
	 - `<prefix>/p50` (Float32)
	 - `<prefix>/p90` (Float32)
	 - `<prefix>/p99` (Float32)
	 - `<prefix>/samples` (Int32)

编译：
```
colcon build --packages-select call_time_monitor
```

运行：
```
ros2 launch call_time_monitor call_time_monitor.launch.py
```

快速测试：
```
# 发布模拟调用时间（单位：秒）
ros2 topic pub /call_time std_msgs/msg/Float32 "data: 0.001" -r 100
```
