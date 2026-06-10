# Sine Command Sender

一个简单的ROS2节点，用于发送可配置的正弦波形命令到指定的ROS2主题。

## 功能特性

- 支持配置正弦波的振幅、频率、相位和偏移值
- 支持两种消息类型：`Float32` 和 `Float64`
- 支持配置发送频率和目标主题名称
- 通过YAML配置文件进行参数设置
- 支持Launch文件启动

## 参数配置

所有参数都在 `config/sine_command_sender.yaml` 中配置：

### 正弦波参数

- **amplitude**: 振幅 (默认值: 1.0)
- **frequency**: 频率，单位Hz (默认值: 1.0)
- **offset**: 偏移值/直流分量 (默认值: 0.0)
- **phase**: 相位，单位弧度 (默认值: 0.0)

### 发送参数

- **publish_frequency**: 发送频率，单位Hz (默认值: 100.0)
- **topic_name**: 发送的主题名称 (默认值: "sine_command")
- **message_type**: 消息类型，"float32" 或 "float64" (默认值: "float64")

## 正弦波公式

生成的正弦波采用如下公式：

$$y = A \cdot \sin(2\pi f t + \phi) + B$$

其中：
- A = amplitude (振幅)
- f = frequency (频率)
- t = time (时间)
- φ = phase (相位)
- B = offset (偏移值)

## 使用方法

### 编译

```bash
cd /home/pnx/code/RMController
colcon build --packages-select sine_command_sender
```

### 运行

使用Launch文件启动：

```bash
source install/setup.bash
ros2 launch sine_command_sender sine_command_sender.launch.py
```

直接启动节点：

```bash
source install/setup.bash
ros2 run sine_command_sender sine_command_sender_node \
  --ros-args \
  -p amplitude:=2.0 \
  -p frequency:=2.0 \
  -p offset:=1.0 \
  -p phase:=0.0 \
  -p publish_frequency:=50.0 \
  -p topic_name:=/my_sine_command \
  -p message_type:=float32
```

## 示例配置

### 例1：1Hz正弦波，振幅1.0，Float64类型

```yaml
sine_command_sender_node:
  ros__parameters:
    amplitude: 1.0
    frequency: 1.0
    offset: 0.0
    phase: 0.0
    publish_frequency: 100.0
    topic_name: "sine_command"
    message_type: "float64"
```

### 例2：2Hz正弦波，振幅2.0，偏移1.0，Float32类型

```yaml
sine_command_sender_node:
  ros__parameters:
    amplitude: 2.0
    frequency: 2.0
    offset: 1.0
    phase: 0.0
    publish_frequency: 100.0
    topic_name: "sine_control"
    message_type: "float32"
```

### 例3：相位为π/2的正弦波

```yaml
sine_command_sender_node:
  ros__parameters:
    amplitude: 1.0
    frequency: 1.0
    offset: 0.0
    phase: 1.5708  # π/2 ≈ 1.5708 rad
    publish_frequency: 100.0
    topic_name: "sine_command"
    message_type: "float64"
```

## 监控输出

订阅主题来查看发送的数据：

```bash
ros2 topic echo /sine_command
```

查看节点发送的日志：

```bash
ros2 node list
ros2 topic list
ros2 node info /sine_command_sender
```

## 许可证

Apache License 2.0
