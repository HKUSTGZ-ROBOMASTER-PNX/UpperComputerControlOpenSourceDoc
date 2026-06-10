# Keyboard Frame Sender

键盘控制的 TF2 frame 发布器，可通过键盘实时调整目标坐标系的位置和姿态。

## 功能特性

- 维护一个可控的坐标系（target_frame），相对于基准坐标系（base_frame）
- 通过键盘实时调整 6 个自由度：x, y, z, roll, pitch, yaw
- 同时发布到 TF2 树和 geometry_msgs/PoseStamped topic
- 平移操作相对于 base_frame 坐标系
- 旋转操作相对于 target_frame 自身坐标系

## 键盘控制

### 平移控制（相对于 base_frame）
- `W` / `S`: +X / -X 方向移动
- `A` / `D`: +Y / -Y 方向移动  
- `Q` / `E`: +Z / -Z 方向移动

### 旋转控制（相对于 target_frame 自身）
- `U` / `J`: +Roll / -Roll（绕 X 轴）
- `I` / `K`: +Pitch / -Pitch（绕 Y 轴）
- `H` / `N`: +Yaw / -Yaw（绕 Z 轴）

### 其他命令
- `R`: 重置到原点
- `P`: 打印当前状态
- `Ctrl+C`: 退出程序

## 构建

```bash
cd /home/pnx/code/RMController
colcon build --packages-select keyboard_frame_sender
source install/setup.bash
```

## 运行

### 方式 1：直接运行节点
```bash
ros2 run keyboard_frame_sender keyboard_frame_sender_node
```

### 方式 2：使用 launch 文件
```bash
ros2 launch keyboard_frame_sender keyboard_frame_sender.launch.py
```

### 方式 3：自定义参数
```bash
ros2 run keyboard_frame_sender keyboard_frame_sender_node \
    --ros-args \
    -p base_frame:=world \
    -p target_frame:=end_effector \
    -p translation_step:=0.005 \
    -p rotation_step:=0.1 \
    -p publish_rate:=100.0
```

```bash
ros2 run keyboard_frame_sender keyboard_frame_sender_node --ros-args --params-file  core/control_debug/keyboard_frame_sender/config/params.yaml
```

## 参数说明

| 参数名 | 类型 | 默认值 | 说明 |
|--------|------|--------|------|
| `base_frame` | string | "world" | 基准坐标系名称 |
| `target_frame` | string | "target_frame" | 目标坐标系名称 |
| `translation_step` | double | 0.01 | 每次按键的平移步长（米） |
| `rotation_step` | double | 0.05 | 每次按键的旋转步长（弧度） |
| `publish_rate` | double | 50.0 | 发布频率（Hz） |

## 发布的 Topic

- `/target_pose` (geometry_msgs/PoseStamped): 目标坐标系的位姿
- `/tf` (tf2_msgs/TFMessage): TF2 变换消息

## 坐标变换逻辑

程序维护 6 个值：
1. **平移量** (x, y, z): 相对于 `base_frame`
2. **旋转量** (roll, pitch, yaw): 相对于 `target_frame` 自身

最终坐标变换的计算顺序：
1. 从 `base_frame` 平移 (x, y, z) 得到中间位置
2. 在该位置应用旋转 (roll, pitch, yaw)，得到 `target_frame`

数学表示：
```
T_final = Translation(x,y,z) * Rotation(roll,pitch,yaw)
```

## 使用示例

### 与 RViz 配合使用

1. 启动 RViz:
   ```bash
   rviz2
   ```

2. 在另一个终端启动本节点:
   ```bash
   ros2 run keyboard_frame_sender keyboard_frame_sender_node
   ```

3. 在 RViz 中添加 TF 显示，即可看到实时更新的坐标系

### 与机械臂控制器配合

可以将发布的 `target_pose` 作为机械臂的目标位姿输入：

```bash
# 启动键盘控制节点
ros2 run keyboard_frame_sender keyboard_frame_sender_node \
    --ros-args -p target_frame:=desired_ee_pose

# 在另一个节点中订阅
ros2 topic echo /target_pose
```

## 注意事项

1. 运行节点的终端窗口必须保持焦点才能接收键盘输入
2. 使用 launch 文件时会自动在新的 xterm 窗口中打开（需安装 xterm）
3. 旋转使用 RPY（Roll-Pitch-Yaw）欧拉角表示，注意万向锁问题
4. 所有单位：位置为米（m），旋转为弧度（rad）

## 故障排除

### 键盘无响应
- 确保运行节点的终端窗口有焦点
- 检查终端是否支持原始模式（raw mode）

### 找不到 xterm
```bash
sudo apt install xterm
```

### TF 不显示
- 检查 `base_frame` 是否存在于 TF 树中
- 使用 `ros2 run tf2_tools view_frames` 查看 TF 树结构

## 依赖

- rclcpp
- geometry_msgs
- tf2
- tf2_ros
- tf2_geometry_msgs
- std_msgs

## License

TODO: License declaration
