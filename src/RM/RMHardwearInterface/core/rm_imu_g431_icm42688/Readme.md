# rm_imu_g431_icm42688

G431 ICM42688 IMU 的 CAN device 插件。依赖 `rm_candevice_hardware_interface`，作为一个 `sensor` 挂在 `RM_CanDeviceHardwareInterface` 下运行。

## 通信协议

固定接收两个标准帧：

- `0xC5`
- `0xC6`

`0xC5` 的数据格式：

```cpp
struct
{
    float w;
    float x;
};
```

`0xC6` 的数据格式：

```cpp
struct
{
    float y;
    float z;
};
```

## 行为约束

- 只接受严格顺序 `C5 -> C6`
- 四元数固定按 `wxyz` 组装
- 只有在收到一组完整且合法的 `C5 -> C6` 后，才发送一次 TF
- 不会基于控制循环周期重复发送旧 TF
- 若 `C5` 到 `C6` 的间隔超过 `pair_timeout_ms`，则该组数据作废

注意：当前 `candriver` 没有总线时间戳，时效性判断基于本地单调时钟的接收处理时间。

## 参数

示例：

```xml
<sensor name="imu">
    <param name="type">RM_hardware_interface/RM_IMU_G431ICM42688</param>
    <param name="debug">true</param>
    <param name="base_link">base_link</param>
    <param name="child_link">imu_link</param>
    <param name="pair_timeout_ms">4.0</param>
</sensor>
```

参数说明：

- `debug`：是否开启调试发布，默认 `false`
- `base_link`：TF 父坐标系
- `child_link`：TF 子坐标系
- `pair_timeout_ms`：`C5` 等待 `C6` 的最大有效时间，单位毫秒，默认 `4.0`

## 配置要求

该插件依赖原始接收顺序，必须打开：

```xml
<hardware>
    <plugin>RM_hardware_interface/RM_CanDeviceHardwareInterface</plugin>
    <param name="can_port">can0</param>
    <param name="read_all_frames">true</param>
</hardware>
```

推荐控制循环频率不低于 `1000Hz`。

## 启动测试

测试配置位于：

- `test/imu/config/ros2_controller.yaml`
- `test/imu/config/test_robot.ros2_control.xacro`
- `test/imu/launch/test.imu.launch.py`

默认使用 `can0`，并设置：

- `controller_manager.update_rate = 1000`
- `read_all_frames = true`
- `pair_timeout_ms = 4.0`

启动命令：

```bash
source install/setup.bash
ros2 launch rm_imu_g431_icm42688 test.imu.launch.py
```
