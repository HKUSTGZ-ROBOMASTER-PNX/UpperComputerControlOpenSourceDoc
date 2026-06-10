# 05 基于 CANDeviceInterface 开发 CAN 设备

`CANDeviceInterface` 是本工程中最重要的扩展点。它把“如何解析/生成某个 CAN 设备的帧”与“ros2_control 如何调度硬件”分开。新增一种 CAN 电机、传感器或电源设备时，通常只需要实现一个 `CANDeviceInterface` 插件。

## 官方参考

`CANDeviceInterface` 是本工程自定义的设备插件基类，官方文档不会直接覆盖这一层。但它依赖的插件加载、state/command interface 语义和上层 hardware component 写法，应优先对照以下官方资料：

| 主题 | 官方文档 |
| --- | --- |
| ROS 2 pluginlib 插件系统 | <https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Pluginlib.html> |
| 编写 ros2_control hardware component | <https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/writing_new_hardware_component.html> |
| ros2_control hardware interface 类型 | <https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/hardware_interface_types_userdoc.html> |
| controller_manager 资源与生命周期管理 | <https://control.ros.org/jazzy/doc/ros2_control/controller_manager/doc/userdoc.html> |

## 1. 基类位置

```text
src/RM/RMHardwearInterface/
  core/rm_candevice_hardware_interface/include/
    rm_candevice_hardware_interface/can_device_interface.hpp
```

基类名：

```cpp
RM_hardware_interface::CANDeviceInterface
```

## 2. 必须实现与常用重写的接口

```cpp
class MyCanDevice : public RM_hardware_interface::CANDeviceInterface {
public:
  CanProcessResult read(const can_frame & frame) override;
  hardware_interface::return_type write(
    std::unordered_map<uint32_t, can_frame> & frames) override;

  DeviceState get_device_state() const override;
  CallbackReturn enable() override;
  CallbackReturn disable() override;
  CallbackReturn zero() override;
  std::vector<can_frame> get_disable_frames() override;

protected:
  CallbackReturn on_init(const hardware_interface::ComponentInfo & info) override;
  CallbackReturn on_configure(std::vector<can_frame> & init_frames) override;
  CallbackReturn on_activate(std::vector<can_frame> & enable_frames) override;
  CallbackReturn on_deactivate(std::vector<can_frame> & disable_frames) override;
  CallbackReturn on_cleanup(std::vector<can_frame> & cleanup_frames) override;
  CallbackReturn on_shutdown(std::vector<can_frame> & shutdown_frames) override;
};
```

上面这些是一个可用 CAN 设备通常必须实现的核心接口。下面两个函数不是 `CANDeviceInterface` 的纯虚函数，基类默认返回空；只有设备需要向 ros2_control 暴露 state/command interface 时才实现：

```cpp
std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
```

可选但推荐实现：

```cpp
CallbackReturn get_target_receive_headers(std::vector<uint16_t> & headers) override;
```

该函数返回设备关心的 CAN header 列表，硬件接口可以据此减少无关帧分发。空列表表示接收全部帧。

## 3. 生命周期与数据流

```mermaid
flowchart TD
  A["RM_CanDeviceHardwareInterface::on_init"] --> B["device initialize(node, name, ComponentInfo)"]
  B --> C["device on_init(info)"]

  D["on_configure"] --> E["device configure(init_frames)"]
  E --> F["发送初始化帧"]

  G["on_activate"] --> H["device activate(enable_frames)"]
  H --> I["发送使能帧"]

  J["read()"] --> K["candriver 读取 CAN 帧"]
  K --> L["按 target_receive_headers 分发给 device read(frame)"]

  M["write()"] --> N["每个 device write(frames)"]
  N --> O["按 CAN ID 聚合后发送"]
```

## 4. 插件导出

插件 XML：

```xml
<library path="my_can_device">
  <class name="my_pkg/MyCanDevice"
         type="my_pkg::MyCanDevice"
         base_class_type="RM_hardware_interface::CANDeviceInterface">
    <description>my can device</description>
  </class>
</library>
```

CMake：

```cmake
find_package(rm_candevice_hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)

add_library(my_can_device SHARED src/my_can_device.cpp)
target_link_libraries(my_can_device
  rm_candevice_hardware_interface::can_device_interface)
ament_target_dependencies(my_can_device pluginlib hardware_interface rclcpp)
pluginlib_export_plugin_description_file(
  rm_candevice_hardware_interface my_can_device.xml)
```

源文件：

```cpp
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(my_pkg::MyCanDevice, RM_hardware_interface::CANDeviceInterface)
```

## 5. 在 xacro 中使用

```xml
<ros2_control name="my_can_hardware" type="system">
  <hardware>
    <plugin>RM_hardware_interface/RM_CanDeviceHardwareInterface</plugin>
    <param name="can_port">can0</param>
    <param name="enable_topic">/enable_my_device</param>
    <param name="zero_topic">/zero_my_device</param>
  </hardware>

  <joint name="my_joint">
    <param name="type">my_pkg/MyCanDevice</param>
    <param name="can_id">1</param>
    <param name="target_receive_headers">0x201 0x202</param>
  </joint>
</ros2_control>
```

`target_receive_headers` 在当前源码中按空白切分，不要使用逗号分隔。`0x201,0x202` 会因为 token 中含逗号而解析失败。

`type` 可以写完整插件名。框架内置短名只有：

| 短名 | 实际插件 |
| --- | --- |
| `DM` | `RM_hardware_interface/DMMotor` |
| `DJI` | `RM_hardware_interface/DJIMotor` |

## 6. state/command interface 设计建议

- 对电机，尽量沿用 `position`、`velocity`、`effort`、`temperature`。
- 对 MIT 电机，命令接口可参考 DM：`position_des`、`velocity_des`、`torque_ff`、`kp`、`kd`。
- 对电源类传感器，使用 sensor state interface，不要伪装成 joint。
- 对使能和归零，不建议新增 command interface；复用 `enable_topic` 和 `zero_topic` 更统一。

## 7. 实时性注意

- `read()` 和 `write()` 在控制循环内调用，应避免动态分配、阻塞 IO、复杂日志。
- 命令输出先写入传入的 `frames` map，由硬件接口统一发送。
- 命令帧输出到 `frames` map 后，同 CAN ID 的通用写入会覆盖旧值；除非像 DJI 插件一样显式复用同一帧并填充不同字节，否则应避免一个周期内多个设备输出同 ID。
- `send_peer_times` 可用于降低单设备发送频率，DJI/DM 插件已支持该参数。

## 8. 最小开发步骤

1. 定义设备参数：`can_id`、控制模式、上下限、反向、减速比等。
2. 在 `on_init` 解析参数并校验范围。
3. 在 `export_state_interfaces`/`export_command_interfaces` 暴露接口。
4. 在 `read` 解析反馈帧，更新内部 state 变量。
5. 在 `write` 根据命令变量打包 CAN 帧。
6. 实现 `enable/disable/zero/get_disable_frames`。
7. 写插件 XML、CMake、`PLUGINLIB_EXPORT_CLASS`。
8. 写一个最小 xacro + launch，用 vcan 或 Sland CAN 做 smoke test。若要先验证现成 DJI 链路，可直接参考 `rm26_single_3508_pid_demo` 的单电机 xacro、controller YAML 和 launch。
