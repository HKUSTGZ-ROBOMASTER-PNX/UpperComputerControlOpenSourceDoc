# 04 如何编写 hardware interface

本章说明如何按 ROS 2 Jazzy / ros2_control Jazzy 编写一个新的 hardware interface。若只是新增一种 CAN 设备，优先阅读下一章 `CANDeviceInterface`，通常不需要重写整个 `SystemInterface`。

## 官方参考

| 主题 | 官方文档 |
| --- | --- |
| 编写 ros2_control hardware component | <https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/writing_new_hardware_component.html> |
| ros2_control hardware interface 类型 | <https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/hardware_interface_types_userdoc.html> |
| controller_manager 与 hardware/controller 生命周期 | <https://control.ros.org/jazzy/doc/ros2_control/controller_manager/doc/userdoc.html> |
| ROS 2 pluginlib 插件系统 | <https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Pluginlib.html> |

本章示例以这些 Jazzy 官方文档为基准，再说明本工程现有兼容写法与 `RM_CanDeviceHardwareInterface` 的差异。

## 1. 什么时候需要写新的 SystemInterface

需要新写 `hardware_interface::SystemInterface` 的典型场景：

- 硬件不是 CAN 设备，无法复用 `RM_CanDeviceHardwareInterface`。
- 一个硬件组件内部有特殊同步时序，不能按 CAN 设备插件逐个分发。
- 需要同时管理多个非 CAN 总线、共享内存、串口或 EtherCAT 设备。

如果设备只是“通过 CAN 收发帧，并向 ros2_control 暴露 state/command interface”，应实现 `CANDeviceInterface` 插件，而不是新建 SystemInterface。

## 2. Jazzy 官方写法要点

类继承：

```cpp
class MyHardware : public hardware_interface::SystemInterface {
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;
};
```

`on_init()` 中应先调用基类实现，让 ros2_control 正确保存 `HardwareInfo` 并完成基础初始化：

```cpp
hardware_interface::CallbackReturn MyHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // 从 info_.hardware_parameters、info_.joints/sensors/gpios 中读取配置。
  return hardware_interface::CallbackReturn::SUCCESS;
}
```

常用生命周期：

| 回调 | 责任 |
| --- | --- |
| `on_init` | 读取 `HardwareInfo`、校验 URDF 参数、分配内存 |
| `on_configure` | 打开设备、创建通信资源，但不输出危险命令 |
| `on_activate` | 将硬件置为可控状态，清零命令缓存 |
| `read` | 从硬件读反馈并更新 state interface |
| `write` | 把 controller 命令写到硬件 |
| `on_deactivate` | 失能输出，释放实时控制权 |
| `on_cleanup/on_shutdown/on_error` | 清理资源和错误恢复 |

Jazzy 中官方文档强调，`<ros2_control>` XML 中定义的标准接口可由框架自动创建/导出；需要额外导出 XML 中未列出的接口时，再使用官方扩展钩子。当前 RM 代码直接覆盖 `export_state_interfaces()` / `export_command_interfaces()`，这是工程现有兼容写法，但新写的 Jazzy 示例应优先贴合官方文档风格。

## 3. pluginlib 导出

源文件末尾：

```cpp
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(my_pkg::MyHardware, hardware_interface::SystemInterface)
```

插件 XML：

```xml
<library path="my_hardware">
  <class name="my_pkg/MyHardware"
         type="my_pkg::MyHardware"
         base_class_type="hardware_interface::SystemInterface">
    <description>my hardware</description>
  </class>
</library>
```

CMake：

```cmake
pluginlib_export_plugin_description_file(hardware_interface my_hardware.xml)
```

## 4. URDF / xacro 配置

```xml
<ros2_control name="my_system" type="system">
  <hardware>
    <plugin>my_pkg/MyHardware</plugin>
    <param name="device">/dev/my_device</param>
  </hardware>
  <joint name="joint1">
    <command_interface name="position"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
</ros2_control>
```

所有 `<joint name="...">` 必须在 URDF 中存在。接口完整名是 `joint1/position` 这种形式，controller 使用 `INDIVIDUAL` 配置时必须写完整接口名。

## 5. 编写最小测试

推荐准备一个最小测试包：

- `config/test_robot.urdf.xacro`：只包含一个 joint 和一个 `<ros2_control>`。
- `config/ros2_controller.yaml`：加载 `joint_state_broadcaster` 和一个简单 controller。
- `launch/test.launch.py`：启动 `robot_state_publisher`、`ros2_control_node`、`spawner`。

验证命令：

```bash
ros2 launch my_hardware test.launch.py
ros2 control list_hardware_components
ros2 control list_hardware_interfaces
ros2 control list_controllers
```

## 6. 与本工程的差异

本工程实际硬件接口 `RM_CanDeviceHardwareInterface` 做了更多事情：

- 从 `hardware_info.joints/sensors/gpios` 收集多个设备配置。
- 通过 `type` 参数加载 `CANDeviceInterface` 插件。
- 将每个设备导出的 state/command interface 汇总给 ros2_control。
- 在 `read()` 中按 CAN ID/header 分发收到的帧。
- 在 `write()` 中聚合各设备要发送的 CAN 帧并通过 SocketCAN 发出。
- 通过 `/enable_*` 和 `/zero_*` topic 统一使能/失能/归零。

因此二次开发时优先复用它，而不是复制一份新的 SystemInterface。
