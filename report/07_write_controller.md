# 07 如何编写 controller

本章说明如何在本工程中编写 ros2_control controller。Jazzy 中普通 controller 和链式 controller 的写法不同，工程内多数自研控制器是链式 controller。

## 官方参考

| 主题 | 官方文档 |
| --- | --- |
| 编写新的 ros2_control controller | <https://control.ros.org/jazzy/doc/ros2_controllers/doc/writing_new_controller.html> |
| controller chaining / cascade control | <https://control.ros.org/jazzy/doc/ros2_control/controller_manager/doc/controller_chaining.html> |
| controller_manager、spawner 与生命周期 | <https://control.ros.org/jazzy/doc/ros2_control/controller_manager/doc/userdoc.html> |
| ROS 2 pluginlib 插件系统 | <https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Pluginlib.html> |

本章的最小代码骨架应先满足上述 Jazzy 官方接口要求，再叠加本工程的参数、链式 reference interface 和控制链约定。

## 1. 选择 ControllerInterface 还是 ChainableControllerInterface

| 场景 | 基类 |
| --- | --- |
| 控制器直接订阅 topic/action/service，直接写硬件 command interface | `controller_interface::ControllerInterface` |
| 控制器要被上游 controller 驱动，或要给下游 controller 输出 reference interface | `controller_interface::ChainableControllerInterface` |

`ChainableControllerInterface::update()` 在 Jazzy 中是 final，不能重写。应实现：

```cpp
controller_interface::return_type update_reference_from_subscribers(
  const rclcpp::Time & time,
  const rclcpp::Duration & period) override;

controller_interface::return_type update_and_write_commands(
  const rclcpp::Time & time,
  const rclcpp::Duration & period) override;

bool on_set_chained_mode(bool chained_mode) override;

std::vector<hardware_interface::CommandInterface>
on_export_reference_interfaces() override;
```

## 2. 最小普通 controller

```cpp
class MyController : public controller_interface::ControllerInterface {
public:
  controller_interface::CallbackReturn on_init() override;

  controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;

  controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;

  controller_interface::return_type update(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;
};
```

普通 controller 在 `command_interface_configuration()` 中声明要 claim 的硬件命令接口，在 `state_interface_configuration()` 中声明读取的状态接口。

## 3. 最小链式 controller

```cpp
class MyChainableController
  : public controller_interface::ChainableControllerInterface {
public:
  controller_interface::CallbackReturn on_init() override;

  controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;

  controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;

  std::vector<hardware_interface::CommandInterface>
  on_export_reference_interfaces() override;

  controller_interface::return_type update_reference_from_subscribers(
    const rclcpp::Time &, const rclcpp::Duration &) override;

  controller_interface::return_type update_and_write_commands(
    const rclcpp::Time &, const rclcpp::Duration &) override;

  bool on_set_chained_mode(bool chained_mode) override;
};
```

链式 controller 一般有两类接口：

- 自己导出的 reference interface：供上游写入。
- 自己 claim 的 command interface：写给下游 controller 或真实硬件。

## 4. pluginlib 导出

插件 XML：

```xml
<library path="my_controller">
  <class name="my_pkg/MyController"
         type="my_pkg::MyController"
         base_class_type="controller_interface::ControllerInterface">
    <description>my controller</description>
  </class>
</library>
```

链式 controller 的 `base_class_type` 使用：

```xml
base_class_type="controller_interface::ChainableControllerInterface"
```

CMake：

```cmake
pluginlib_export_plugin_description_file(controller_interface my_controller.xml)
```

源文件：

```cpp
PLUGINLIB_EXPORT_CLASS(my_pkg::MyController, controller_interface::ControllerInterface)
```

或：

```cpp
PLUGINLIB_EXPORT_CLASS(my_pkg::MyChainableController,
  controller_interface::ChainableControllerInterface)
```

## 5. 参数配置

本工程大量使用 `generate_parameter_library`。常见模式：

1. 在 `src/<controller>.yaml` 定义参数 schema。
2. CMake 调用 `generate_parameter_library(...)`。
3. `on_init()` 创建 `ParamListener`。
4. `on_configure()` 读取并校验参数。

好处是参数有类型、默认值、范围校验和生成的 C++ 结构体。

## 6. controller_manager 配置

```yaml
controller_manager:
  ros__parameters:
    update_rate: 1000
    my_controller:
      type: my_pkg/MyController

my_controller:
  ros__parameters:
    joints: [joint1, joint2]
```

启动：

```bash
ros2 run controller_manager spawner my_controller --param-file config/ros2_controllers.yaml
```

## 7. 本工程已有控制器模式

| 控制器 | 插件名 | 基类 | 用途 |
| --- | --- | --- | --- |
| `RMMitController` | `RM_hardware_interface/RMMitController` | `ChainableControllerInterface` | 链式机械臂 MIT/重力/阻抗控制 |
| `rm_joint_trajectory_controller` | `rm_joint_trajectory_controller/JointTrajectoryController` | `ControllerInterface` | 轨迹控制，支持 `command_prefix` |
| `RMHalfDifferentialEffortController` | `RM_hardware_interface/RMHalfDifferentialEffortController` | `ChainableControllerInterface` | 末端 roll/pitch 差动解耦 |
| `RMSpeedEffortController` | `RM_hardware_interface/RMSpeedEffortController` | `ChainableControllerInterface` | 速度 PID 输出 effort |
| `RMChasisPowerController` | `RM_hardware_interface/RMChasisPowerController` | `ChainableControllerInterface` | 底盘限功率链式控制 |
| `RMZeroSpeedPositionController` | `RM_hardware_interface/RMZeroSpeedPositionController` | `ChainableControllerInterface` | 图传 pitch 位置/速度控制 |
| `RMRemotePitchController` | `RM_hardware_interface/RMRemotePitchController` | `ControllerInterface` | 遥控图传 pitch |

## 8. 编写 checklist

1. 选择普通或链式基类。
2. 设计 state/command/reference interface 的完整名称。
3. 设计参数 schema，明确默认值和数组长度约束。
4. 在 `on_configure` 中读取参数并检查接口数量。
5. 在 `on_activate` 清零命令缓存，避免旧命令输出。
6. 在 `update_and_write_commands` 或 `update` 中避免阻塞、动态分配和高频日志。
7. 写插件 XML、CMake 导出、测试 launch。
8. 用 `ros2 control list_controllers`、`list_hardware_interfaces` 验证接口 claim 状态。

## 9. 容易写错的点

- 链式 controller 不应继承普通 `ControllerInterface`。
- `ChainableControllerInterface` 不应重写 `update()`。
- 链式 controller 通常要实现 `on_set_chained_mode(bool)`，在切换链式/非链式模式时清理订阅输入或内部 reference。
- `INDIVIDUAL` 接口配置应写完整接口名，例如 `joint1/position`。
- controller 类型要写插件 XML 中的 `class name`，不是 C++ 类型名。
- 链式控制器激活顺序要按链路处理，复杂链路可使用 `spawner --activate-as-group`。
