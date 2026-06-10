# rm_candevice_hardware_interface

## RM_CanDeviceHardwareInterface 配置说明

该接口负责加载并管理各类 CAN 设备插件（电机、传感器等），从 `joints/gpios/sensors` 中读取设备配置，参数中必须包含 `type` 指定插件类名。

### hardware 参数
- `can_port`：CAN 网口名称，默认 `can0`。
- `read_all_frames`：`true/false`，读取模式。`true` 读取总线全部帧；`false` 仅读取去重后的帧（默认）。
- `enable_topic`：使能 topic 名称，默认 `enable`。
- `zero_topic`：置零 topic 名称，默认 `zero`。
- `debug`：`true/false`，开启调试发布（默认 `false`）。

### 设备参数
每个设备需在其参数中包含：
- `type`：设备插件类名，例如 `RM_hardware_interface/DJIMotor`、`RM_hardware_interface/DMMotor` 等。

### 调试话题（当 `debug=true`）
由硬件接口节点名作为前缀发布：
- `<node>/write_time_interval`：写周期时间间隔（s）
- `<node>/read_time_interval`：读周期时间间隔（s）
- `<node>/read_time_use`：读耗时（s）
- `<node>/write_time_use`：写耗时（s）
- `<node>/read_can_frame`：收到的 CAN 帧（RawCan）
- `<node>/write_can_frame`：发送的 CAN 帧（RawCan）

## 链接

```cmake

find_package(rm_candevice_hardware_interface REQUIRED)

# 添加library
add_library(${LibraryName} SHARED
  src/rm_super_cap_interface.cpp
)
# 添加依赖等等
target_link_libraries(${LibraryName}
  rm_candevice_hardware_interface::can_device_interface
)

# 声明 插件
pluginlib_export_plugin_description_file(rm_candevice_hardware_interface ${Pulgin}.xml)

#install
install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(DIRECTORY test/
  DESTINATION share/${PROJECT_NAME}/test
)

install(FILES
  ${Pulgin}.xml
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS ${LibraryName}
  EXPORT export_${LibraryName}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_libraries(${LibraryName})
ament_export_targets(export_${LibraryName})

```