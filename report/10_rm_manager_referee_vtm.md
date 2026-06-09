# 10 rm_manager、裁判系统与图传

`RMManager-20260609-opensource` 负责把 RoboMaster 裁判系统、图传链路和 ROS 2 控制框架连接起来。报告中的协议描述应以 RoboMaster 官方资料中心当前通信协议 V1.3.0（2026-03-27，审阅日 2026-06-10 核对）为准；若后续版本更新，应重新核对 `cmd_id`、字段长度和 UI/VTM 子协议。本章只描述当前源码实现。

## 1. rm_manager 的两条串口链路

`rm_manager` 默认有两条串口：

| 参数 | 默认值 | 波特率 | 用途 |
| --- | --- | --- | --- |
| `image_port` | `/dev/ttyImage` | 921600 | 图传链路 |
| `referee_port` | `/dev/ttyRef` | 115200 | 裁判系统链路 |

订阅：

```text
~/send_message   rm_message/msg/SendMessage
```

`target=1` 发送到图传串口，`target=2` 发送到裁判系统串口。

状态 topic：

```text
/rm_manager/image_port_status
/rm_manager/referee_port_status
```

## 2. 帧解析

标准协议帧格式：

```text
SOF(0xA5) + data_length + seq + CRC8 + cmd_id + data + CRC16
```

`frame_parser.cpp` 处理半包、粘包、CRC8/CRC16 校验。合法但没有 typed parser 的帧会发布到 `unknown_command`。

图传链路额外兼容旧私有遥控帧 `0xA9 0x53`，解析为 `rm_message/msg/RemoteControl` 并发布到：

```text
/rm_manager/remote_control
```

## 3. typed topics

裁判系统相关 typed topics 包括，实际发布时带节点命名空间前缀，例如 `/rm_manager/game_status`：

```text
game_status, game_result, robot_hp, field_events,
referee_warning, dart_info, robot_status, buffer_heat,
robot_position, robot_buffs, hurt_event, shoot_data,
ammo_allowance, rfid_status, dart_cmd, ground_positions,
radar_mark, sentry_decision, radar_decision,
robot_interaction, map_downlink
```

图传相关 typed topics 同样带 `/rm_manager/` 前缀：

```text
custom_controller
client_custom_command
set_vtm_channel
query_vtm_channel
```

通用调试 topic：

```text
/rm_manager/all_receive_data
/rm_manager/all_messages
/rm_manager/unknown_command
```

## 4. remote_controller

`remote_controller` 默认订阅：

```text
/rm_manager/remote_control
```

默认发布底盘速度：

```text
/mcknum_controller/reference    geometry_msgs/msg/TwistStamped
```

注意：`remote_controller` 源码发布的是 `TwistStamped`，但 v3 `mcknum_controller.use_stamped_vel=false`。当前整机遥控闭环需要把遥控输出和底盘控制器输入对齐：要么把 `mcknum_controller` 改成 stamped 输入，要么增加 `TwistStamped -> Twist` 转接节点/修改 `remote_controller` 输出类型。否则编译和 launch 可以通过，但遥控速度 topic 不会自然进入 v3 底盘控制器。

同时发布：

```text
/enable_chasis
/enable_arm
/remote_controller/button/<NAME>
/remote_controller/wheel_less_400
/remote_controller/wheel_bigger_1600
```

支持的控制源：

- `REMOTE_CHANNEL`：`chanal2 -> linear.x`、`chanal3 -> -linear.y`、`chanal0 -> -angular.z`。
- `KEYBOARD_MOUSE`：键鼠模式，W/S/A/D 平移，鼠标 X 控制 `angular.z`，SHIFT/CTRL 按默认参数作为加速/减速倍率；`KEYB` toggle 后会跳过发布速度。
- bridge topics：外部速度输入，可通过服务或按钮切换。

服务：

```text
/remote_controller/get_current_chassis_control_source
/remote_controller/get_chassis_control_source_list
/remote_controller/set_current_chassis_control_source
```

watchdog 超时后会发布底盘/机械臂 disable 和零速度，避免遥控输入丢失后继续输出。

## 5. rm_ui 与 rm26_ui_hub

`rm_ui` 不直接操作串口。它提供绘图服务，把图形/字符串/删除图层等请求打包为 `SendMessage`，由 `rm_manager` 发送。

常用服务：

```text
~/draw_shape
~/draw_figure
~/delete_layer
~/delete_shape
~/delete_all_layers
~/redraw
```

底层使用 `cmd_id=0x0301`，payload 是：

```text
content_id + sender_id + receiver_id + user_data
```

实际部署必须配置 `sender_id`、`receiver_id` 到 `1..65535`；源码默认值为 `0`，未配置会直接抛错。`sender_topic` 默认是相对 topic `send_message`，v3 示例配置为 `/rm_manager/send_message`。

`rm26_ui_hub` 在整机 launch 中启动多个 UI 节点，用于显示主从臂状态、底盘控制源、能量机关控制、夹爪状态、线条和字符串 topic。

## 6. 自定义控制器状态与 IMU

`rm_custom_controller_state` 订阅 `rm_message/msg/CustomController`，解析 30 字节数据为关节状态、通道和 GPIO，发布：

- `sensor_msgs/msg/JointState`
- 可选底盘 `TwistStamped`
- `~/gpio0_state` 到 `~/gpio7_state`

`rm_custom_controller_imu` 同样消费 `CustomController`，但协议格式不同：首字节区分四元数/位置包和通道/GPIO 包。部署时必须确认图传端发送的数据格式，否则两个节点不能随意混用。

## 7. 与 RoboMaster 官方资料的关系

报告应提醒读者到官方资料核对：

- 通信协议版本号。
- `cmd_id` 列表。
- 每个 data 段长度和位域定义。
- `robot_id`、`sender_id`、`receiver_id` 规则。
- UI 交互 `0x0301` 子内容。
- 图传 VTM `0x0F01/0x0F02`。
- 自定义控制器相关 `0x0302/0x0311`。

官方入口：<https://bbs.robomaster.com/wiki/20204847/811363>

## 8. 已知风险

- README 明确 `rm_manager` 无雷达链路；虽然源码会解析 `radar_mark`、`radar_decision` 等裁判入站 topic，消息定义里也有雷达/小地图相关 msg，但这不是独立雷达串口或完整雷达通信链路。
- 协议结构大量依赖 packed struct、bitfield 和小端行为，跨平台应重新核对。
- `SendMessage.data_length` 发送时实际以 payload size 为准，不应依赖手填长度。
- 标准帧 `seq` 当前固定为 0。
- 串口写入使用异步写，实机上应关注部分写入和串口拥塞情况。
- 同一个合法 `cmd_id` 出现在非预期链路时可能只进入 `unknown_command`。
