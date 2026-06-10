# 03 ecat2can 与 Sland CAN

本框架的硬件接口只关心 Linux SocketCAN 接口名，例如 `can0`。因此 ecat2can、vcan、Sland CAN、slcan、原生 USB2CAN 都可以理解为“如何在 Linux 里提供一个可读写的 `canX`”。

## 官方参考与工具文档

| 主题 | 文档 |
| --- | --- |
| Linux SocketCAN 内核文档 | <https://docs.kernel.org/networking/can.html> |
| can-utils 上游工具仓库 | <https://github.com/linux-can/can-utils> |

本章中的 `ip link`、`candump`、`cansend`、`slcand` 等命令均围绕 Linux SocketCAN 生态展开。Sland CAN 若在 Linux 下走 SLCAN 或原生 SocketCAN，最终也应先被整理成 `canX` 接口，再交给本工程的 hardware interface 使用。

## 1. ecat2can 的作用

`src/ecat_interface/core/application/rm_ecat2can` 负责 EtherCAT 与 CAN 的桥接：

```mermaid
flowchart LR
  A["ros2_control hardware"] --> B["SocketCAN can0..can7"]
  B --> C["rm_ecat2can"]
  C --> D["EtherCAT PDO"]
  D --> E["EtherCAT-CAN 从站"]
  E --> F["物理 CAN"]
```

核心结构在 `core/application/rm_ecat2can/include/rm_ecat2can/rm_ecat2can.hpp` 中定义：每个 PDO 包最多承载 17 帧 CAN，包含 `command`、`frame_count`、`can_channel`、11-bit `std_id`、`dlc` 和 8 字节数据。核心桥接逻辑在 `core/application/rm_ecat2can/src/rm_ecat2can/rm_ecat2can_slave.cpp`：

- `updateWrite()`：从本机 SocketCAN 口读取帧，写入 EtherCAT RxPDO。
- `updateRead()`：从 EtherCAT TxPDO 读取帧，再发回对应 SocketCAN 口。
- `can_ports` 与 `channels` 决定本机 `canX` 和 EtherCAT 从站通道的映射。

## 2. vcan 默认部署

仓库提供 `script/vcan_manager.sh` 和 `script/vcan_manager.service`，用于创建 `can0..can7` 的 vcan 接口。`service/ecat2can.service` 依赖 `vcan_manager.service`。

手动测试：

```bash
sudo modprobe vcan
sudo ip link add dev can0 type vcan
sudo ip link set can0 up
candump can0
cansend can0 123#1122334455667788
```

vcan 不需要 bitrate，它只是在主机内核中提供虚拟 CAN 总线。真实机器人上，vcan 只是上位机侧接口，物理 CAN 由 EtherCAT-CAN 从站转发。

如果使用 Sland CAN 或原生 SocketCAN 直接替代某个 `canX`，不要同时启动会创建同名接口的 `vcan_manager`，否则 `can0..can7` 可能与真实设备冲突。更稳妥的做法是关闭 vcan manager，或把真实设备命名为 `can10` 等独立名称后同步修改 xacro 中的 `can_port`。

## 3. ecat2can 启动

单从站配置：

```bash
source /opt/ros/jazzy/setup.bash
source ~/rm26_ecat_ws/install/setup.bash
ros2 launch rm_ecat2can launch.py
```

systemd 方式启动时，`service/install.sh` 会写入 `/etc/default/ecat2can`；`service/ecat2can.launch.sh` 优先读取 `ECAT2CAN_INSTALL_DIR` 和 `ECAT2CAN_LOG_DIR`，再 source 对应工作区。

双从站配置：

```bash
ros2 launch rm_ecat2can dual_launch.py
```

关键配置位于：

- `core/application/rm_ecat2can/config/master_config.yaml`
- `core/application/rm_ecat2can/config/dual_master_config.yaml`

需要根据实机修改：

| 配置 | 含义 |
| --- | --- |
| `bus_name` | EtherCAT 网卡名，如 `enp2s0` |
| `slave_names` / `slave_addresses` | EtherCAT 从站名称与地址 |
| `can_ports` | 本机 SocketCAN 接口名，如 `can0..can3` |
| `channels` | EtherCAT-CAN 从站上的物理 CAN 通道号 |
| `communicate_rate` | 通信循环频率，`-1` 表示尽可能快 |
| `thread_priority` | 通信线程实时优先级 |

systemd 安装脚本在 `service/install.sh`。迁移到新机器时优先重新运行安装脚本；如果只调整路径，则修改 `/etc/default/ecat2can` 中的 `ECAT2CAN_INSTALL_DIR` 和 `ECAT2CAN_LOG_DIR`。

## 4. Sland CAN 临时代替路径

Sland CAN 或类似 USB2CAN 能否直接使用，取决于它在 Linux 下枚举成哪类设备。核心判断是：最终是否能得到 SocketCAN 接口 `canX`。

### 路径 A：设备已经是原生 SocketCAN

检查：

```bash
ip -details link show type can
lsusb
```

配置 bitrate 并启动：

```bash
sudo ip link set can0 down || true
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
candump can0
```

然后在 xacro 中保持或修改：

```xml
<param name="can_port">can0</param>
```

### 路径 B：设备枚举为串口 SLCAN

检查串口：

```bash
ls -l /dev/ttyACM* /dev/ttyUSB*
```

用 `slcand` 生成 SocketCAN 接口。常用速率码中 `-s8` 通常对应 1 Mbps；具体表以 `slcand`/设备说明为准：

```bash
sudo modprobe slcan
sudo slcand -o -c -s8 /dev/ttyACM0 can0
sudo ip link set can0 up
ip -details link show can0
candump can0
```

发送测试帧：

```bash
cansend can0 123#1122334455667788
```

关闭：

```bash
sudo ip link set can0 down
sudo pkill -f "slcand.*can0"
```

### 路径 C：多路 Sland CAN

如果有多个 USB2CAN 分别负责底盘、机械臂和图传 pitch，建议固定设备名，避免重插后 `/dev/ttyACM0` 顺序变化。可以用 udev 规则按序列号创建软链接，例如 `/dev/sland_chassis`、`/dev/sland_arm0`，再分别启动为 `can0`、`can2`。

## 5. 与整机配置的关系

v3 整机 xacro 默认使用 `can0..can3`。如果只接入一个 Sland CAN 做局部测试，可以修改对应 `<ros2_control>` 的 `can_port`，或只启动最小测试 launch。例如只测试 DJI 电机，可参考 `rm_candevice_hardware_interface/test/dji/launch/test.dji.launch.py`。

## 6. 风险与限制

- ecat2can 每轮每从站最多转发 17 帧，超出会丢。
- ecat2can 当前使用标准 11-bit CAN ID；扩展帧不应默认假设可用。
- `candriver` 会尝试把接口置 UP，但不会为真实 CAN/slcan 设置 bitrate。
- vcan 只能验证软件链路，不能验证物理电机反馈。
- SLCAN 带宽和实时性通常低于 PCIe/原生 SocketCAN 或 EtherCAT-CAN，不适合最终高负载整机控制，只适合临时替代或单总线调试。
