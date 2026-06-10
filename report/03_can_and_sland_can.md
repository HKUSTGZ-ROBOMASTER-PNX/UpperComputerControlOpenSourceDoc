# 03 CAN 通信与 Sland CAN

本框架的 hardware interface 只关心 Linux SocketCAN 接口名，例如 `can0`、`can1`。因此当前部署不需要启动额外通信桥接包；读者只需要先把 vcan、Sland CAN、slcan 或原生 USB2CAN 整理成可读写的 `canX`，再把接口名填入 xacro 的 `can_port`。

## 官方参考与工具文档

| 主题 | 文档 |
| --- | --- |
| Linux SocketCAN 内核文档 | <https://docs.kernel.org/networking/can.html> |
| can-utils 上游工具仓库 | <https://github.com/linux-can/can-utils> |

本章中的 `ip link`、`candump`、`cansend`、`slcand` 等命令均围绕 Linux SocketCAN 生态展开。Sland CAN 若在 Linux 下走 SLCAN 或原生 SocketCAN，最终也应先被整理成 `canX` 接口，再交给本工程的 hardware interface 使用。

## 1. 通信接入层定位

controller 和 CAN 设备之间的边界如下：

```mermaid
flowchart LR
  A["ros2_control controller"] --> B["controller_manager"]
  B --> C["RM_CanDeviceHardwareInterface"]
  C --> D["CANDeviceInterface / candriver"]
  D --> E["SocketCAN can0..canN"]
  E --> F{"CAN 来源"}
  F --> G["vcan smoke test"]
  F --> H["Sland CAN / CANable SLCAN"]
  F --> I["原生 SocketCAN USB2CAN"]
  G --> J["无硬件接口验证"]
  H --> K["C620 / DM 电机 CAN 总线"]
  I --> K
```

上层 controller 不应该感知底层是 vcan、Sland CAN 还是原生 USB2CAN。它只通过 ros2_control 的 command/state interface 读写 `position`、`velocity`、`effort` 等抽象量；硬件层再负责把这些抽象量转换成电机 CAN 帧。

## 2. vcan 无硬件验证

vcan 是 Linux 内核中的虚拟 CAN 接口，适合做无硬件 smoke test。它可以验证节点、controller、hardware interface 和 SocketCAN 打开路径是否连通，但不会产生真实电机反馈，也不能代表实车可控。

手动创建一个 `can0`：

```bash
sudo modprobe vcan
sudo ip link add dev can0 type vcan
sudo ip link set can0 up
ip -details link show can0
```

发送和监听测试帧：

```bash
candump can0
cansend can0 123#1122334455667788
```

如果要用真实 Sland CAN 或原生 SocketCAN 替代某个 `canX`，不要同时创建同名 vcan。更稳妥的做法是先删除旧接口，或把真实设备命名为独立接口名后同步修改 xacro 中的 `can_port`。

```bash
sudo ip link set can0 down || true
sudo ip link delete can0 type vcan || true
```

## 3. Sland CAN / USB2CAN 使用

Sland CAN 或类似 USB2CAN 能否直接使用，取决于它在 Linux 下枚举成哪类设备。核心判断是：最终是否能得到 SocketCAN 接口 `canX`。

采购临时 USB2CAN 时，优先选择支持 SLCAN/slcan 固件或模式的 CANable 类模块；不要选择仅 PCAN 模式的版本。采购参考：<https://e.tb.cn/h.R9i2Tk8acoS17TB?tk=uFwRgdj4tdI>，也可以在淘宝搜索“USB转CAN模块 CANable slcan”。该链接仅作为临时采购参考，实际下单时仍以商品页面可选规格为准，确认选择 `slcan`，不要选 `pcan`。

### 路径 A：设备已经是原生 SocketCAN

检查接口：

```bash
ip -details link show type can
lsusb
```

配置 1 Mbps bitrate 并启动：

```bash
sudo ip link set can0 down || true
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
ip -details link show can0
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

用 `slcand` 生成 SocketCAN 接口。常用速率码中 `-s8` 通常对应 1 Mbps；具体表以 `slcand` 或设备说明为准：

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

如果设备只有 PCAN 模式，上面的 `slcand` 路径通常不适用，需要额外 PCAN 驱动或厂商工具链。为了让本文档命令和 SocketCAN 调试流程保持一致，临时 USB2CAN 采购不推荐选择 PCAN 版本。

### 路径 C：多路 Sland CAN

如果有多个 USB2CAN 分别负责底盘、机械臂和图传 pitch，建议固定设备名，避免重插后 `/dev/ttyACM0` 顺序变化。可以用 udev 规则按序列号创建软链接，例如 `/dev/sland_chassis`、`/dev/sland_arm0`，再分别启动为 `can0`、`can2`。

示例：

```bash
sudo slcand -o -c -s8 /dev/sland_chassis can0
sudo slcand -o -c -s8 /dev/sland_arm0 can2
sudo ip link set can0 up
sudo ip link set can2 up
```

## 4. 与整车配置的关系

整机模型通过 `<ros2_control>` 中的 `can_port` 选择接口。v3 demo 默认使用：

| 硬件组 | `can_port` | 内容 |
| --- | --- | --- |
| `chasis_hardware` | `can0` | 四个 C620 底盘轮电机 |
| `supporter_hardware` | `can1` | 当前启用 `image_pitch_motor` |
| `j0j3_hardware` | `can2` | 机械臂 j0-j3 DM MIT 电机 |
| `j4j6end_hardware` | `can3` | 机械臂 j4、末端差动电机、夹爪 |

如果只接一个单电机 demo，就只需要准备对应 demo 中配置的 `can0`。如果在整机 v3 demo 中临时只接一部分 CAN 总线，则没有接入的 `canX` 可能导致硬件初始化或控制器激活失败，需要同步裁剪 xacro 和 controller YAML。

## 5. 调试检查

启动 ROS 2 前先确认接口存在：

```bash
ip -details link show can0
```

确认总线上有电机反馈：

```bash
candump can0
```

常见问题：

- `can0: No such device`：没有创建 vcan，没有启动 `slcand`，或真实 USB2CAN 没有枚举成 SocketCAN。
- `RTNETLINK answers: Device or resource busy`：同名接口已经存在，可能是旧 vcan、旧 `slcand` 或真实设备占用了 `can0`。
- `candump` 没有任何帧：检查电机供电、CANH/CANL、终端电阻、bitrate、电调 ID 和设备模式。
- SLCAN 带宽和实时性通常弱于原生 SocketCAN 或高性能总线桥接，只适合临时替代、单总线调试和低负载 demo，不建议作为最终高负载整机方案。
