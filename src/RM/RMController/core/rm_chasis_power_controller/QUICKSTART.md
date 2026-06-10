# 参数拟合控制器 - 快速开始指南

## 概述

参数拟合控制器实现了在线RLS（递推最小二乘法）算法，用于实时拟合电机功率模型参数。

**支持两种输入模式**：
1. **正弦波模式** (input_mode=0): 自动生成正弦波力矩
2. **外部Topic模式** (input_mode=1): 订阅Float64消息接收力矩命令

## 快速开始

### 1. 启动测试环境

```bash
ros2 launch rm_chasis_power_controller test_param_fit.launch.py
```

这个命令会：
- 启动模拟机器人（mock hardware）
- 启动controller_manager
- 激活两个拟合控制器实例（正弦波和外部Topic模式）

### 2. 观察正弦波模式的拟合结果

在另一个终端中，订阅拟合参数：

```bash
# 监控所有拟合结果
watch -n 0.5 "ros2 topic echo --once /param_fit_controller_sine/param_k1 && \
              ros2 topic echo --once /param_fit_controller_sine/param_k2 && \
              ros2 topic echo --once /param_fit_controller_sine/param_alpha"
```

或分别订阅：

```bash
ros2 topic echo /param_fit_controller_sine/param_k1
```

### 3. 测试外部Topic模式

#### 方式1：发送常数力矩

```bash
ros2 topic pub /test_torque_command std_msgs/msg/Float64 '{data: 5.0}'
```

#### 方式2：运行自动化测试脚本

```bash
python3 test/param_fit/test_param_fit_controller.py
```

此脚本会：
- 自动发送三角波形力矩
- 实时显示拟合进度
- 生成测试总结

### 4. 测试参数清零

```bash
# 清零正弦波模式的拟合器
ros2 service call /param_fit_controller_sine/reset_fit std_srvs/srv/Empty

# 清零外部模式的拟合器
ros2 service call /param_fit_controller_external/reset_fit std_srvs/srv/Empty
```

## 配置说明

### 参数文件位置

- **正弦波配置**: `test/param_fit/config/param_fit_sine.yaml`
- **外部Topic配置**: `test/param_fit/config/param_fit_external.yaml`

### 关键参数

```yaml
# 电机配置
motor_name: "motor_joint"  # 要控制的电机名称

# 初始参数值
initial_k1: 1.0e-5         # 转速损耗系数初值
initial_k2: 0.1            # 力矩损耗系数初值
initial_alpha: 1.0e-3      # 静态损耗初值

# 正弦波模式参数（仅当input_mode=0时使用）
sine_amplitude: 5.0        # 幅度 (N·m)
sine_frequency: 1.0        # 频率 (Hz)
sine_offset: 0.0           # 直流偏置 (N·m)

# RLS算法参数
rls_lambda: 0.99           # 遗忘因子（0.99=1%遗忘）
rls_initial_p: 100.0       # 初始协方差矩阵

# 输入模式
input_mode: 0              # 0=正弦波，1=外部Topic
torque_command_topic: "~/torque_command"  # 外部Topic名称
```

## 理论背景

### 拟合模型

$$P_{total} = k_1\omega^2 + k_2\tau_{state}^2 + \alpha + \omega \cdot \tau_{ref}$$

其中：
- $\omega$: 电机角速度 (rad/s)
- $\tau_{state}$: 电机力矩反馈 (N·m)
- $\tau_{ref}$: 力矩参考命令 (N·m)
- $P_{total}$: 总输入功率 (W)

### RLS算法

拟合实际模型：$P - \omega\tau = k_1\omega^2 + k_2\tau^2 + \alpha$

**更新规则**：
1. 计算增益: $K = \frac{P\phi}{\lambda + \phi^TP\phi}$
2. 更新参数: $\theta = \theta + K(y - \phi^T\theta)$
3. 更新协方差: $P = \frac{1}{\lambda}(P - K\phi^TP)$

## 监测信息

### 发布的Topics

| Topic | 类型 | 说明 |
|-------|------|------|
| `{controller}/param_k1` | Float32 | 拟合参数k1 |
| `{controller}/param_k2` | Float32 | 拟合参数k2 |
| `{controller}/param_alpha` | Float32 | 拟合参数alpha |
| `{controller}/fit_error` | Float32 | 当前拟合误差 |
| `{controller}/motor_velocity` | Float32 | 电机速度 (rad/s) |
| `{controller}/motor_effort` | Float32 | 电机力矩 (N·m) |
| `{controller}/command_effort` | Float32 | 下发力矩命令 |
| `{controller}/power_measured` | Float32 | 实测功率 (W) |
| `{controller}/power_estimated` | Float32 | 预估功率 (W) |

### 控制器命名约定

- **正弦波模式**: `/param_fit_controller_sine`
- **外部模式**: `/param_fit_controller_external`

### 查看完整的topic列表

```bash
ros2 topic list | grep param_fit
```

## 常见问题

### Q: 参数为什么不收敛？

**A**: 可能的原因：
1. 输入信号不够丰富（缺乏足够的激励）
2. 初始参数值与真实值差距太大
3. RLS遗忘因子lambda设置不当
4. 没有功率反馈信息

### Q: 如何调整拟合速度？

**A**: 调整`rls_lambda`参数：
- `lambda`越小，遗忘越快，收敛越慢，对新数据敏感度高
- `lambda`越接近1.0，遗忘越慢，收敛越快，历史数据影响大

### Q: 正弦波和外部Topic模式的区别？

**A**:
- **正弦波模式**: 适合离线快速拟合，输入可控且周期性
- **外部模式**: 适合在线拟合，可以根据需要设计输入信号

### Q: 如何切换模式？

**A**: 修改配置文件中的`input_mode`参数并重新启动控制器。

## 进阶用法

### 自定义输入信号

编辑`test_param_fit_controller.py`中的`run_test`方法，修改力矩命令生成方式。

例如生成PRBS（伪随机二值序列）：

```python
import random
tau_cmd = 10.0 if random.random() > 0.5 else -10.0
```

### 连接到真实机器人

1. 修改URDF文件指向真实机器人硬件
2. 调整参数值以匹配实际电机
3. 启动实际的controller_manager而不是模拟器

### 导出拟合结果

订阅参数topics并记录数据用于后续分析：

```bash
ros2 bag record /param_fit_controller_sine/param_k1 \
                /param_fit_controller_sine/param_k2 \
                /param_fit_controller_sine/param_alpha
```

## 性能指标

典型拟合性能（基于模拟测试）：
- **收敛时间**: 5-10秒
- **参数精度**: 相对误差 < 5%
- **计算延迟**: < 1ms
- **发布频率**: 可配置（默认100Hz）

## 相关文档

- [完整技术说明](../Readme.md)
- [测试详细指南](test/param_fit/README.md)
- [API文档](../../include/rm_chasis_power_controller/)

## 支持和反馈

遇到问题？检查以下内容：
1. ROS2和控制器框架是否正确安装
2. 硬件接口是否配置正确
3. 参数文件是否正确加载
4. 查看controller_manager和控制器的日志输出

---

**最后更新**: 2025-12-14
**版本**: 1.0.0
