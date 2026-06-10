# 参数拟合控制器测试

本目录包含参数拟合控制器的完整测试套件。

## 文件说明

### 配置文件 (`config/`)

- **test_robot.urdf**: 机器人描述文件，定义了具有单个电机的机器人模型
- **ros2_controller.yaml**: ROS2控制器管理器配置
- **param_fit_sine.yaml**: 正弦波模式的参数配置
- **param_fit_external.yaml**: 外部Topic模式的参数配置

### Launch文件 (`launch/`)

- **test_param_fit.launch.py**: 启动参数拟合控制器的Launch文件

### 测试脚本

- **test_param_fit_controller.py**: Python集成测试脚本，测试外部Topic模式
- **test_rls_fitter.cpp**: C++单元测试，测试RLS拟合算法

## 运行测试

### 1. C++ 单元测试

```bash
cd /home/pnx/code/RMController
colcon test --packages-select rm_chasis_power_controller --ctest-args tests
```

### 2. Python 集成测试

#### 2.1 启动控制器

```bash
ros2 launch rm_chasis_power_controller test_param_fit.launch.py
```

#### 2.2 在另一个终端运行测试脚本

```bash
python3 /home/pnx/code/RMController/core/rm_chasis_power_controller/test/param_fit/test_param_fit_controller.py
```

### 3. 手动测试

#### 3.1 启动控制器

```bash
ros2 launch rm_chasis_power_controller test_param_fit.launch.py
```

#### 3.2 订阅拟合参数（正弦波模式）

```bash
# 订阅k1参数
ros2 topic echo /param_fit_controller_sine/param_k1

# 订阅k2参数
ros2 topic echo /param_fit_controller_sine/param_k2

# 订阅alpha参数
ros2 topic echo /param_fit_controller_sine/param_alpha

# 订阅拟合误差
ros2 topic echo /param_fit_controller_sine/fit_error

# 订阅电机状态
ros2 topic echo /param_fit_controller_sine/motor_velocity
ros2 topic echo /param_fit_controller_sine/motor_effort
```

#### 3.3 测试外部Topic模式

```bash
# 发送力矩命令（三角波）
ros2 topic pub /test_torque_command std_msgs/msg/Float64 '{data: 5.0}'

# 订阅外部模式的拟合结果
ros2 topic echo /param_fit_controller_external/param_k1
```

## 测试场景

### 测试1：正弦波参数拟合

**配置**: `param_fit_sine.yaml`
- 输入模式：正弦波（5.0 N·m幅度，1.0 Hz频率）
- 期望行为：控制器自动生成正弦波力矩，并持续拟合参数
- 验证：
  - 观察k1, k2, alpha值是否随时间递推收敛
  - 观察拟合误差是否逐渐减小
  - 观察电机速度和力矩反馈

### 测试2：外部Topic输入拟合

**配置**: `param_fit_external.yaml`
- 输入模式：外部Topic（`/test_torque_command`）
- 期望行为：订阅外部力矩命令，根据外部输入进行拟合
- 验证：
  - 订阅Topic并发送不同的力矩值
  - 观察参数拟合结果
  - 对比与正弦波模式的差异

### 测试3：参数重置服务

```bash
# 调用清零服务
ros2 service call /param_fit_controller_sine/reset_fit std_srvs/srv/Empty
```

- 期望行为：参数重置为初值，拟合重新开始
- 验证：调用服务后k1, k2, alpha应该回到初始值

### 测试4：模式切换

- 同时运行两个控制器实例（正弦波和外部Topic）
- 观察两者的拟合结果差异
- 验证配置切换功能

## 输出说明

### Published Topics

| Topic | 类型 | 含义 |
|-------|------|------|
| `~/param_k1` | Float32 | 拟合参数k1 |
| `~/param_k2` | Float32 | 拟合参数k2 |
| `~/param_alpha` | Float32 | 拟合参数alpha |
| `~/fit_error` | Float32 | 当前拟合误差 |
| `~/motor_velocity` | Float32 | 电机速度（rad/s） |
| `~/motor_effort` | Float32 | 电机力矩（N·m） |
| `~/command_effort` | Float32 | 下发力矩命令 |
| `~/power_measured` | Float32 | 实测功率（W） |
| `~/power_estimated` | Float32 | 预估功率（W） |

### Subscribed Topics

| Topic | 类型 | 说明 |
|-------|------|------|
| `~/torque_command` | Float64 | 外部力矩命令（仅external模式） |

### Services

| Service | 类型 | 说明 |
|---------|------|------|
| `~/reset_fit` | Empty | 清零拟合器，重新开始 |

## 预期结果

### 正弦波模式
- k1应该逐渐收敛到约 1.0e-5 ~ 1.0e-4 范围
- k2应该逐渐收敛到约 0.05 ~ 0.20 范围
- alpha应该逐渐收敛到约 1.0e-3 ~ 5.0e-3 范围
- 拟合误差应该逐渐减小

### 外部Topic模式
- 可以通过发送不同的力矩值测试拟合
- 参数收敛速度可能更快（因为可以设计特定的输入）

## 故障排除

### 问题：Topics不发布数据

**解决**：
1. 确认控制器已激活：`ros2 control list_controllers`
2. 检查Topics是否存在：`ros2 topic list | grep param_fit`
3. 查看控制器日志：`ros2 node info /param_fit_controller_sine`

### 问题：控制器无法激活

**解决**：
1. 检查硬件接口是否可用
2. 查看controller_manager日志
3. 确认URDF中的接口定义正确

### 问题：参数不收敛

**解决**：
1. 检查初始参数值是否合理
2. 调整RLS遗忘因子（lambda）
3. 确认是否有功率反馈（power state interface）
4. 检查输入信号是否足够丰富

## 参考资料

- RLS算法理论：参考Readme中的公式
- 功率模型：$P = k_1\omega^2 + k_2\tau^2 + \alpha + \omega \cdot \tau$
- 测试框架：ROS2 control + Google Test
