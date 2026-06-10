# 电机参数配置说明（RM CAN Device Hardware Interface）

该目录下包含 DM 电机与 DJI 电机的硬件接口实现。使用前需在硬件配置（如 ros2_control 的 yaml）中按下表填写参数。

## DM 电机（`dm_motor_interface`）

必填参数：
- `can_id`：0–15，控制与反馈用的从站 ID。
- `master_id` 或 `MST_ID`：1–15，反馈帧来源的主站 ID。
- `control_model`：`MIT` / `position` / `velocity` / `effort`（大小写不敏感，P/V/E 亦可）。决定指令打包方式。
- 限幅：
  - `max_position` / `min_position`（rad）
  - `max_velocity` / `min_velocity`（rad/s）
  - 若 `control_model=MIT`：`max_torque` / `min_torque`（Nm），`max_kp` / `min_kp`，`max_kd` / `min_kd`
  - 若 `control_model=EFFORT`：`max_torque` / `min_torque`

可选参数：
- `reverse`：`true/false`，反转位置、速度、力矩的正方向，默认 `false`。
- `synchronousbelt_ratio`：同步带或减速器传动比，存在则自动做位置/速度/力矩换算。
- `synchronousbelt_efficiency`：传动效率系数，默认 1.0。
- 温度保护（单位：°C）：
  - `max_motor_temperature`：电机线圈最高温度，默认 80.0。
  - `max_mos_temperature`：MOS 最高温度，默认 80.0。
- 速度滤波（离散一阶低通，固定系数，二选一）：
  - `velocity_lpf_alpha`：滤波系数 ∈(0,1]，数值越大响应越快；优先使用。
  - 或 `velocity_lpf_cutoff_hz` + `velocity_lpf_sample_hz`：按 `alpha = 1 - exp(-2π fc / fs)` 计算一次；若任一缺失或非法则关闭。

状态接口（始终导出）：  
- `position`，`velocity`，`effort`，`temperature`，`temperature_rotor`，`error_label`

命令接口（随 `control_model` 变化）：  
- MIT：`position_des`，`velocity_des`，`torque_ff`，`kp`，`kd`  
- VELOCITY：`velocity`  
- POSITION：`position`，`velocity`  
- EFFORT：`effort`

启动帧会自动根据 `control_model` 选择 CAN ID，内部已封装使能/失能/清错/存零点帧。

## DJI 电机（`dji_motor_interface`）

必填参数：
- `motor_type`：`GM6020` / `C610` / `C620`。
- `can_id`：1–8。

可选参数：
- `reduction_ratio`：减速比；未填则按电机类型使用默认值（GM6020=1.0，C610=36.0，C620=3591/187）。
- `offset`：机械零点偏移（rad），默认 0。
- `init_pos`：上电初始位置（rad），默认 0。
- `torque_constant`：力矩常数 Nm/A；未填按电机类型设默认。
- 速度滤波（离散一阶低通，固定系数，二选一）：
  - `velocity_lpf_alpha`：滤波系数 ∈(0,1]；优先使用。
  - 或 `velocity_lpf_cutoff_hz` + `velocity_lpf_sample_hz`：由 fc、采样频率 fs 计算 alpha；缺失/非法则关闭。
- `reverse`：反转位置、速度、力矩方向，默认 `false`。
- `reverse_effort`：仅反转力矩/电流符号，默认 `false`。
- `current_control`：`true` 时 command 接口为电流；`false` 时接口为力矩并自动转换为电流，默认 `false`。
- `no_skip`：`true` 时 允许电机位置都反馈临时超出反馈范围以防止跳变
- 温度保护（单位：°C）：
  - `max_motor_temperature`：电机最高温度，默认 80.0。若该型号无温度反馈，保护将自动关闭。

## XML 示例（ros2_control 片段）

```xml
<ros2_control name="test_robot_control" type="system">
  <hardware>
    <plugin>RM_hardware_interface/RM_CanDeviceHardwareInterface</plugin>
    <param name="can_port">can0</param>
    <param name="enable_topic">enable_topic</param>
    <param name="zero_topic">zero</param>
    <param name="debug">true</param>
  </hardware>

  <joint name="dm_joint_1">
    <param name="type">RM_hardware_interface/DMMotor</param>
    <param name="control_model">MIT</param>
    <param name="can_id">0x02</param>
    <param name="master_id">0x01</param>
    <param name="reverse">false</param>
    <param name="synchronousbelt_ratio">2.0</param>
    <param name="synchronousbelt_efficiency">0.9</param>
    <param name="velocity_lpf_alpha">0.3</param>
    <!-- 或使用频率法 -->
    <!-- <param name="velocity_lpf_cutoff_hz">30.0</param> -->
    <!-- <param name="velocity_lpf_sample_hz">1000.0</param> -->
    <param name="max_position">3.14</param>
    <param name="min_position">-3.14</param>
    <param name="max_velocity">50.0</param>
    <param name="min_velocity">-50.0</param>
    <param name="max_torque">6.0</param>
    <param name="min_torque">-6.0</param>
    <param name="max_kp">50.0</param>
    <param name="min_kp">0.0</param>
    <param name="max_kd">2.0</param>
    <param name="min_kd">0.0</param>
    <param name="max_motor_temperature">80.0</param>
    <param name="max_mos_temperature">80.0</param>
  </joint>

  <joint name="dji_joint_1">
    <param name="type">RM_hardware_interface/DJIMotor</param>
    <param name="motor_type">GM6020</param>
    <param name="can_id">1</param>
    <param name="reduction_ratio">1.0</param> <!-- 可省略，默认由 motor_type 决定 -->
    <param name="offset">0.0</param>
    <param name="init_pos">0.0</param>
    <param name="torque_constant">0.741</param> <!-- 可省略 -->
    <param name="velocity_lpf_alpha">0.3</param> <!-- 可选，或使用 cutoff+sample -->
    <!-- <param name="velocity_lpf_cutoff_hz">30.0</param> -->
    <!-- <param name="velocity_lpf_sample_hz">1000.0</param> -->
    <param name="reverse">false</param>
    <param name="reverse_effort">false</param>
    <param name="current_control">false</param>
    <param name="max_motor_temperature">80.0</param>
  </joint>
</ros2_control>
```

> 提示：如果 IDE 仍提示 `vel_lpf_*` 未定义，确认使用的头文件为工作区 `core/.../include/.../dm_motor_interface.hpp` 而非安装产物 `install/...`。清理旧 build/install 目录或重建编译数据库可解决跳转错误。 
