# arm_gravity_identification

`arm_gravity_identification` 是一个 ROS2 `ament_python` 包，用静态关节数据拟合 URDF 中指定 link 的质量和质心参数，输出一个用于重力补偿的等效 URDF。

该包只拟合重力项，不辨识完整动力学参数。核心算法代码不依赖 ROS2；ROS2 节点只负责读取 `generate_parameter_library_py` 生成的参数、调用核心流程并打印结果。

## 输入与输出

输入：

- 一个 CSV 文件，包含 active joints 的 position、velocity、effort。
- 一个 URDF 文件。
- 一组 ROS2 参数，指定 active joints、frozen joints、需要优化的 links、边界、正则和优化器选项。

输出：

- `output_urdf_path` 指定的 URDF 文件，例如 `/tmp/identified_gravity.urdf`。

输出 URDF 只更新 `optimized_link_names` 中 link 的：

- `<inertial><mass value="..."/>`
- `<inertial><origin xyz="..."/>`

默认不修改 `<inertia>`，因为静态重力数据无法辨识旋转惯量。

## CSV 格式

CSV 必须包含：

```text
time_sec
stamp_sec
<joint_name>/position
<joint_name>/velocity
<joint_name>/effort
```

示例：

```csv
time_sec,stamp_sec,j1/position,j1/velocity,j1/effort,j2/position,j2/velocity,j2/effort
0.00,1770000000.00,0.10,0.001,0.42,-0.20,0.002,0.18
```

读取顺序不依赖 CSV 列顺序，而是严格使用参数 `active_joint_names` 的顺序。

单位约定：

- position: rad
- velocity: rad/s
- effort: N*m

## 使用方式

构建：

```bash
colcon build --packages-select arm_gravity_identification
source install/setup.bash
```

运行：

```bash
ros2 run arm_gravity_identification arm_gravity_identification_node --ros-args \
  --params-file /path/to/gravity_fit.yaml
```

或：

```bash
ros2 launch arm_gravity_identification arm_gravity_identification.launch.py \
  params_file:=/path/to/gravity_fit.yaml
```

参数文件示例：

```yaml
arm_gravity_identification:
  ros__parameters:
    input_csv_path: "/tmp/static_samples.csv"
    input_csv_paths: ["__none__"]
    input_urdf_path: "/tmp/robot.urdf"
    output_urdf_path: "/tmp/identified_gravity.urdf"

    active_joint_names: ["j1", "j2", "j3"]
    frozen_joint_names: ["__none__"]
    frozen_joint_positions: [0.0]
    optimized_link_names: ["link1", "link2", "link3"]

    static_filter_enabled: true
    velocity_abs_threshold: 0.02
    static_window_enabled: true
    static_window_min_duration_sec: 0.3
    static_window_trim_start_sec: 0.2
    static_window_trim_end_sec: 0.0
    static_window_max_gap_sec: 0.0
    static_window_aggregate: "median"
    min_static_sample_count: 4

    torque_bias_enabled: true
    torque_bias_bound_abs: 1.0
    torque_bias_sigma: 0.5

    link1:
      optimize_mass: true
      optimize_com: true
      mass_lower_ratio: 0.7
      mass_upper_ratio: 1.3
      com_delta_lower_xyz: [-0.03, -0.03, -0.03]
      com_delta_upper_xyz: [0.03, 0.03, 0.03]
      sigma_mass_rel: 0.2
      sigma_com_xyz: [0.02, 0.02, 0.02]

    link2:
      optimize_mass: true
      optimize_com: true
      mass_lower_ratio: 0.7
      mass_upper_ratio: 1.3
      com_delta_lower_xyz: [-0.05, -0.05, -0.05]
      com_delta_upper_xyz: [0.05, 0.05, 0.05]
      sigma_mass_rel: 0.2
      sigma_com_xyz: [0.03, 0.03, 0.03]

    link3:
      optimize_mass: true
      optimize_com: true
      mass_lower_ratio: 0.7
      mass_upper_ratio: 1.3
      com_delta_lower_xyz: [-0.03, -0.03, -0.03]
      com_delta_upper_xyz: [0.03, 0.03, 0.03]
      sigma_mass_rel: 0.2
      sigma_com_xyz: [0.02, 0.02, 0.02]
```

`optimized_link_names` 使用 `generate_parameter_library_py` 的 mapped parameter 机制。每个 link 的参数 namespace 必须和 link 名一致。

`input_csv_path` 是单文件输入。需要合并多个采样文件时，设置 `input_csv_paths`，例如：

```yaml
input_csv_paths:
  - "/tmp/static_samples_1.csv"
  - "/tmp/static_samples_2.csv"
  - "/tmp/static_samples_3.csv"
```

当 `input_csv_paths` 不是 `["__none__"]` 时，程序会忽略 `input_csv_path`，按列表顺序读取并拼接样本。

注意：`generate_parameter_library_py` 需要数组默认值带有明确类型。本包用 `["__none__"]` 和 `[0.0]` 表示没有 frozen joints；如果存在 frozen joints，则把这两个参数改成等长数组，例如 `["tool_joint"]` 和 `[0.0]`。`active_joint_names` 和 `optimized_link_names` 必须显式设置。

优化 link 必须能在 Pinocchio 中一对一映射到独立 joint inertia。经过 fixed joint 折叠到父 joint 的 link 不能单独优化，否则优化阶段的 aggregate inertia 无法可靠写回单个 URDF link。

## 数学原理

机械臂动力学为：

```text
M(q) ddq + C(q, dq) dq + g(q) = tau
```

静态采样时近似满足：

```text
dq = 0
ddq = 0
```

因此：

```text
g(q) ~= tau
```

对每个静态样本，程序用完整 URDF 和 Pinocchio 计算：

```text
tau_pred = g_active(q; p) + b
```

其中：

- `p` 是被优化 link 的质量和质心。
- `b` 是可选的 active joint 常量力矩偏置，只参与拟合，不写回 URDF。
- `g_active` 是从完整模型 gravity torque 中按 active joint 的 `idx_v` 选出的力矩。

每个 link 的参数为：

```text
m = m0 * ratio
c = c0 + delta_c
```

`ratio` 和 `delta_c` 都受参数边界限制。优化残差为：

```text
r_tau = (tau_pred - tau_measured) / tau_scale
```

总残差还包括 mass、COM、bias 正则项。求解器使用：

```text
scipy.optimize.least_squares(method="trf", loss="soft_l1")
```

默认 `tau_scale` 使用每个 active joint effort 的标准差，并由 `min_torque_scale` 设置下限，避免力矩变化很小的关节被过度放大。

## Frozen Joints

`frozen_joint_names` 和 `frozen_joint_positions` 用于完整模型中的非 active joints，例如夹爪、工具或末端机构。

这些 joint：

- 不参与 CSV 读取。
- 不参与 residual 输出。
- 不被优化。
- 仍保留在完整 URDF 中，其下游质量会影响上游 active joints 的重力力矩。

两个参数长度必须一致，顺序一一对应。

## 常见排查

如果拟合后 RMSE 没有下降，优先检查：

- effort 是否真的是 N*m。
- position 是否是 rad。
- `active_joint_names` 是否和 CSV joint 名完全一致。
- effort 方向是否和 URDF/Pinocchio joint axis 方向一致。
- `gravity_vector` 是否符合 URDF base frame。
- `optimized_link_names` 是否包含正确的 active chain link。
- frozen joint 默认角度是否和采样时一致。

如果参数大量顶到边界，通常说明数据不是静态数据、effort 方向错误、URDF 坐标系错误、边界太窄或正则太弱。

## 重要限制

输出 URDF 是 `gravity-equivalent URDF`：它适合做静态重力补偿和重力项预测，不保证完整惯量参数有真实物理意义。
