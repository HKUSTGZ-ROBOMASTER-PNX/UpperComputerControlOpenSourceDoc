下面是完整 Markdown 文档，可直接保存为：

```text
docs/gravity_urdf_mass_com_identification.md
```

````md
# 非六轴机械臂 URDF 重力参数辨识方案：全 Link Mass + COM 联合优化

## 1. 目标

本文档给出一个通用的机械臂静态重力参数辨识方案，用于从真机静态采样数据中优化 URDF 中的 link 质量与质心参数，使 Pinocchio / URDF 计算得到的重力力矩尽量接近真机静态保持力矩。

本方案适用于非六轴机械臂，控制链自由度数量不固定，记为 `n`。

基本假设如下：

1. 控制链中的所有关节均为 `revolute joint`。
2. 控制链关节数量为 `n`，不假设为 6。
3. 输入数据来自 CSV，格式为：

   ```text
   time_sec, stamp_sec,
   <joint_name>/position,
   <joint_name>/velocity,
   <joint_name>/effort
````

4. 机械臂末端之后的 joint 初始阶段全部冻结，默认它们的参数是正确的。
5. 冻结的末端之后 joint 不参与优化，其下游 link 的 inertial 参数也不优化。
6. 冻结末端之后的结构仍然保留在完整模型中，因此它们的重力影响仍会传递到上游 active joints。
7. 本方案只追求重力项拟合效果，不追求完整动力学参数真实。

最终输出为：

```text
identified_gravity.urdf
```

该 URDF 是一个 `gravity-equivalent URDF`，即它的质量与质心参数在静态重力补偿意义上较好，但不保证完整惯性参数在真实物理意义上完全准确。

---

## 2. 问题定义

机械臂完整动力学为：

[
M(q)\ddot q + C(q,\dot q)\dot q + g(q) = \tau
]

在静态重力辨识中，采样时要求机械臂近似静止：

[
\dot q \approx 0,\quad \ddot q \approx 0
]

因此动力学退化为：

[
g(q) \approx \tau
]

设控制链 active joints 为：

[
\mathcal{J}_a = {j_1, j_2, \dots, j_n}
]

其中所有 (j_i) 都是旋转关节。

第 (k) 条静态样本为：

[
(q_{a,k}, \tau_{a,k})
]

其中：

[
q_{a,k} \in \mathbb{R}^{n}
]

[
\tau_{a,k} \in \mathbb{R}^{n}
]

目标是优化 URDF 中允许优化 link 的质量与质心参数 (p)，使得：

[
g_a(q_{a,k}; p) \approx \tau_{a,k}
]

其中 (g_a) 是完整 Pinocchio 模型计算出的 gravity torque 中 active joints 对应的分量。

---

## 3. 关节与 Link 划分

### 3.1 Active control joints

Active control joints 是当前控制链中的关节。

这些关节具有如下特点：

```text
1. 全部为 revolute joint。
2. joint position 来自 CSV。
3. joint velocity 来自 CSV，用于筛选静态样本。
4. joint effort 来自 CSV，用作静态重力力矩标签。
5. 这些 joint 是优化误差的目标对象。
```

记 active joints 数量为：

[
n = |\mathcal{J}_a|
]

程序中不允许写死 6 轴，应始终使用：

```python
n = len(active_joint_names)
```

---

### 3.2 Frozen tail joints

Frozen tail joints 是机械臂末端之后的关节，例如：

```text
gripper joint
tool joint
camera tilt joint
end-effector internal joint
```

这些 joint 初始阶段全部冻结。

冻结策略为：

```text
1. 这些 joint 的 q 固定为配置文件中的默认值。
2. 这些 joint 不参与优化。
3. 这些 joint 不输出力矩误差。
4. 这些 joint 的下游 link 参数默认正确，不优化 mass / COM。
5. 这些 joint 仍然保留在完整模型中。
```

注意：

冻结 tail joints 不等于删除末端结构。
末端之后的 link 质量仍然会影响上游 active joints 的重力力矩，因此必须保留在 gravity 计算中。

---

### 3.3 Optimized links

参与优化的 link 集合记为：

[
\mathcal{L}_{opt}
]

默认规则：

```text
1. active control chain 上的主要 link 参与优化。
2. base link 不优化。
3. 没有 inertial 的 link 不优化。
4. 质量极小的 dummy link 不优化。
5. frozen tail joints 的下游 link 不优化。
6. 末端之后默认正确的 link 不优化。
```

本方案中的“全 link mass + COM 联合优化”指：

```text
对所有允许优化的 active chain links，同时优化 mass 和 COM。
```

而不是把 frozen tail subtree 也放开。

---

## 4. CSV 数据格式

### 4.1 表头格式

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
time_sec,stamp_sec,shoulder_pitch/position,shoulder_pitch/velocity,shoulder_pitch/effort,elbow_pitch/position,elbow_pitch/velocity,elbow_pitch/effort
12.315,1770000000.123,0.52,0.001,1.82,-0.73,0.002,-0.94
```

其中：

```text
<joint_name>/position  单位应为 rad
<joint_name>/velocity  单位应为 rad/s
<joint_name>/effort    单位应为 N·m
```

---

### 4.2 读取规则

程序不应假设 CSV 中 joint 的数量和顺序，而应完全根据配置文件中的 active joint list 读取数据。

对于每个 active joint：

```text
q_j     = CSV["<joint_name>/position"]
qdot_j  = CSV["<joint_name>/velocity"]
tau_j   = CSV["<joint_name>/effort"]
```

组成：

[
q_a =
\begin{bmatrix}
q_1 & q_2 & \dots & q_n
\end{bmatrix}^{T}
]

[
\dot q_a =
\begin{bmatrix}
\dot q_1 & \dot q_2 & \dots & \dot q_n
\end{bmatrix}^{T}
]

[
\tau_a =
\begin{bmatrix}
\tau_1 & \tau_2 & \dots & \tau_n
\end{bmatrix}^{T}
]

顺序必须严格等于配置文件中的：

```yaml
active_chain:
  joints:
    - joint1
    - joint2
    - joint3
```

而不是 CSV 文件中的列顺序。

---

### 4.3 必须检查的内容

程序启动时必须检查：

```text
1. time_sec 是否存在。
2. stamp_sec 是否存在。
3. 每个 active joint 是否都有 position / velocity / effort 三列。
4. 每个 active joint 是否存在于 URDF。
5. 每个 active joint 是否为 revolute joint。
6. frozen tail joint 是否存在于 URDF。
7. active joints 与 frozen tail joints 是否有重复。
8. effort 的方向是否和 Pinocchio 中关节力矩方向一致。
```

如果缺失列，直接报错，例如：

```text
Missing required column: elbow_pitch/effort
```

---

## 5. 静态样本筛选

由于目标是重力项辨识，必须尽量排除运动状态下的数据。

### 5.1 基于速度筛选

对每一行 CSV，检查：

[
|\dot q_j| < \epsilon_j,\quad \forall j \in \mathcal{J}_a
]

默认阈值：

```text
0.02 rad/s
```

严格版本：

```text
0.01 rad/s
```

宽松版本：

```text
0.03 rad/s
```

筛选逻辑：

```python
is_static = np.all(np.abs(qdot_active) < qdot_threshold, axis=1)
```

---

### 5.2 静态窗口聚合

如果 CSV 是高频采样数据，不建议直接每一行都作为优化样本。更推荐把连续静态区间聚合成姿态级样本。

流程：

```text
1. 按 time_sec 排序。
2. 使用 velocity 判断每一行是否静态。
3. 找到连续静态区间。
4. 丢弃持续时间太短的区间。
5. 去掉刚进入静止区间的前若干时间。
6. 对剩余区间的 position 取中位数。
7. 对剩余区间的 effort 取中位数。
8. 得到一个姿态级静态样本。
```

推荐配置：

```yaml
static_window:
  enabled: true
  min_duration_sec: 0.3
  trim_start_sec: 0.2
  trim_end_sec: 0.0
  aggregate: "median"
```

这样可以减少：

```text
1. 刚停止时的过渡力矩。
2. 静摩擦突变。
3. 控制器积分项短时残留。
4. 通信噪声。
```

---

## 6. 完整模型中的 q 构造

每条样本只提供 active joints 的关节角：

[
q_a \in \mathbb{R}^{n}
]

但 Pinocchio 需要完整模型的：

[
q_{full}
]

因此每次计算重力时需要构造：

```text
active joints      使用 CSV 中的 position
frozen tail joints 使用配置文件中的固定值
其他 joint         使用 neutral/default 值
fixed joints       由 URDF 决定
```

即：

[
q_{full} = assemble(q_a, q_{frozen})
]

伪代码：

```python
def assemble_full_q(model, active_joint_names, q_active, frozen_tail_joints):
    q_full = pin.neutral(model)

    for joint_name, q_value in zip(active_joint_names, q_active):
        joint_id = model.getJointId(joint_name)
        q_index = model.joints[joint_id].idx_q
        q_full[q_index] = q_value

    for joint_name, q_fixed in frozen_tail_joints.items():
        joint_id = model.getJointId(joint_name)
        q_index = model.joints[joint_id].idx_q
        q_full[q_index] = q_fixed

    return q_full
```

由于 active joints 保证均为 revolute joint，因此每个 active joint 对应一个 q 分量。

---

## 7. 从完整 Gravity Torque 中选择 Active Torque

Pinocchio 返回完整模型的 gravity torque：

[
g_{full}(q_{full}; p) \in \mathbb{R}^{n_v}
]

但 CSV 中只有 active joints 的 effort，因此需要构造 active joint selector：

[
g_a = S g_{full}
]

其中 (S) 是选择矩阵。

伪代码：

```python
def select_active_tau(model, tau_full, active_joint_names):
    tau_active = []

    for joint_name in active_joint_names:
        joint_id = model.getJointId(joint_name)
        idx_v = model.joints[joint_id].idx_v
        tau_active.append(tau_full[idx_v])

    return np.asarray(tau_active)
```

---

## 8. 优化变量

### 8.1 Link mass + COM

对每个允许优化的 link (i \in \mathcal{L}_{opt})，优化：

[
m_i
]

[
c_i =
\begin{bmatrix}
c_{x,i} & c_{y,i} & c_{z,i}
\end{bmatrix}^{T}
]

其中：

```text
m_i 是 link 质量
c_i 是 link frame 下的 inertial origin xyz，也就是 COM 位置
```

---

### 8.2 推荐参数化

不要直接裸优化：

```text
mass, cx, cy, cz
```

推荐使用归一化增量参数：

[
m_i = m_{i,0}(1 + s_{m,i} x_{m,i})
]

[
c_i = c_{i,0} + S_{c,i} x_{c,i}
]

其中：

```text
m_i0      原始 URDF 质量
c_i0      原始 URDF COM
x_m_i     归一化质量优化变量
x_c_i     归一化 COM 优化变量，3 维
s_m_i     质量允许变化比例
S_c_i     COM 允许变化尺度
```

变量边界：

[
x_{m,i} \in [-1, 1]
]

[
x_{c,i} \in [-1, 1]^3
]

例如：

```text
mass_rel_bound = [0.7, 1.3]
com_delta_bound = [-0.03, 0.03] m
```

表示：

[
m_i \in [0.7m_{i,0}, 1.3m_{i,0}]
]

[
c_i \in c_{i,0} \pm 0.03m
]

---

### 8.3 Torque bias

建议额外优化每个 active joint 的常量力矩偏置：

[
b_\tau \in \mathbb{R}^{n}
]

预测力矩为：

[
\tau_{pred} = g_a(q_a;p) + b_\tau
]

这个偏置用于吸收：

```text
1. 电流零漂。
2. 力矩传感器零点误差。
3. 减速器静摩擦偏置。
4. 控制器积分项残留。
5. effort 标签中的常量偏移。
```

注意：

```text
torque bias 不写回 URDF。
```

最终优化变量为：

[
x =
\begin{bmatrix}
x_{m,1}, x_{c,1}^{T},
x_{m,2}, x_{c,2}^{T},
\dots,
x_{m,M}, x_{c,M}^{T},
b_\tau^{T}
\end{bmatrix}^{T}
]

其中：

[
M = |\mathcal{L}_{opt}|
]

变量维度为：

[
4M + n
]

---

## 9. 边界约束

### 9.1 Mass 边界

普通 link 推荐：

```text
0.7 * m0 <= m <= 1.3 * m0
```

较不确定 link 推荐：

```text
0.5 * m0 <= m <= 1.5 * m0
```

末端负载或工具 link，如果后续允许优化，可使用：

```text
0.3 * m0 <= m <= 3.0 * m0
```

如果某个 link 的原始质量是明显占位值，例如：

```text
0.001 kg
```

则不要使用相对边界，应手动给绝对边界：

```text
0.01 kg <= m <= 2.0 kg
```

---

### 9.2 COM 边界

优先级：

```text
1. 使用 CAD / mesh / collision 几何得到 link AABB。
2. 使用人工配置的合理范围。
3. 使用 c0 ± 固定半径。
```

普通 link 推荐：

```text
COM ∈ c0 ± 0.03 m
```

大臂、小臂可放宽：

```text
COM ∈ c0 ± 0.05 m
```

末端工具可放宽：

```text
COM ∈ c0 ± 0.10 m
```

禁止无边界优化 COM，否则容易出现：

```text
1. COM 跑到 link 外很远。
2. 小质量 link 通过极端 COM 产生巨大力矩。
3. 不同 link 之间出现非物理抵消。
```

---

### 9.3 Torque bias 边界

根据机械臂大小设置。

小型机械臂：

```text
|b_j| <= 0.5 N·m
```

中型机械臂：

```text
|b_j| <= 1.0 ~ 2.0 N·m
```

如果某个 joint 的 torque bias 顶到边界，通常说明：

```text
1. effort 零点有问题。
2. joint 力矩方向可能反了。
3. 静摩擦污染严重。
4. URDF 关节轴或零位存在错误。
```

---

## 10. 正则项

### 10.1 Mass 正则

[
R_m =
\sum_{i \in \mathcal{L}*{opt}}
\left(
\frac{m_i - m*{i,0}}
{\sigma_{m,i}m_{i,0}}
\right)^2
]

推荐：

```text
sigma_mass_rel = 0.2   普通 link
sigma_mass_rel = 0.4   不确定 link
sigma_mass_rel = 0.6   末端负载
```

---

### 10.2 COM 正则

[
R_c =
\sum_{i \in \mathcal{L}*{opt}}
\left|
\frac{c_i - c*{i,0}}
{\sigma_{c,i}}
\right|^2
]

推荐：

```text
sigma_com = 0.02 m   普通 link
sigma_com = 0.03 m   大臂 / 小臂
sigma_com = 0.05 m   不确定 link
```

---

### 10.3 Torque bias 正则

[
R_b =
\sum_{j=1}^{n}
\left(
\frac{b_j}
{\sigma_{b,j}}
\right)^2
]

推荐：

```text
sigma_bias = 0.5 N·m
```

或按 joint 配置。

---

## 11. 优化目标函数

对第 (k) 条样本，定义力矩残差：

[
r_{\tau,k}
==========

W_\tau
\left(
g_a(q_{a,k};p) + b_\tau - \tau_{a,k}
\right)
]

其中：

[
W_\tau =
\text{diag}
\left(
\frac{1}{\tau_{scale,1}},
\frac{1}{\tau_{scale,2}},
\dots,
\frac{1}{\tau_{scale,n}}
\right)
]

总目标函数：

[
\min_x
\sum_{k=1}^{N}
\rho
\left(
|r_{\tau,k}|^2
\right)
+
\lambda_m R_m
+
\lambda_c R_c
+
\lambda_b R_b
]

其中：

```text
rho       鲁棒核函数
lambda_m mass 正则权重
lambda_c COM 正则权重
lambda_b torque bias 正则权重
```

第一版推荐：

```text
rho = soft_l1
lambda_m = 1.0 ~ 3.0
lambda_c = 1.0 ~ 3.0
lambda_b = 0.1 ~ 0.5
```

---

## 12. 鲁棒核

静态样本中常见离群来源：

```text
1. 机械臂没有完全静止。
2. 刚停下时有过渡力矩。
3. 静摩擦或卡滞。
4. effort 瞬时跳变。
5. 通信异常。
6. 某些姿态下控制器积分项残留。
```

因此不建议使用普通 L2。

推荐使用：

```python
scipy.optimize.least_squares(
    fun=residual,
    x0=x0,
    bounds=(lb, ub),
    method="trf",
    loss="soft_l1",
    f_scale=1.0,
    x_scale="jac",
)
```

推荐顺序：

```text
第一选择：soft_l1
第二选择：huber
数据特别脏：cauchy，但要谨慎使用
```

---

## 13. Torque Scale 归一化

不同 joint 的重力力矩量级可能差异很大，因此必须做残差归一化。

自动计算：

```python
tau_scale = np.std(tau_train, axis=0)
tau_scale = np.maximum(tau_scale, min_tau_scale)
```

默认：

```yaml
torque_scale:
  auto: true
  min_scale: 0.2
```

如果某个 joint 的重力力矩变化很小，`std` 会很小，因此必须设置 `min_scale`，否则该 joint 的残差会被过度放大。

---

## 14. 配置文件模板

```yaml
urdf:
  input: "robot.urdf"
  output: "results/gravity_identification/identified_gravity.urdf"

model:
  base_link: "base_link"

active_chain:
  joints:
    - joint1
    - joint2
    - joint3
    - joint4
    - joint5
    - joint6
    - joint7

frozen_tail:
  enabled: true
  joints:
    gripper_left_joint: 0.0
    gripper_right_joint: 0.0
    camera_tilt_joint: 0.0
  optimize_tail_links: false

data:
  csv: "data/static_samples.csv"
  time_column: "time_sec"
  stamp_column: "stamp_sec"

csv_format:
  position_suffix: "/position"
  velocity_suffix: "/velocity"
  effort_suffix: "/effort"

static_filter:
  enabled: true
  velocity_abs_threshold: 0.02
  require_all_joints_static: true

static_window:
  enabled: true
  min_duration_sec: 0.3
  trim_start_sec: 0.2
  trim_end_sec: 0.0
  aggregate: "median"

train_val_split:
  enabled: true
  train_ratio: 0.8
  method: "stratified_by_main_joints"
  stratify_joints:
    - joint2
    - joint3
    - joint4

optimization:
  method: "trf"
  loss: "soft_l1"
  f_scale: 1.0
  max_nfev: 300
  ftol: 1.0e-8
  xtol: 1.0e-8
  gtol: 1.0e-8
  x_scale: "jac"

regularization:
  lambda_mass: 2.0
  lambda_com: 2.0
  lambda_bias: 0.2

torque_scale:
  auto: true
  min_scale: 0.2

torque_bias:
  enabled: true
  default_bound_abs: 1.0
  default_sigma: 0.5

links:
  link1:
    optimize: true
    mass_rel_bound: [0.7, 1.3]
    com_delta_bound: [-0.03, 0.03]
    sigma_mass_rel: 0.2
    sigma_com: 0.02

  link2:
    optimize: true
    mass_rel_bound: [0.7, 1.3]
    com_delta_bound: [-0.05, 0.05]
    sigma_mass_rel: 0.2
    sigma_com: 0.03

  link3:
    optimize: true
    mass_rel_bound: [0.7, 1.3]
    com_delta_bound: [-0.05, 0.05]
    sigma_mass_rel: 0.2
    sigma_com: 0.03

  link4:
    optimize: true
    mass_rel_bound: [0.6, 1.4]
    com_delta_bound: [-0.04, 0.04]
    sigma_mass_rel: 0.25
    sigma_com: 0.03

  link5:
    optimize: true
    mass_rel_bound: [0.6, 1.5]
    com_delta_bound: [-0.04, 0.04]
    sigma_mass_rel: 0.3
    sigma_com: 0.03

  link6:
    optimize: true
    mass_rel_bound: [0.5, 1.8]
    com_delta_bound: [-0.06, 0.06]
    sigma_mass_rel: 0.4
    sigma_com: 0.04

  link7:
    optimize: true
    mass_rel_bound: [0.5, 1.8]
    com_delta_bound: [-0.06, 0.06]
    sigma_mass_rel: 0.4
    sigma_com: 0.04

  gripper_link:
    optimize: false

  camera_link:
    optimize: false
```

---

## 15. 推荐工程结构

建议新增如下文件：

```text
gravity_identification/
├── config/
│   └── gravity_urdf_identification.yaml
├── docs/
│   └── gravity_urdf_mass_com_identification.md
├── launch/
│   └── fit_urdf_gravity_params.py
├── src/
│   ├── gravity_csv_dataset.py
│   ├── gravity_static_window.py
│   ├── gravity_model_adapter.py
│   ├── gravity_param_config.py
│   ├── gravity_param_optimizer.py
│   ├── urdf_inertial_io.py
│   ├── gravity_validation.py
│   └── gravity_report.py
└── results/
    └── gravity_identification/
        ├── identified_gravity.urdf
        ├── params_before_after.csv
        ├── joint_error_before_after.csv
        ├── train_metrics.json
        ├── val_metrics.json
        └── gravity_fit_report.md
```

---

## 16. 核心模块职责

### 16.1 gravity_csv_dataset.py

负责：

```text
1. 读取 CSV。
2. 根据 active joint names 自动解析 position / velocity / effort 列。
3. 检查缺失列。
4. 检查 NaN / Inf。
5. 输出 q_active, qdot_active, tau_active。
```

数据结构：

```python
@dataclass
class GravityRawSample:
    time_sec: float
    stamp_sec: float
    q_active: np.ndarray
    qdot_active: np.ndarray
    tau_active: np.ndarray
```

---

### 16.2 gravity_static_window.py

负责：

```text
1. 根据 velocity 筛选静态行。
2. 找连续静态窗口。
3. 去掉窗口起始过渡段。
4. 用 median 聚合 position 和 effort。
5. 输出姿态级静态样本。
```

数据结构：

```python
@dataclass
class GravityStaticSample:
    time_start: float
    time_end: float
    q_active: np.ndarray
    tau_active: np.ndarray
    sample_count: int
```

---

### 16.3 gravity_model_adapter.py

负责：

```text
1. 根据 active joints 和 frozen tail joints 构造 q_full。
2. 调用 Pinocchio computeGeneralizedGravity。
3. 从 tau_full 中选择 active joints 对应力矩。
4. 检查 active joints 是否全为 revolute。
```

核心接口：

```python
def assemble_full_q(model, active_joint_names, q_active, frozen_tail_joints):
    ...

def select_active_tau(model, tau_full, active_joint_names):
    ...

def compute_active_gravity(model, data, q_active, active_joint_names, frozen_tail_joints):
    ...
```

---

### 16.4 gravity_param_optimizer.py

负责：

```text
1. 构造优化变量。
2. decode x 到 mass / COM / bias。
3. 更新 Pinocchio model inertial 参数。
4. 构造 residual vector。
5. 调用 scipy.optimize.least_squares。
6. 返回优化后的参数。
```

---

### 16.5 urdf_inertial_io.py

负责：

```text
1. 读取原始 URDF 的 inertial 参数。
2. 将优化后的 mass / COM 写回 URDF。
3. 保留或缩放 inertia tensor。
4. 输出 identified_gravity.urdf。
```

注意：

静态重力数据不能辨识 rotational inertia。
因此 `<inertia>` 不是由本方案辨识出来的。

第一版建议：

```text
mass 更新
origin xyz 更新
inertia 按 mass_new / mass_old 比例缩放，或保持原值
```

推荐写法：

```text
如果后续只用 computeGeneralizedGravity，可保持 inertia 不变。
如果希望 URDF 基本物理一致，可按质量比例缩放 inertia。
```

---

### 16.6 gravity_validation.py

负责：

```text
1. 使用原始 URDF 评估 train / val 误差。
2. 使用优化后 URDF 评估 train / val 误差。
3. 统计每个 joint 的 RMSE / MAE / P95 / MAX / mean error。
4. 检查参数是否顶边界。
5. 检查 bias 是否过大。
```

---

### 16.7 gravity_report.py

负责生成：

```text
gravity_fit_report.md
params_before_after.csv
joint_error_before_after.csv
train_metrics.json
val_metrics.json
```

---

## 17. 优化流程

完整流程如下：

```text
1. 读取配置文件
   ↓
2. 读取 URDF
   ↓
3. 建立 Pinocchio model
   ↓
4. 检查 active joints 是否存在且全部为 revolute
   ↓
5. 检查 frozen tail joints 是否存在
   ↓
6. 根据 active joints 从 CSV 中读取 q / qdot / tau
   ↓
7. 根据 velocity 筛选准静态数据
   ↓
8. 可选：静态窗口聚合
   ↓
9. 划分 train / validation
   ↓
10. 读取允许优化 link 的原始 mass / COM
   ↓
11. 构造优化变量 x、上下界 lb/ub
   ↓
12. 构造 torque scale
   ↓
13. 在 residual 中：
      - decode x
      - 更新 model inertias
      - 对每条样本 assemble q_full
      - computeGeneralizedGravity
      - select active torque
      - 加 torque bias
      - 计算 normalized residual
      - 拼接 mass / COM / bias prior
   ↓
14. 使用 bounded robust least squares 求解
   ↓
15. 得到优化后的 mass / COM / bias
   ↓
16. 写回 identified_gravity.urdf
   ↓
17. 重新加载 identified_gravity.urdf
   ↓
18. 对 train / val 重新评估
   ↓
19. 输出报告和参数表
```

---

## 18. 残差函数伪代码

```python
def residual(x):
    params = decode_x_to_params(x)

    update_model_inertias(
        model=model,
        opt_links=opt_links,
        params=params,
    )

    residuals = []

    for sample in train_samples:
        q_full = assemble_full_q(
            model=model,
            active_joint_names=active_joint_names,
            q_active=sample.q_active,
            frozen_tail_joints=frozen_tail_joints,
        )

        tau_full = pin.computeGeneralizedGravity(model, data, q_full)

        tau_pred = select_active_tau(
            model=model,
            tau_full=tau_full,
            active_joint_names=active_joint_names,
        )

        if torque_bias_enabled:
            tau_pred = tau_pred + params.torque_bias

        r_tau = (tau_pred - sample.tau_active) / tau_scale
        residuals.extend(r_tau)

    for link in opt_links:
        r_m = (
            params.mass[link] - mass0[link]
        ) / (
            sigma_mass_rel[link] * mass0[link]
        )
        residuals.append(np.sqrt(lambda_mass) * r_m)

    for link in opt_links:
        r_c = (
            params.com[link] - com0[link]
        ) / sigma_com[link]
        residuals.extend(np.sqrt(lambda_com) * r_c)

    if torque_bias_enabled:
        r_b = params.torque_bias / bias_sigma
        residuals.extend(np.sqrt(lambda_bias) * r_b)

    return np.asarray(residuals)
```

---

## 19. 优化调用伪代码

```python
result = scipy.optimize.least_squares(
    fun=residual,
    x0=x0,
    bounds=(lower_bounds, upper_bounds),
    method="trf",
    loss="soft_l1",
    f_scale=1.0,
    x_scale="jac",
    max_nfev=300,
    ftol=1e-8,
    xtol=1e-8,
    gtol=1e-8,
    verbose=2,
)
```

---

## 20. Train / Validation 划分

不要简单随机划分相邻行，因为相邻静态样本可能高度相关。

推荐方式：

### 20.1 按姿态空间分层

选择主要影响重力的关节，例如：

```text
joint2
joint3
joint4
```

对这些关节进行分箱，在每个箱子内按比例划分 train / validation。

适合数据覆盖比较均匀的情况。

---

### 20.2 按采集段划分

如果数据是按多个动作段采集的，可以使用：

```text
前若干动作段作为 train
后若干动作段作为 validation
```

这样更能测试泛化能力。

---

## 21. 验证指标

对每个 active joint (j)，误差定义为：

[
e_{k,j} =
g_{a,j}(q_{a,k}; p) + b_j - \tau_{a,k,j}
]

每个 joint 输出：

```text
RMSE
MAE
P95_abs_error
MAX_abs_error
mean_error
```

整体 RMSE：

[
RMSE_{all}
==========

\sqrt{
\frac{1}{Nn}
\sum_{k=1}^{N}
\sum_{j=1}^{n}
e_{k,j}^{2}
}
]

归一化 RMSE：

[
RMSE_{norm}
===========

\sqrt{
\frac{1}{Nn}
\sum_{k=1}^{N}
\sum_{j=1}^{n}
\left(
\frac{e_{k,j}}{\tau_{scale,j}}
\right)^2
}
]

改进比例：

[
improvement =
1 -
\frac{RMSE_{after}}
{RMSE_{before}}
]

---

## 22. 输出文件

### 22.1 identified_gravity.urdf

写回优化后的：

```xml
<link name="...">
  <inertial>
    <origin xyz="cx cy cz" rpy="..."/>
    <mass value="m"/>
    <inertia ixx="..." ixy="..." ixz="..." iyy="..." iyz="..." izz="..."/>
  </inertial>
</link>
```

只更新允许优化的 link。

Frozen tail subtree 不修改。

---

### 22.2 params_before_after.csv

字段：

```text
link_name
optimized
is_frozen_tail_link
mass_old
mass_new
mass_ratio
com_x_old
com_y_old
com_z_old
com_x_new
com_y_new
com_z_new
com_shift_norm
hit_mass_lower_bound
hit_mass_upper_bound
hit_com_bound
```

---

### 22.3 joint_error_before_after.csv

字段：

```text
joint_name
rmse_before
rmse_after
mae_before
mae_after
p95_before
p95_after
max_before
max_after
mean_before
mean_after
bias_estimated
```

---

### 22.4 gravity_fit_report.md

报告内容：

```text
1. 数据文件路径
2. 原始样本数量
3. 静态筛选后样本数量
4. 静态窗口聚合后样本数量
5. active joints 列表
6. frozen tail joints 列表
7. optimized links 列表
8. 优化器配置
9. 正则配置
10. 原 URDF train / val 误差
11. 新 URDF train / val 误差
12. 每个 joint 的误差变化
13. 每个 link 的 mass / COM 变化
14. torque bias 估计值
15. 参数是否顶边界
16. 是否建议接受该 identified URDF
```

---

## 23. 接受 / 拒绝标准

### 23.1 可以接受的情况

```text
1. train 和 validation 误差都下降。
2. validation RMSE 明显下降。
3. 主要承重关节误差下降明显。
4. 参数变化符合机械直觉。
5. mass 没有大量顶到边界。
6. COM 没有大量顶到边界。
7. torque bias 没有离谱。
8. frozen tail links 保持不变。
9. 重新加载 identified_gravity.urdf 后计算结果一致。
```

---

### 23.2 应该拒绝的情况

```text
1. train 误差下降，但 validation 误差上升。
2. 多个 link mass 顶到上下界。
3. 多个 COM 顶到边界。
4. torque bias 顶到边界。
5. 某些 joint 改善明显，但其他 joint 明显恶化。
6. 参数变化集中在不合理 link 上。
7. 主承重关节没有改善。
8. identified URDF 重新加载后计算结果和优化阶段不一致。
```

---

## 24. 推荐分阶段执行

虽然最终目标是全 link mass + COM 联合优化，但落地时建议分阶段。

### 第一阶段：强约束全链优化

```text
优化 active chain links 的 mass + COM
冻结 tail links
开启 torque bias
mass bound 较窄：0.8 ~ 1.2
COM bound 较窄：±2cm 或 ±3cm
正则较强
```

目标：

```text
验证 joint name、单位、方向、URDF 坐标系、effort 标签是否基本正确。
```

---

### 第二阶段：正常约束全链优化

```text
mass bound：0.7 ~ 1.3
COM bound：±3cm ~ ±5cm
正则中等
tail links 仍然冻结
```

目标：

```text
得到第一版 identified_gravity.urdf。
```

---

### 第三阶段：针对问题 link 放宽边界

如果某些 link 合理地顶到边界，可以只对这些 link 放宽边界。

不要所有 link 一起无脑放宽。

目标：

```text
提升拟合能力，同时避免过拟合和非物理参数。
```

---

### 第四阶段：固定稳定 link，只优化问题 link

当部分 link 参数已经稳定后，可以冻结这些 link，只继续优化误差贡献大的 link。

目标：

```text
得到更稳定、更可解释的 URDF。
```

---

## 25. 常见问题与排查

### 25.1 所有关节误差都很大

优先检查：

```text
1. effort 单位是否真的是 N·m。
2. position 单位是否是 rad。
3. joint name 顺序是否和 active_chain.joints 一致。
4. effort 方向是否和 Pinocchio torque 方向一致。
5. gravity vector 方向是否正确。
6. URDF joint axis 是否正确。
7. base frame 是否正确。
```

---

### 25.2 某个 joint 的 bias 很大

可能原因：

```text
1. 该 joint effort 零点错误。
2. 静摩擦偏置大。
3. 电机力矩常数不准。
4. 减速比或方向处理错误。
5. 控制器积分项污染。
```

---

### 25.3 Mass / COM 大量顶边界

可能原因：

```text
1. 数据不是静态数据。
2. effort 方向错误。
3. URDF 坐标系或 joint axis 错误。
4. frozen tail 默认角度错误。
5. tail link 实际参数并不正确。
6. 正则太弱。
7. 边界设置不合理。
```

---

### 25.4 Train 改善但 Validation 变差

说明过拟合。

处理方法：

```text
1. 增大正则。
2. 收紧 COM 边界。
3. 收紧 mass 边界。
4. 改进静态样本筛选。
5. 减少参与优化的 link。
6. 使用静态窗口聚合而不是逐行样本。
```

---

### 25.5 某些姿态误差特别大

可能原因：

```text
1. 该姿态存在卡滞或摩擦。
2. 该姿态没有完全静止。
3. 该姿态进入了机械限位附近。
4. 该姿态的 effort 数据异常。
5. 该姿态对应 frozen tail joint 默认值不正确。
```

处理方法：

```text
1. 使用鲁棒核。
2. 删除明显异常窗口。
3. 增加同类姿态数据。
4. 单独检查该姿态的 q / tau。
```

---

## 26. 最小可行版本

第一版实现可以只做以下内容：

```text
1. 从 YAML 读取 active joints。
2. 从 CSV 自动读取 <joint>/position、<joint>/velocity、<joint>/effort。
3. 用 velocity 筛选静态样本。
4. 冻结 tail joints。
5. 优化 active chain links 的 mass + COM。
6. 加 torque bias。
7. 使用 soft_l1 robust loss。
8. 加 mass / COM / bias 正则。
9. 加 mass / COM / bias 边界。
10. 输出 identified_gravity.urdf。
11. 输出 before / after 误差报告。
```

---

## 27. 最终结论

本方案的核心思想是：

```text
使用完整 URDF 计算 gravity，
使用 active joint selector 提取控制链关节力矩，
使用 frozen tail joint configuration 固定末端之后结构，
只优化 active chain 中允许修正的 link mass + COM，
并通过边界、正则和鲁棒核保证结果稳定。
```

最终得到的 `identified_gravity.urdf` 应被理解为：

```text
用于静态重力补偿和 gravity torque 预测的等效 URDF。
```

而不是：

```text
完整动力学真实 URDF。
```

对于只关心重力项的控制前馈场景，这种方案是合理、通用且工程上可落地的。

```
```
