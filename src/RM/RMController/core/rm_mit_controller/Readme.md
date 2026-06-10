# rm_mit_controller

MIT 风格力矩控制器（ROS 2，基于 controller_interface/pinocchio）。支持链式/非链式命令输入、公开控制模式切换（`GRAVITY`/`IMPEDANCE`）、动态加载末端附加质量，并提供调试状态发布。控制器还包含一个内部自动进入的 `SAFE_RESTORE` 模式，用于处理电机失能后 `ref/state` 差距过大的恢复过程。当前前馈包含重力、科里奥利（`C * state_v`）以及摩擦补偿：

```text
τ_friction = fv * ω + tanh(alpha * ω) * fc
```

## 控制流程速览
- 订阅 `robot_description`，用 pinocchio 解析整机模型，按 `control_joint_line` 自动裁剪目标子臂。
- 构建 per-joint 轻量 PD 参数句柄，控制输入为期望 `ref_p/ref_v`，输出力矩写入 `effort` 接口。
- **前馈项**：`G(q)`＋ `C(q,dq)*state_v`（科里奥利）＋摩擦补偿，均基于当前状态计算。
- 若 `gravity_tf.enable=true`，重力方向由后台缓存的 `ground_frame -> robot_frame` TF 姿态修正；查不到 TF 时自动回退为模型默认重力方向。
- 摩擦补偿：`fv * ω + tanh(alpha * ω) * fc`，其中 `alpha` 由 `coulomb_friction_tanh_smooth_alpha` 控制。
- 看门狗：非链式若超时则保持当前位置/速度并清积分。
- 调试：`debug_mode` 下发布 state/ref 的 position/velocity/effort。

## 参数要点（`src/rm_mit_controller.yaml`）
- `control_joint_line`：`[root_joint, tip_joint]`，必填，用于截取子臂模型。
- `control_joints`：受控关节名列表；留空则使用子臂全部关节。
- PID 相关：`kp/kd/DeadBand/max_output/max_effort_ff`；数组长度需匹配受控关节，留空则填默认值。
- `coulomb_friction` / `viscous_friction`：每关节摩擦补偿系数 `fc` / `fv`，默认 0；数组长度需与受控关节一致，可通过动态参数实时调节（话题前缀见下）。
- `coulomb_friction_tanh_smooth_alpha`：库伦项平滑系数，默认 1.0，可动态调整。
- `enable_velocity_compensation`：bool 数组；单元素表示全关节统一设置，开启后前馈含科里奥利补偿（基于实测速度）。
- `gravity_tf`：重力方向 TF 修正配置，包含 `enable/ground_frame/robot_frame/update_period`。启用后，控制器在后台周期查询 `ground_frame -> robot_frame` 的 TF 姿态，将 `ground_frame` 中固定的 `-Z` 重力方向投影到 `robot_frame`，并用于更新 Pinocchio 的模型重力；查不到 TF 时自动回退到模型默认重力方向。
- `motor_enable_threshold` / `motor_disable_confirm_frames`：电机失能判定参数；前者为每关节 effort 差值阈值，后者为连续超阈值确认帧数。
- `safe_restore_mode`：安全恢复模式配置，包含 `enable/trigger_threshold/kp_ratio/kd_ratio/kp/kd`。
- 运行模式：`chainable`（是否链式），`init_control_model`（`GRAVITY`|`IMPEDANCE`），`debug_mode`。
- 通信：`command_topic`（非链式命令），`cartesian_force_topic`（阻抗模式下的笛卡尔力请求），`param_topic`（动态参数话题前缀，覆盖 `kp/kd/dead_band/max_output` 以及显式 safe restore、摩擦补偿、DOB 参数），`time_out`（非链式超时）。
- 服务：`control_model_change_service`（模式切换，仅接受 `GRAVITY`/`IMPEDANCE`），`dynamic_load_config`（加载附加质量），`<controller>/set_safe_restore_mode`（启用/禁用安全恢复）。

## 接口汇总
- 订阅：`robot_description`（URDF），`<controller>/command`（或自定义，类型 `rm_controller_interface/JointsTargetCommand`），`<controller>/cartesian_force_command`（或自定义，类型 `rm_controller_interface/JointCartesianForceCommand`），`<controller>/clean_model`（Bool）。
- 服务：`<controller>/change_control_model`（`MITControllerModelChange`，仅接受 `GRAVITY`/`IMPEDANCE`），`<controller>/dynamic_load_config`（`DynamicLoadConfig`），`<controller>/set_safe_restore_mode`（`std_srvs/SetBool`，`data=true` 启用，`false` 禁用）。
- 发布（`debug_mode`）：`<controller>/<joint>/state|ref/{position,velocity,effort}`，`std_msgs/Float32`。

## 快速配置示例
```yaml
controller_manager:
  ros__parameters:
    rm_mit:
      type: RM_hardware_interface/RMMitController
      chainable: false
      robot_description_topic: "/robot_description"
      cartesian_force_topic: "~/cartesian_force_command"
      control_joint_line: ["base_joint", "wrist_joint"]
      control_joints: []          # 留空即全子臂
      kp: [30, 30, 20, 10]
      kd: [1.2, 1.2, 0.8, 0.5]
      coulomb_friction: [0.3, 0.3, 0.2, 0.2]
      viscous_friction: [0.01, 0.01, 0.01, 0.01]
      coulomb_friction_tanh_smooth_alpha: [1.0]
      enable_velocity_compensation: [true]
      gravity_tf:
        enable: false
        ground_frame: "map"
        robot_frame: "base_link"
        update_period: 0.02
      time_out: 0.2
      motor_enable_threshold: [0.01]
      motor_disable_confirm_frames: 10
      init_control_model: "IMPEDANCE"
      safe_restore_mode:
        enable: true
        trigger_threshold: [0.5]
        kp_ratio: 0.3
        kd_ratio: 0.3
      debug_mode: true
```
示例命令（非链式）：
```bash
ros2 topic pub /rm_mit/command rm_controller_interface/msg/JointsTargetCommand \
  "{commands:[{target_joint:'joint1', target_position:1.0, target_velocity:0.0}]}"
```
切换重力补偿：
```bash
ros2 service call /rm_mit/change_control_model \
  rm_controller_interface/srv/MITControllerModelChange \
  "{target_control_model:'GRAVITY'}"
```

## 重力方向 TF 修正

- `gravity_tf.enable=false` 时，控制器行为与原先一致，完全使用 Pinocchio 模型默认重力。
- `gravity_tf.enable=true` 时，控制器会在非实时定时器中查询 `ground_frame -> robot_frame` 的最新 TF。
- 在 `ground_frame` 中，重力方向固定定义为 `-Z`，重力大小沿用模型默认值，不额外引入新的重力模长参数。
- 查询成功后，修正后的重力向量会写入 `target_model_->gravity`，因此 `computeGeneralizedGravity()` 和 `nonLinearEffects()` 会同时受益。
- 查询失败后，缓存立即失效；下一控制周期会恢复到模型默认重力方向。


## 控制模式

### 重力补偿模式

重力补偿模式只输出模型前馈补偿，不做位置/速度闭环跟踪。

- 补偿项为 `G(q) + C(q,dq)*state_v + friction`。
- 对 MIT 支持电机，会写入当前 `state_p/state_v`，同时将 `kp/kd` 写为 `0`，仅保留 `torque_ff`。
- 对非 MIT 电机，会直接写入补偿后的力/力矩输出。

### 阻抗控制模式

阻抗控制模式使用 `ref_p/ref_v` 跟踪目标，同时叠加模型前馈补偿。

- 基础前馈同样为 `G(q) + C(q,dq)*state_v + friction`。
- 对 MIT 支持电机，会写入 `position_des/velocity_des/torque_ff/kp/kd`。
- 对非 MIT 电机，会由本控制器内部按 `kp * position_error + kd * velocity_error + torque_ff` 计算总力矩后写入 `effort`。
- 如果 `dob_config.enabled=true`，会在前馈上继续叠加每关节的 DOB 输出。

阻抗模式额外支持一个笛卡尔力请求 topic：`rm_controller_interface/JointCartesianForceCommand`。消息字段为：

- `target_joint`：本次力请求的目标关节；该关节及其上游受控关节会参与输出。
- `application_frame`：TF 树中的施力 frame，表示力作用于该 frame 原点；它不要求出现在 Pinocchio reduced model 中。
- `force`：`geometry_msgs/msg/Vector3Stamped`，表示外部给定的力。
- `valid_for_sec`：该请求的有效期，控制器只会消费当前仍未过期的最近一条请求。

当前实现的语义固定为：

- 收到请求时，先在非实时回调中做 `target_joint` 合法性检查、上游受控链检查，并找到该关节在 Pinocchio reduced model 中对应的 child BODY frame 作为 Jacobian 锚点。
- 假定 `application_frame` 与这个锚点 BODY frame 之间存在刚性 TF 连接；控制器通过 TF 查询两者的相对位姿。
- `force` 会被一次性变换到锚点 BODY frame 的局部坐标系，并根据 `application_frame` 相对锚点的平移折算成锚点原点上的 wrench 后锁存到超时。
- 该语义不是“在原始 source frame 下持续保持恒定方向的力”，而是“在锚点 BODY frame 局部坐标下保持恒定方向的 wrench”。

实时控制周期中，控制器会对 `target_joint` 的 child BODY frame 计算 LOCAL frame Jacobian，并按虚功原理把该局部 wrench 映射到关节空间：

$$
w_{anchor} =
\begin{bmatrix}
F_{anchor}
\\
r_{anchor \to application} \times F_{anchor}
\end{bmatrix},
\qquad
\tau_{extra} = J_{anchor\_body,LOCAL}^T w_{anchor}
$$

更准确地按代码里的 6 维顺序写是：

$$
w_{anchor} =
\begin{bmatrix}
F_{anchor} \\
r_{anchor \to application} \times F_{anchor}
\end{bmatrix},
\qquad
\tau_{extra} = J_{anchor\_body,LOCAL}^T w_{anchor}
$$

其中 `F_anchor` 是把 topic 中的 `force` 变换到锚点 BODY frame 局部坐标后的结果，`r_{anchor \to application}` 是 `application_frame` 原点相对锚点原点、以锚点 BODY frame 局部坐标表达的平移。

这里不会在 RT 路径里显式补 `r \times F`。该折算在回调里已经完成，RT 中只消费锚点 BODY frame 原点处的 wrench 并与同一 frame 的 Jacobian 配对。

最终在 `IMPEDANCE` 模式里，每个关节的已知前馈为：

$$
\tau_{known} = \tau_{model} + \tau_{extra}
$$

若启用 DOB，则再在此基础上叠加 `dob_output`；`GRAVITY` 和 `SAFE_RESTORE` 模式不会消费该请求。

进入 `GRAVITY` 或 `SAFE_RESTORE` 时，请求缓存不会被主动清空，只是当前模式下不消费；如果请求尚未过期且之后切回 `IMPEDANCE`，该请求会继续生效。

### 力位混合控制

当前未实现。

- 代码中保留了 `FORCE_POTENTIAL_MIXING` 分支，但该分支只会输出 warning 并返回失败。
- 该模式不属于当前公开接口，`change_control_model` 服务不会接受它。

### 安全模式

安全模式不是一个公开可直接切换的模式，它只会在运行过程中自动进入。

每个控制周期里，在更新完 `state/ref` 之后，控制器会检查是否满足以下所有条件：

- `safe_restore_mode.enable` 当前为启用状态。也可以通过 `<controller>/set_safe_restore_mode` 服务动态切换，`data=true` 表示启用，`false` 表示禁用。
- 当前请求模式不是 `GRAVITY`。
- 至少一个关节满足 `trigger_threshold > 0` 且 `abs(ref_p - state_p)` 超过阈值。
- 同时满足以下三者之一：
  - 当前帧检测到电机失能；
  - 上一帧检测到电机失能；
  - 上一帧已经处于安全模式。

电机失能判定使用 `abs(ref_effort - state_effort) > motor_enable_threshold` 持续 `motor_disable_confirm_frames` 帧；当某个关节的 `motor_enable_threshold <= 0` 时，该关节不参与失能判定。

如果所有关节都没有配置正的 `motor_enable_threshold`，则控制器不会因为“电机失能历史”条件自动进入安全模式。

进入安全模式后，控制律与 `IMPEDANCE` 同形，仍使用 `ref_p/ref_v` 作为目标，但：

- 不使用 DOB。
- `kp/kd` 改为安全恢复参数，运行期只读取 `safe_restore_kp` / `safe_restore_kd` 动态参数。
- `kp_ratio` 或 `kd_ratio` 位于 `[0,1]` 时，只在控制器启动配置阶段用于生成 `safe_restore_kp/kd` 的初始值，分别按主控制器启动参数 `kp/kd` 乘倍率计算。
- 对应 ratio 小于 `0` 时，初始化回退到显式配置的 `safe_restore_mode.kp/kd`。
- 控制器启动后，再动态修改主控制器 `kp/kd` 不会联动更新 SAFE_RESTORE 的 `kp/kd`；之后只受 `safe_restore_kp` / `safe_restore_kd` 对应参数 topic 影响。


## 进一步修改

这一轮调整已经完成，当前实现如下：

- 控制器已不再依赖 `dynamic_pid_controller`。`kp/kd/dead_band/max_output` 改为由 `rm_mit_controller` 内部的 `JointControlParam` 管理，并通过 `ChangeAbleParam` 订阅动态更新；非 MIT 电机的 `effort` 也由控制器内部直接计算。
- `ChangeAbleParam` 的所有拥有关系已改为 `unique_ptr`。这里没有改成普通栈对象或直接放进可扩容 `vector`，原因是它的订阅回调会捕获对象地址；一旦对象因移动或重分配而换地址，回调就会悬空。当前采用“外层对象稳定持有 + 内部参数句柄独占拥有”的方式，在安全性和开销之间更稳妥。
- 原来的 `state_ref_publisher_t` 已重命名为 `JointStateRefDebugPublisher`，并且只会在 `debug_mode=true` 时初始化，不再在非调试模式下创建无用 publisher。
