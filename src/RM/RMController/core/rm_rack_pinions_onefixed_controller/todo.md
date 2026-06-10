# 控制pinions方法

已改为使用速度闭环控制，删除之前 non-chainable 的纯力矩 topic。保留 chainable 的力矩接口，chainable 逻辑不做修改。

关于速度控制，分为两种情况：

+ raise：
  分为两个阶段，第一个阶段为上升阶段，第二阶段为 hold。上升阶段使用控制器内部自实现 PID 对 pinion 速度闭环，目标速度由参数指定；到达 `rise_to_holding_frames` 后切换到 `holding_pinion_effort + gravity_ff`。
+ down：
  分为三个阶段：第一个阶段为 PID 控制速度下降，目标速度由参数指定；第一次检测到阻塞后，增加支撑前馈继续下降；第二次检测到阻塞后，只维持 `support_ff + gravity_ff`。

在 PID 之外始终叠加固定的重力前馈 `gravity_ff`。

这里面的所有的速度，力，都是相对于滑动的pinions。

PID 以及两个力前馈均支持通过 subscriber topic 动态调参。

新增 debug topic：

- `~/debug/target_pinion_velocity`
- `~/debug/gravity_ff`
- `~/debug/support_ff`
- `~/debug/down_stage`
- `~/debug/down_block_counter`
- `~/debug/pid/error`
- `~/debug/pid/p_term`
- `~/debug/pid/i_term`
- `~/debug/pid/d_term`
- `~/debug/pid/output`
- `~/debug/pid/integral_state`
