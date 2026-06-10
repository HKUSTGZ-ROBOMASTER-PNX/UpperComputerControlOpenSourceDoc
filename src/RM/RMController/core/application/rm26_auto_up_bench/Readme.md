# rm26_auto_up_bench

RM26 赛季自动上台阶程序

输入为一个 std_srvs::srv::Trigger / action 以触发上台阶流程。

上台阶流程触发如下：

+ 在真正执行上台阶流程前，先调用底盘控制源服务，检查 `chassis_twist_topic` 是否在控制模式列表中
+ 调用底盘控制源服务获取当前控制模式并记录下来
+ 如果当前控制模式不是 `chassis_twist_topic`，则切换到底盘控制模式 `chassis_twist_topic`
+ 通过一个 std_srvs::srv::Trigger 触发机械臂支撑
+ 等待指定时间 1 等待机械臂到位
+ 发布一个类型为 geometry_msgs/msg/TwistStamped 的速度指定秒，然后发送一个速度为 0 的数据作为结束。其中 header.frame_id 由参数指定。
+ 发布一个类型为 std_msgs/msg/Bool 的topic，触发机械臂升起，默认topic为 /arm_pose_sender/pass_step/trigger
+ 等待由参数 wait_after_arm_raise_sec 指定的时间，等待机械臂升起动作完成
+ 向参数 rear_support_enable_topics 配置的一个或多个 std_msgs/msg/Bool topic 发布 true，开启后端支撑
+ 等待指定时间 2 等待支撑到位
+ 发布一个类型为 geometry_msgs/msg/TwistStamped 的速度指定秒，然后发送一个速度为 0 的数据作为结束。其中 header.frame_id 由参数指定。
+ 向参数 rear_support_retract_topics 配置的一个或多个 std_msgs/msg/Bool topic 发布 true，收起后端支撑
+ 发布一个类型为 std_msgs/msg/Bool 的topic，让机械臂回位，默认topic为 /arm_pose_sender/home/trigger
+ 在流程结束时恢复原本的底盘控制模式；如果主流程本身成功但恢复失败，则整个流程返回失败；如果主流程本身已经失败或取消，则保留原状态并在返回信息中追加恢复失败原因
+ 返回成功。

对于 action：

+ 如果 cancel 已经被接受，则最终终态保持为 `canceled`
+ 即使之后恢复原控制模式失败，也会通过 `result.success = false` 和 `result.message` 暴露错误原因

其中的所有参数通过 generate_parameter_library 生成，所有时间，服务名称，topic名称等都通过参数指定。

默认会调用如下底盘控制源服务：

+ `/remote_controller/get_chassis_control_source_list`
+ `/remote_controller/get_current_chassis_control_source`
+ `/remote_controller/set_current_chassis_control_source`

注意：

+ `chassis_twist_topic` 现在同时承担两层含义：
+ 1. `geometry_msgs/msg/TwistStamped` 的发布 topic
+ 2. 目标底盘控制模式名
+ 因此该参数必须和 remote controller 控制源列表中的一个 source 完全一致

所有的代码都为四格缩进

在完成每个功能之后，都需要调用subagent进行代码审查
