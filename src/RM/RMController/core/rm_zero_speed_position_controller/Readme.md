# rm_zero_speed_position_controller

使用PID对于位置和速度进行控制，使用双环PID/纯速度PID进行控制。PID自己实现，需要有如下的参数：

+ kp/ki/kd
+ integral_limit
+ max_output
+ 使用积分先行
+ 使用分段积分
+ 摩擦力参数：库伦摩擦+与速度正相关的摩擦
+ 前馈力矩

有两种控制模式：

+ position_speed
+ only_speed

分别对应输入为纯速度或者速度位置。

这是一个链式控制器，其既可以接受来自上游的命令，也可以接受来自topic的数据。通过一个chainable参数进行控制。

控制器支持置零，置零的原因为有一些电机下电零点会丢失。同时也支持不丢零点的电机。通过参数控制。

整个代码的参数通过 generate_parameter_library 实现。

置零的代码参考 core/rm_differential_effort_controller

你在功能完成后需要调用subagent进行代码审查。

你不需要负责 git 提交