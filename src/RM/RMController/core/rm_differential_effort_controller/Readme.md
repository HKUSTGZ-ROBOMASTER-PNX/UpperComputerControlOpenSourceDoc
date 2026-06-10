# rm_differential_effort_controller

将两个电机转换为差速器的两个关节，目前暴露的接口为 effort，state为position，velocity，effort.

模型定义如下

![](./draft.jpg)

其中电机直接接入的齿轮(pitch)的半径为 $r_2$，roll轴齿轮半径为 $r_1$

令参数 gear_ratio $k = \frac{r_2}{r_1}$

roll的旋转轴为从两个pitch轴电机方向指向另一边，两个电机与pitch轴电机的旋转轴均为从右指向左

最终暴露的state接口为：

+ controller_name/roll_joint_name/position
+ controller_name/roll_joint_name/velocity
+ controller_name/roll_joint_name/effort
+ controller_name/pitch_joint_name/position
+ controller_name/pitch_joint_name/velocity
+ controller_name/pitch_joint_name/effort

ref接口为

+ controller_name/roll_joint_name/effort
+ controller_name/pitch_joint_name/effort

## 公式


+ $T_{roll}$ roll轴力矩
+ $T_{pitch}$ pitch轴力矩
+ $T_{left_motor}$ 左边电机力矩
+ $T_{right_motor}$ 右边电机力矩
+ $\theta_{roll}$ roll轴角度
+ $\omega_{roll}$ roll轴角速度
+ $\theta_{pitch}$ pitch轴角度
+ $\omega_{pitch}$ pitch轴角速度
+ $\theta_{left_motor}$ left_motor轴在标零后累计运动的角度
+ $\omega_{left_motor}$ left_motor角速度
+ $\theta_{right_motor}$ right_motor轴在标零后累计运动的角度
+ $\omega_{right_motor}$ right_motor角速度

### 力矩

+ $T_{left_motor} = \frac{1}{2} T_{pitch} + \frac{k}{2} T_{roll}$
+ $T_{right_motor} = \frac{1}{2} T_{pitch} - \frac{k}{2} T_{roll}$
+ $T_{pitch}=T_{left_motor} + T_{right_motor}$
+ $T_{roll}=\frac{1}{k}(T_{left_motor} - T_{right_motor})$

### 速度/位置

+ $\theta_{left_motor} = \frac{1}{k}\theta_{roll} + \theta_{pitch}  $
+ $\theta_{right_motor} = -\frac{1}{k}\theta_{roll} + \theta_{pitch}  $
+ $\theta_{pitch} = \frac{1}{2}(\theta_{left_motor} + \theta_{right_motor})  $
+ $\theta_{roll} = \frac{k}{2}(\theta_{left_motor} + \theta_{right_motor})  $

+ $\omega_{left_motor} = \frac{1}{k}\omega_{roll} + \omega_{pitch}  $
+ $\omega_{right_motor} = -\frac{1}{k}\omega_{roll} + \omega_{pitch}  $
+ $\omega_{pitch} = \frac{1}{2}(\omega_{left_motor} + \omega_{right_motor})  $
+ $\omega_{roll} = \frac{k}{2}(\omega_{left_motor} + \omega_{right_motor})  $