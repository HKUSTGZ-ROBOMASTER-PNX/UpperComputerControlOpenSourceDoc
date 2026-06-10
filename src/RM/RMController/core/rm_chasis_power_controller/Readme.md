# rm_chasis_power_controller

西交利物浦大学的功率控制算法实现

# 资料

[https://github.com/MaxwellDemonLin/Motor-modeling-and-power-control](https://github.com/MaxwellDemonLin/Motor-modeling-and-power-control)

[「2019」「RM圆桌」第六期 功率控制飞驰人生-RoboMaster 社区](https://bbs.robomaster.com/article/5561?source=4)

[【RM2024-功率控制算法开源（含舵轮，轮腿，全自动调参）】香港科技大学ENTERPRIZE战队-RoboMaster 社区](https://bbs.robomaster.com/article/54121?source=4)

[【RM2023-电机功率模型与功率控制开源】西交利物浦大学-RoboMaster 社区](https://bbs.robomaster.com/article/9438?source=4)

<aside>
😃

感谢开源

</aside>

# 目标

1. 实现电机功率的预测
2. 实现根据总功率的功率重新分配。

# 符号约定&假设

## 定义

1. $I_{ref}$ 发送给电机的力矩电流，单位为 $A$
2. $I_{state}$ 接收到的电机的力矩电流，单位为 $A$
3. $\omega_{state}$ 电机的当前转速（电机CAN返回的内容），单位为 $\text{rad} \cdot \text s^{-1}$ 
4. $\tau_{ref}$ PID输出得到的控制力矩，单位 $N\cdot m$， $I_{ref} C_T = \tau_{ref}$
5. $C_T$ 力矩电流常数 $N\cdot m A^{-1}$
6. $P_{in}$ 预测的电调实际输入功率，单位 $W$
7. $P_{loss}$ 预测的由于其他损失导致的功率浪费
8. $P_{m}$ 预测的转化为动能的功率

## 假设

1. $I_{ref} = I_{state}$
   
    即力矩电流的变化是瞬时的，给电调发一个ref，它可以在极短的时间内达到这个值（根据参考文章，此假设成立）。但是也至少是后1-2个周期(ms)了
    
    ![image.png](./assert/image.png)
    

# 预测

由于得到的电流并非实际流向电机的电流，而是力矩电流，所以不能使用 $P=UI$算。

我们有一下拟合公式：

$$
\begin{aligned} P_{in} &= P_m + P_{loss} \\ P_m &=\omega_{state} \tau_{ref}\\P_{loss} &= k_1\omega_{state}^2 + k_2 I_{ref}^2 + \alpha \end{aligned}
$$

其中 $k_1,k_2,\alpha$ 为需要拟合的系数。

$P_m =\omega_{state} \tau_{ref}$ 表示了电机的输出功率，也就是做的有用功。

$P_{loss} = k_1\omega_{state}^2 + k_2 I_{ref}^2 + \alpha$  中

- $k_1\omega_{state}^2$  表示电机由于转速产生的损耗，包括**磁场的涡流损耗，润滑油的粘性摩擦，磁滞损耗等。**如果有必要，可以增加一次项使模型更加精准。
- $k_2 I_{ref}^2$ 表示电机发热损耗，也就是焦耳定律。
- $\alpha$ 表示静态功率，包含可能的静态功率。

<aside>
😃

可能的改进方向

1. 温度对于系数 $k_2$ 的影响
</aside>

如果我们希望电机在一个恒定的功率下运动，期望的输入力矩可以由以下的二次方程解出

$$
k_1\omega_{state}^2 + k_2 I_{ref}^2 + \alpha + \omega_{state} \tau_{ref} = P\\I_{ref} C_{\tau} = \tau_{ref}
$$

$$
\tau_{ref} = \frac{-\omega\pm \sqrt{\omega^2-4k_2C_{\tau}^{-2} (k_1\omega^2+\alpha -P)} }{2k_2C_{\tau}^{-2}}
$$

如果 $P > k_1\omega^2+\alpha$ ，那么这个解将会是一正一负。原文选择的是和PID输入方向相反的值，这里为了避免可能的特殊情况，使用和输入PID绝对值相差较小的那个解。

# 分配

## 控制流程

上游多个PID控制器给出目标力矩 $\tau_{pid}$，输入功率控制器，功率控制器更具当前设置的能量上限与每个电机对应的模型参数预测当前功率。根据预测的功率对每个电机的功率进行重新分配，然后再反算出每个电机所需要的力矩，输入到底层通信部分。

## 分配逻辑

参考开源，分配逻辑如下

- $P_{max}$ 最大功率
- $P_{cmd}$ 某个电机根据输入的力矩预测出来的功率
- $k = \frac{P_{max}}{\sum P_{cmd}}$ 功率缩放系数，如果 $k>1$ 则不放缩。
- $P^\prime$ 缩放后的功率
  
    $$
    P_{cmd} = \left\{ \begin{aligned} &k\times P_{cmd} &P_{cmd} > 0 \\ &P_{cmd} &P_{cmd} <= 0\end{aligned}\right.
    $$

# 拟合

## 拟合模型

本实现采用**在线参数拟合**方式，即在控制运行过程中实时调整拟合参数，无需离线建模。

拟合采用非线性模型：

$$
P_{measured} = k_1 \omega^2 + k_2 \tau_{state}^2 + \alpha + \omega \cdot \tau_{state}
$$

其中：
- $P_{measured}$ 为电调反馈的实际输入功率
- $\omega$ 为电机实际转速（rad/s）
- $\tau_{state}$ 为电机实际力矩（N·m）
- $k_1, k_2, \alpha$ 为待拟合参数

## 线性化处理

为了使用线性参数拟合算法，将模型改写为线性形式：

$$
P_{measured} - \omega \cdot \tau_{state} = k_1 \omega^2 + k_2 \tau_{state}^2 + \alpha
$$

定义损耗功率：

$$
P_{loss} = P_{measured} - \omega \cdot \tau_{state}
$$

则拟合问题转化为线性回归：

$$
P_{loss} = k_1 \omega^2 + k_2 \tau_{state}^2 + \alpha
$$

令 $\phi = [\omega^2, \tau_{state}^2, 1]^T$，$\theta = [k_1, k_2, \alpha]^T$，则：

$$
P_{loss} = \phi^T \theta
$$

## 递归最小二乘（RLS）算法

### 算法原理

在线参数拟合采用**递归最小二乘（RLS, Recursive Least Squares）**算法，支持遗忘因子以适应系统参数时变。

设第 $n$ 次更新时的参数估计为 $\hat{\theta}_n$，则：

$$
\hat{\theta}_n = \hat{\theta}_{n-1} + K_n (P_{loss,n} - \phi_n^T \hat{\theta}_{n-1})
$$

其中 $K_n$ 为卡尔曼增益：

$$
K_n = \frac{P_{n-1} \phi_n}{\lambda + \phi_n^T P_{n-1} \phi_n}
$$

协方差矩阵更新：

$$
P_n = \frac{1}{\lambda} \left( P_{n-1} - \frac{P_{n-1} \phi_n \phi_n^T P_{n-1}}{\lambda + \phi_n^T P_{n-1} \phi_n} \right)
$$

其中 $\lambda \in (0, 1]$ 为遗忘因子（本实现中 $\lambda = 0.99$）。

### 遗忘因子的作用

遗忘因子 $\lambda < 1$ 使得旧数据的权重逐步降低，新数据的权重更大，使算法能够跟踪参数的缓慢变化：

- $\lambda = 1$：标准最小二乘，赋予所有历史数据相等权重（固定系数）
- $\lambda = 0.99$：指数遗忘，使 $n$ 步前的数据权重为 $\lambda^n$

### 初始化

- 初始参数：$\hat{\theta}_0 = [k_{1,init}, k_{2,init}, \alpha_{init}]^T$
- 初始协方差：$P_0 = p_0 \cdot I$，其中 $p_0$ 为初始值（本实现中 $p_0 = 1.0$）

### 收敛特性

在持续激励输入下，RLS 算法保证：

1. **参数收敛**：$\hat{\theta}_n \to \theta^*$（真实参数）
2. **误差衰减**：拟合误差指数衰减
3. **在线自适应**：无需等待离线计算，实时更新

实验验证（参见test.cpp）表明，在1000次迭代下，算法能够精确拟合已知系统参数。

## 实现细节

### 更新步骤

每个控制周期的拟合过程：

1. **读取当前状态**：获取 $\omega, \tau_{state}, P_{measured}$
2. **计算回归向量**：$\phi = [\omega^2, \tau_{state}^2, 1]^T$
3. **计算损耗功率**：$P_{loss} = P_{measured} - \omega \cdot \tau_{state}$
4. **RLS更新**：用 $(\phi, P_{loss})$ 更新 $\hat{\theta}$ 和 $P$
5. **发布参数**：将 $\hat{\theta}$ 通过ROS topic实时发布

### 特殊处理

- 当 $P_{measured}$ 为0时（电机停止），跳过拟合以避免噪声干扰
- 遇到异常数据时，自动忽略该样本

