# rm_half_differential_effort_controller

半差速器驱动

![](./image.jpg)

其中pitch轴的位置读数直接由 pitch_motor + 减速比得出，roll轴位置需要计算。

做以下符号约定

电机的转轴均指向右

+ roll_motor: 连接到roll轴的电机
+ pitch_motor: 连接到pitch轴的电机
+ $ k_{roll} $: roll 轴减速比
+ $ k_{pitch} $: pitch 轴减速比
+ $ k_{\text{pitch roll radius}} $ 在ptich轴转动但是roll轴不转动时，roll轴电机需要转动的角度与pitch轴转动角度之比，这里为1
+ $ p/v/e_{pitch} $: pitch 轴的输出位置，速度，力矩
+ $ p/v/e_{roll} $: roll 轴的输出位置，速度，力矩
+ $ v/e_{pitch_{motor}} $ pitch 轴电机的输出速度，力矩
+ $ v/e_{roll_{motor}} $ roll 轴电机的输出速度，力矩
+ $ \Delta p_{pitch_{motor}} $ pitch 轴电机的置零后累计的转动角度
+ $ \Delta p_{roll_{motor}} $ roll 轴电机的置零后累计的转动角度
+ $ p_{init_{pitch/roll}} $ pitch/roll 置零时的位置。

其中减速比指的是 输出轴/输入轴

**位置推导**

已知

$$
p_{pitch} = p_{init_{pitch}} + \frac{\Delta p_{pitch_{motor}} }{ k_{pitch} }\\
\Delta p_{pitch} = \frac{\Delta p_{pitch_{motor}} }{ k_{pitch} }
$$

$$
p_{roll} = p_{init_{roll}} + \frac{\Delta p_{roll_{motor}}}{k_{roll}} - \frac{\Delta p_{pitch} * k_{\text{pitch roll radius}}}{k_{roll}} \\
p_{roll} = p_{init_{roll}} + \frac{\Delta p_{roll_{motor}}}{k_{roll}} - \frac{\Delta p_{pitch_{motor}} * k_{\text{pitch roll radius}}}{ k_{pitch} * k_{roll} } 
$$

**速度推导**

直接对于位置结果求导

$$
v_{pitch} = \frac{v_{pitch_{motor}}} { k_{pitch}}
$$

$$
v_{roll} = \frac{v_{roll_{motor}}}{k_{roll}} - \frac{v_{pitch_{motor}} * k_{\text{pitch roll radius}}}{ k_{pitch} * k_{roll} } 
$$

**力矩推导**

根据功率守恒公式求得力矩等式有

$$
e_{pitch} * v_{pitch} + e_{roll} * v_{roll} = e_{pitch_{motor}} * v_{pitch_{motor}} + e_{roll_{motor}} * v_{roll_{motor}}
$$

展开左侧，将 $v_{pitch}, v_{roll}$ 展开为 $v_{pitch_{motor}}, v_{roll_{motor}}$

$$
\begin{aligned}
e_{pitch} * v_{pitch} + e_{roll} * v_{roll} &= e_{pitch} * \frac{v_{pitch_{motor}}} { k_{pitch}} + e_{roll} * (\frac{v_{roll_{motor}}}{k_{roll}} - \frac{v_{pitch_{motor}} * k_{\text{pitch roll radius}}}{ k_{pitch} * k_{roll} } )
\\&= v_{pitch_{motor}} *(\frac{e_{pitch}}{k_{pitch}} - \frac{e_{roll} * k_{\text{pitch roll radius}}}{ k_{pitch} * k_{roll} }) + v_{roll_{motor}} * \frac{e_{roll}}{k_{roll}}
\end{aligned}
$$

由于等式对于任意 $ v_{pitch_{motor}}, v_{roll_{motor}} $ 成立

$$
v_{pitch_{motor}} *(\frac{e_{pitch}}{k_{pitch}} - \frac{e_{roll} * k_{\text{pitch roll radius}}}{ k_{pitch} * k_{roll} }) + v_{roll_{motor}} * \frac{e_{roll}}{k_{roll}} = e_{pitch_{motor}} * v_{pitch_{motor}} + e_{roll_{motor}} * v_{roll_{motor}}
$$

由对比系数得

$$
e_{pitch_{motor}} = \frac{e_{pitch}}{k_{pitch}} - \frac{e_{roll} * k_{\text{pitch roll radius}}}{ k_{pitch} * k_{roll} }\\
e_{roll_{motor}} = \frac{e_{roll}}{k_{roll}}
$$

**关节力矩 -> 电机力矩**

由上式直接得到

$$
e_{pitch_{motor}} = \frac{e_{pitch}}{k_{pitch}} - \frac{e_{roll} * k_{\text{pitch roll radius}}}{ k_{pitch} * k_{roll} }\\
e_{roll_{motor}} = \frac{e_{roll}}{k_{roll}}
$$

