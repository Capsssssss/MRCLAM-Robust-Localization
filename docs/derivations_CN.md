# 从运动模型到 EKF 和 UKF

[返回中文首页](../README_CN.md) · [数据、噪声参数与评分规则](methods.md)

EKF 预测与更新的推导

令位姿为 $s=(x,y,\theta)^\top$，前向速度为 $v$，角速度为 $\omega$。用区间中点的航向 $\phi=\theta+\omega\Delta t/2$ 近似运动方向，令 $d=v\Delta t$。运动增量为 $(d\cos\phi,d\sin\phi,\omega\Delta t)^\top$。前两项对航向求导，得到 $-\Delta y$ 和 $\Delta x$。加上原位姿的导数，得到状态转移雅可比矩阵。

$$
F=\frac{\partial f}{\partial s}=
\begin{bmatrix}
1&0&-\Delta y\\
0&1&\Delta x\\
0&0&1
\end{bmatrix}
$$

设运动噪声 $w$ 与先前估计误差独立且均值为零。对线性化后的误差 $e^-\approx Fe+w$ 求协方差，交叉项为零，得到 $P^-=FPF^\top+Q\Delta t$。这里的 $Q$ 表示单位时间的方差率。对于地标 $(l_x,l_y)$，令 $a=l_x-x$、$b=l_y-y$、$q=a^2+b^2$、$\rho=\sqrt q$。观测模型为 $h=(\rho,\operatorname{atan2}(b,a)-\theta)^\top$。由链式法则可得

$$
d\rho=\frac{a\,da+b\,db}{\rho},\qquad
d\psi=\frac{a\,db-b\,da}{q}-d\theta,\qquad
H=\begin{bmatrix}-a/\rho&-b/\rho&0\\ b/q&-a/q&-1\end{bmatrix}.
$$

注意 $da=-dx$、$db=-dy$，这决定了矩阵中各项的符号。设独立观测噪声的协方差为 $R$，新息 $r=z-h(s^-)$，新息协方差 $S=HP^-H^\top+R$。把方位差折回 $[-\pi,\pi)$。展开后验误差 $e^+=e^- -Kr$ 的协方差，得到

$$
P^+(K)=P^- - KHP^- - P^-H^\top K^\top + KSK^\top.
$$

最小化后验协方差的迹，对 $K$ 求导并令其为零，得到 $2KS-2P^-H^\top=0$。程序求解 $SK^\top=HP^-$，再用 $s^+=s^-+Kr$ 修正位姿。为减少抵消误差，令 $A=I-KH$，使用等价的 Joseph 形式 $P^+=AP^-A^\top+KRK^\top$。在高斯假设下，二维新息的归一化平方 $r^\top S^{-1}r$ 服从两自由度卡方分布，尾概率为 $\exp(-t/2)$，所以 99% 门限为 $-2\log(0.01)\approx9.21034$。

无迹卡尔曼滤波的推导

[UKF 实现](../mrclam/ukf.py)采用 [Wan 与 van der Merwe](https://doi.org/10.1109/ASSPCC.2000.882463) 和 [Julier 与 Uhlmann](https://doi.org/10.1109/JPROC.2003.823141) 介绍的无迹变换。状态维度 $n=3$，本项目取 $\alpha=1$、$\beta=2$、$\kappa=0$，因此 $\lambda=\alpha^2(n+\kappa)-n=0$、$c=n+\lambda=3$。做 Cholesky 分解 $LL^\top=cP$，用下三角矩阵的每一列 $L_i$ 构造一对对称的采样点。

$$
X_0=s,\qquad X_i=s+L_i,\qquad X_{i+n}=s-L_i,\qquad i=1,\ldots,n
$$

$$
W_0^m=\lambda/c=0,\quad W_0^c=W_0^m+1-\alpha^2+\beta=2,\quad
W_i^m=W_i^c=1/(2c)=1/6\quad (i=1,\ldots,6)
$$

七个点的对称偏移在均值中相互抵消，偏移的加权外积之和为 $LL^\top/c=P$，因此在局部坐标下恢复原协方差。变换后的普通坐标用 $W_i^m$ 加权求和。航向和方位角采用下式计算圆均值，避免把接近正负 $\pi$ 的方向平均到零。下文用 $\ominus$ 表示相减后将角度差折回 $[-\pi,\pi)$。

$$
\bar u=\operatorname{atan2}\left(\sum_i W_i^m\sin u_i,\sum_i W_i^m\cos u_i\right)
$$

将七个点分别代入中点运动模型，得到 $Y_i=f(X_i)$，求其加权均值 $s^-$。每个预测区间只加入一次过程噪声。

$$
D_i=Y_i\ominus s^-,\qquad P^-=\sum_i W_i^c D_iD_i^\top+Q\Delta t
$$

用 $(s^-,P^-)$ 重新生成点 $X_i^-$，使观测更新包含本步过程噪声的影响。计算 $Z_i=h(X_i^-)$ 及其加权均值 $\bar z$。令 $A_i=X_i^-\ominus s^-$，$B_i=Z_i\ominus\bar z$。于是新息协方差、状态和观测之间的互协方差分别为

$$
S=\sum_i W_i^c B_iB_i^\top+R,\qquad C=\sum_i W_i^c A_iB_i^\top.
$$

按照与 EKF 相同的最小均方误差推导，得到 $KS=C$。更新后将航向折回主值区间，并对协方差做对称化处理以消除浮点误差。若任一采样点的地标距离小于 $10^{-8}$ 米，方位角不可靠，程序跳过这一条观测。

$$
s^+=s^-+K(z\ominus\bar z),\qquad P^+=P^- - KSK^\top.
$$

一米直行算例

假设初始航向为零、协方差为对角阵，航向标准差为 $\sigma_\theta$。机器人直行一米时，四个非中心点沿 $x$ 前进一米，另两个因航向偏移只前进 $\cos(\sqrt{3}\sigma_\theta)$ 米。中心点的均值权重为零，因此平均前进距离为 $(2+\cos(\sqrt{3}\sigma_\theta))/3$ 米。只要存在小幅航向不确定性，平均位移就会略短于一米。[测试代码](../tests/test_ukf.py)直接验证了这个解析结果，并用中心差分核对了 EKF 线性化。
