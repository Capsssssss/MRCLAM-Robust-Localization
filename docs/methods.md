# Model and evaluation

[English](../README.md) · [简体中文](../README_CN.md) · [中文数学推导](derivations_CN.md)

## Recording and timing

Each run uses one recording and processes each robot independently. The input folder or ZIP must contain **Barcodes.dat**, **Landmark_Groundtruth.dat** and the robot's **RobotN_Groundtruth.dat**, **RobotN_Odometry.dat** and **RobotN_Measurement.dat**, with N from 1 to 5. File definitions are on the [UTIAS dataset page](https://asrl.utias.utoronto.ca/datasets/mrclam/).

1. Sort odometry and observations by time, preserving input order for ties. Keep controls within the robot ground-truth interval. Set time zero at the first retained control.
2. Interpolate the initial position and unwrapped heading from ground truth. From then on, robot ground truth is used only for scoring. The landmark coordinates form a known, fixed map.
3. Resolve barcodes to landmark IDs. Exclude robot-to-robot sightings. Hold the previous speed and yaw rate between control timestamps. Split prediction at every landmark observation, including for odometry alone. Apply measurements at a control timestamp before recording that estimate.

## Deriving the EKF update

The state is $s=(x,y,\theta)^\top$. Use the midpoint heading $\phi=\theta+\omega\Delta t/2$ and distance $d=v\Delta t$. The motion increment is $(d\cos\phi,d\sin\phi,\omega\Delta t)^\top$. Differentiating its first two entries with respect to heading gives $-\Delta y$ and $\Delta x$. The Jacobian of the full motion is

$$
F=\frac{\partial f}{\partial s}=
\begin{bmatrix}
1&0&-\Delta y\\
0&1&\Delta x\\
0&0&1
\end{bmatrix}
$$

With independent, zero-mean additive motion noise $w$, propagation of the linearized error $e^-\approx Fe+w$ gives $P^-=FPF^\top+Q\Delta t$. Here $Q$ is a variance rate. For landmark $(l_x,l_y)$ take $a=l_x-x$, $b=l_y-y$, $q=a^2+b^2$ and $\rho=\sqrt q$. The measurement is $h=(\rho,\operatorname{atan2}(b,a)-\theta)^\top$. Applying the chain rule gives

$$
d\rho=\frac{a\,da+b\,db}{\rho},\qquad
d\psi=\frac{a\,db-b\,da}{q}-d\theta,\qquad
H=\begin{bmatrix}-a/\rho&-b/\rho&0\\ b/q&-a/q&-1\end{bmatrix}.
$$

The signs follow from $da=-dx$ and $db=-dy$. For independent sensor noise with covariance $R$, let $r=z-h(s^-)$ and $S=HP^-H^\top+R$. Expanding the covariance of $e^+=e^- -Kr$ gives

$$
P^+(K)=P^- - KHP^- - P^-H^\top K^\top + KSK^\top.
$$

Minimizing its trace gives $2KS-2P^-H^\top=0$. Solve $SK^\top=HP^-$ and apply $s^+=s^-+Kr$. The code uses the equivalent Joseph covariance expression in the settings section. The 99% gate follows from the two-dimensional chi-square tail $\Pr(X>t)=\exp(-t/2)$ under the Gaussian model, so $t=-2\log(0.01)$.

## Scaled unscented Kalman filter

The [UKF implementation](../mrclam/ukf.py) follows the unscented transform described by [Wan and van der Merwe](https://doi.org/10.1109/ASSPCC.2000.882463) and [Julier and Uhlmann](https://doi.org/10.1109/JPROC.2003.823141). Use $n=3$, $\alpha=1$, $\beta=2$, $\kappa=0$, $\lambda=\alpha^2(n+\kappa)-n=0$ and $c=n+\lambda=3$. Choose the lower triangular Cholesky factor $LL^\top=cP$. Each column $L_i$ supplies two opposite offsets.

$$
X_0=s,\qquad X_i=s+L_i,\qquad X_{i+n}=s-L_i,\qquad i=1,\ldots,n
$$

$$
W_0^m=\lambda/c=0,\quad W_0^c=W_0^m+1-\alpha^2+\beta=2,\quad
W_i^m=W_i^c=1/(2c)=1/6\quad (i=1,\ldots,6)
$$

The offsets cancel in the mean and their weighted outer products sum to $LL^\top/c=P$ in local coordinates. For any transformed points $Y_i$, average linear coordinates with $W_i^m$. For an angle $u$ use the circular mean below and wrap each angular difference into $[-\pi,\pi)$. Denote this wrapped subtraction by $\ominus$.

$$
\bar u=\operatorname{atan2}\left(\sum_i W_i^m\sin u_i,\sum_i W_i^m\cos u_i\right)
$$

Propagate all seven points through the midpoint model. Take the weighted mean $s^-$ of $Y_i=f(X_i)$. Add process noise once per prediction interval.

$$
D_i=Y_i\ominus s^-,\qquad P^-=\sum_i W_i^c D_iD_i^\top+Q\Delta t
$$

Regenerate points $X_i^-$ from $(s^-,P^-)$ to include process noise in the correction. Project $Z_i=h(X_i^-)$ and compute the mean $\bar z$. Set $A_i=X_i^-\ominus s^-$ and $B_i=Z_i\ominus\bar z$.

$$
S=\sum_i W_i^c B_iB_i^\top+R,\qquad C=\sum_i W_i^c A_iB_i^\top.
$$

The same least-squares argument gives $KS=C$. Wrap the updated heading and symmetrize the covariance to remove floating-point asymmetry. A predicted range below $10^{-8}$ m at any point makes the bearing undefined, so the UKF skips that observation.

$$
s^+=s^-+K(z\ominus\bar z),\qquad P^+=P^- - KSK^\top.
$$

### A one-metre check

Start at zero heading with diagonal covariance and heading standard deviation $\sigma_\theta$. For a straight one-metre step, four off-centre points advance one metre along $x$. Two advance $\cos(\sqrt{3}\sigma_\theta)$ metres along $x$. Their weighted mean displacement is $(2+\cos(\sqrt{3}\sigma_\theta))/3$. The [tests](../tests/test_ukf.py) verify this result and check EKF linearization by finite differences.

## Filter settings

The EKF uses $A=I-KH$ and the Joseph form

$$
P^+=AP^-A^\top+KRK^\top.
$$

All estimators use the same initial pose and midpoint motion. The EKF variants and UKF share the following covariance settings. EKF skips singular measurements with predicted range below $10^{-8}$ m.

| Setting | Value |
|---|---|
| Initial covariance | $\operatorname{diag}(0.05^2,0.05^2,0.05^2)$ |
| Process variance rate $Q$ | $\operatorname{diag}(0.05^2,0.05^2,0.08^2)$ per second |
| Measurement covariance $R$ | $\operatorname{diag}(0.15^2,0.08^2)$ in squared metres and squared radians |
| 99% gate | Accept if $r^\top S^{-1}r\leq 9.21034$ using two degrees of freedom |

Odometry skips all measurement updates. The standard EKF accepts every nonsingular update. The gated EKF leaves the predicted state and covariance unchanged when the test fails.

## Innovation saturation

The [discrete IS-EKF of Fang, Haile and Wang](https://www.merl.com/publications/docs/TR2021-078.pdf) limits the innovation before correcting the predicted state. See equations (3), (9) and (10). This implementation uses the nonlinear range and wrapped bearing residual and normalizes each channel by its own sensor standard deviation $s_i$.

For each channel, set $u_i=r_i/s_i$. Use the current bound for the correction, then advance both auxiliary variables using their previous values and the original normalized residual.

$$
\tilde r_i=s_i\,\operatorname{clip}(u_i,-\sqrt{\sigma_i},\sqrt{\sigma_i})
$$

$$
\sigma_i^{+}=0.98\sigma_i+0.40\epsilon_i\exp(-\epsilon_i),\qquad
\epsilon_i^{+}=0.50\epsilon_i+0.40u_i^2
$$

The update uses $K\tilde r$ with the same gain and covariance formula as the standard EKF. Initialize each channel with $\sigma_i=9$ and $\epsilon_i=0.5$ once per robot. All landmarks share this pair of channels. The numerical settings are fixed for this benchmark. IS-EKF runs without the 99% gate.

## Scoring

At each retained odometry timestamp, compute Euclidean position error in metres. Interpolate the reference position linearly. Exclude samples strictly inside a ground-truth gap longer than 0.5 s. Include exact reference timestamps on either side. These exclusions affect scoring only.

| CSV field | Meaning |
|---|---|
| **robot**, **method** | Robot ID and estimator |
| **samples** | Supported odometry timestamps |
| **observations** | In-range landmark readings presented to the replay loop |
| **updates** | Applied corrections, zero for odometry |
| **clipped** | Observations with at least one saturated channel |
| **rmse_m** | Square root of the sample mean of squared position errors |
| **p95_m** | 95th percentile of position errors |

Each sample carries equal weight. The plot groups errors in one-second bins, and the overall score uses the original samples. The comparison script checks integer counts exactly and allows relative tolerance $10^{-6}$ or absolute tolerance $10^{-8}$ m for distances. Small numerical changes can alter a gate decision and later estimates.
