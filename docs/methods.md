# Model and evaluation

[English](../README.md) · [简体中文](../README_CN.md)

## Recording and timing

Each run uses one recording and processes each robot independently. The input folder or ZIP must contain **Barcodes.dat**, **Landmark_Groundtruth.dat** and the robot's **RobotN_Groundtruth.dat**, **RobotN_Odometry.dat** and **RobotN_Measurement.dat**, with N from 1 to 5. File definitions are on the [UTIAS dataset page](https://asrl.utias.utoronto.ca/datasets/mrclam/).

1. Sort odometry and observations by time, preserving input order for ties. Keep controls within the robot ground-truth interval. Set time zero at the first retained control.
2. Interpolate the initial position and unwrapped heading from ground truth. From then on, robot ground truth is used only for scoring. The landmark coordinates form a known, fixed map.
3. Resolve barcodes to landmark IDs. Exclude robot-to-robot sightings. Hold the previous speed and yaw rate between control timestamps. Split prediction at every landmark observation, including for odometry alone. Apply measurements at a control timestamp before recording that estimate.

## Common EKF

For state $(x,y,\theta)$, speed $v$, yaw rate $\omega$ and time step $\Delta t$, the midpoint motion model uses $\phi=\theta+\omega\Delta t/2$.

$$
\Delta x=v\Delta t\cos\phi,\qquad
\Delta y=v\Delta t\sin\phi,\qquad
\Delta\theta=\omega\Delta t
$$

The prediction uses $P^-=FPF^\top+Q\Delta t$, where $F$ is the motion Jacobian. For a landmark offset $(d_x,d_y)$, the predicted measurement is

$$
h=\begin{bmatrix}
\sqrt{d_x^2+d_y^2}\\
\operatorname{atan2}(d_y,d_x)-\theta
\end{bmatrix}.
$$

Wrap headings and bearing residuals to $[-\pi,\pi)$. Skip singular updates with predicted range below $10^{-8}$ m. For residual $r=z-h$, observation Jacobian $H$ and covariance $S=HP^-H^\top+R$, solve for the gain $K=P^-H^\top S^{-1}$. The EKF adds $Kr$ to the predicted state. The covariance uses the Joseph form with $A=I-KH$.

$$
P^+=AP^-A^\top+KRK^\top
$$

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
