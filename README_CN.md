# 基于 UTIAS MR.CLAM 的机器人定位复现

[English](README.md) · [中文数学推导](docs/derivations_CN.md) · [模型与参数](docs/methods.md) · [完整结果](results/metrics.csv)

**[九组数据集实验报告](docs/benchmark_CN.md)** · 45 条轨迹、六种方法、三轮独立回放，比较定位精度、实际耗时、CPU 时间和内存占用。下方示例使用 Dataset 1。

在已知地标地图和初始位姿的条件下，分别估计每台机器人的运动轨迹。一次运行可比较六种方法，包括纯里程计、标准扩展卡尔曼滤波（EKF）、99% 卡方门控 EKF、新息饱和 EKF（IS-EKF）、无迹卡尔曼滤波（UKF）和 Bootstrap 粒子滤波（PF）。

项目复现了 [Fang 等人](https://www.merl.com/publications/TR2021-078) 的离散时间 IS-EKF 算法。这里将它应用于 MR.CLAM 的真实距离和方位观测，使用本项目的传感器模型和参数。下表是本项目实测结果，原文的仿真实验不在复现范围内。

![机器人 1 前 90 秒的参考轨迹与六种方法的估计轨迹](results/trajectories.png)

六幅图的坐标比例相同。虚线为参考轨迹，圆点和方块分别标出起点与终点。轨迹图默认展示前 90 秒，误差图与表格使用全程数据。

## 复现 Dataset 1 实验

在仓库根目录使用 Python 3.10 或更高版本。示例结果的运行环境为 Python 3.14.7、NumPy 2.5.4 和 Matplotlib 3.11.2。

```sh
python -m venv .venv
```

在 PowerShell 中运行 `.\.venv\Scripts\Activate.ps1`，在 Bash 中运行 `source .venv/bin/activate`。安装依赖后即可用合成数据测试，无需下载数据集。

```sh
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
```

从 [UTIAS 官网](https://asrl.utias.utoronto.ca/datasets/mrclam/#Download) 下载 Dataset 1，保存为 `data/MRCLAM_Dataset1.zip`，也可直接把命令中的路径换成本地 ZIP 或已解压的单组数据目录。官网使用 FTP 链接，如浏览器无法打开，可用 FTP 客户端下载。仓库不包含原始数据。

```sh
python -m mrclam data/MRCLAM_Dataset1.zip --robots 1 2 3 4 5 --particles 512 --seeds 42 43 44 45 46 --output runs/dataset1
python tests/compare_metrics.py runs/dataset1/metrics.csv --pf-runs runs/dataset1/pf_runs.csv
```

第二条命令会核对 30 行算法对照结果和 25 行 PF 重复实验记录。只看单台机器人时，可用解压目录运行 `python -m mrclam data/MRCLAM_Dataset1 --robots 3`。默认输出到 `runs/latest`，再次使用同一输出目录会覆盖其中的五个同名文件。

- `metrics.csv` 包含评分样本数、地标观测数、更新次数、限幅次数、位置均方根误差和位置误差的第 95 百分位数。
- `errors.png` 展示命令中第一台机器人的每秒位置均方根误差。左侧标注为全程均方根误差。
- `trajectories.png` 展示第一台机器人的平面轨迹。添加 `--trajectory-seconds 30` 查看前 30 秒，或用 `--trajectory-seconds 0` 查看全程。此选项只改变轨迹图。

- `pf_runs.csv` 记录每台机器人、每个种子的误差、重采样次数和重采样前的平均有效样本量（ESS）。
- `particles.png` 展示第一台机器人一次观测更新前后的粒子分布和前 100 次更新的 ESS。

默认使用 512 个粒子和种子 42。上面的完整命令指定了五个种子。只有 PF 会重复运行，首个种子用于主表及图形。各机器人都从指定种子重新初始化，改变机器人顺序不会改变结果。不同 NumPy 版本和硬件上的微小数值差异可能改变重采样结果。

## Dataset 1 实测结果

![机器人 1 的六种定位方法每秒位置均方根误差](results/errors.png)

表中位置均方根误差（RMSE）的单位为米，数值越小越好。六种方法对每台机器人使用相同的评分时刻。

| 机器人 | 纯里程计 | EKF | 99% 门控 EKF | IS-EKF | UKF | PF (42) |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 5.145 | 1.812 | **0.218** | 1.291 | 1.808 | 1.481 |
| 2 | 4.495 | 1.793 | **0.201** | 0.671 | 1.784 | 1.109 |
| 3 | 6.181 | 1.347 | **0.272** | 1.379 | 1.347 | 0.707 |
| 4 | 1.661 | 2.720 | **0.299** | 3.023 | 2.694 | 2.114 |
| 5 | 6.261 | 1.807 | **0.262** | 1.151 | 1.804 | 1.163 |

按未舍入的结果，五台机器人的 UKF 位置 RMSE 均比标准 EKF 略低。机器人 3 的差值仅约 0.00031 米，因此两者在表中均为 1.347 米。机器人 4 的差值最大，约为 0.027 米。

在这组数据和当前参数下，99% 门控 EKF 在五台机器人上的误差均为最低。IS-EKF 相比标准 EKF 在机器人 1、2、5 上降低了误差，在机器人 3、4 上误差更高。方法排名会随数据和参数变化。本实验只使用静态地标观测，各台机器人独立定位。

## PF 对随机种子有多敏感？

[全部运行结果](results/pf_runs.csv)包含每台机器人的五次回放。表中统计量基于种子 42 至 46 各自的全程位置 RMSE，单位为米。标准差使用样本标准差。

| 机器人 | 均值 | 标准差 | 最小值 | 最大值 |
|---:|---:|---:|---:|---:|
| 1 | 1.449 | 0.040 | 1.381 | 1.481 |
| 2 | 1.126 | 0.011 | 1.109 | 1.139 |
| 3 | 0.723 | 0.012 | 0.707 | 0.739 |
| 4 | 2.182 | 0.162 | 2.026 | 2.394 |
| 5 | 1.153 | 0.014 | 1.133 | 1.169 |

在这五个种子下，每台机器人的 PF 误差都低于标准 EKF 和 UKF，高于 99% 门控 EKF。机器人 4 的波动最大。机器人 5 的 PF 结果分布在 IS-EKF 的两侧，可见单个种子的排名可能随抽样改变。此处只评测了 Dataset 1。

![机器人 1 的粒子权重、重采样副本数和有效样本量](results/particles.png)

机器人 1 使用种子 42，在 4.932 秒时发生首次重采样。第二次有效观测更新后，ESS 从上次更新的约 261 降至约 138，低于阈值 256。上排彩色点的面积分别表示更新前权重、更新后权重、父粒子被选中的次数，各图独立缩放。下排红点标出触发重采样的更新。

## 代码导读

[数据读取](mrclam/data.py) 负责时间对齐和条码映射，[EKF](mrclam/filters.py)、[UKF](mrclam/ukf.py) 和 [PF](mrclam/pf.py) 分别实现预测与观测更新，[回放程序](mrclam/replay.py) 按时间处理事件并评分。[方法说明](docs/methods.md) 列出了公式、参数和评分规则。

## 来源与使用说明

本仓库独立实现了相关算法。[指标表](results/metrics.csv)、[粒子图](results/particles.png)、[轨迹图](results/trajectories.png)和[误差图](results/errors.png)由本项目在 UTIAS MR.CLAM Dataset 1 上运行生成。请从 [UTIAS 官网](https://asrl.utias.utoronto.ca/datasets/mrclam/)获取数据，并按官网要求引用 Leung 等人的数据集论文。使用 IS-EKF 时请同时引用 Fang 等人的论文。

仓库未收录 UTIAS 原始数据、第三方源码包或论文副本。目前尚未为本仓库授予开源许可证。引用作品和外部依赖各自适用其原有的使用条款。

## 参考文献

- K. Y. K. Leung, Y. Halpern, T. D. Barfoot and H. H. T. Liu. [The UTIAS Multi-Robot Cooperative Localization and Mapping Dataset](https://doi.org/10.1177/0278364911398404). *International Journal of Robotics Research*, 30(8), 969–974, 2011.
- H. Fang, M. A. Haile and Y. Wang. [Robust Extended Kalman Filtering for Systems with Measurement Outliers](https://doi.org/10.1109/TCST.2021.3077535). *IEEE Transactions on Control Systems Technology*, 30(2), 795–802. [MERL report](https://www.merl.com/publications/TR2021-078).
- E. A. Wan and R. van der Merwe. [The Unscented Kalman Filter for Nonlinear Estimation](https://doi.org/10.1109/ASSPCC.2000.882463), 2000.
- S. J. Julier and J. K. Uhlmann. [Unscented Filtering and Nonlinear Estimation](https://doi.org/10.1109/JPROC.2003.823141). *Proceedings of the IEEE*, 92(3), 401–422, 2004.
- N. J. Gordon, D. J. Salmond and A. F. M. Smith. [Novel approach to nonlinear/non-Gaussian Bayesian state estimation](https://doi.org/10.1049/ip-f-2.1993.0015), 1993.
- M. S. Arulampalam, S. Maskell, N. Gordon and T. Clapp. [A tutorial on particle filters for online nonlinear/non-Gaussian Bayesian tracking](https://doi.org/10.1109/78.978374), 2002.
