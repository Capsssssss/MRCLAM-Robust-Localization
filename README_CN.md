# 基于 UTIAS MR.CLAM 的机器人定位复现

[English](README.md) · [模型与参数](docs/methods.md) · [完整结果](results/metrics.csv)

在已知地标地图和初始位姿的条件下，分别估计每台机器人的运动轨迹。一次运行可比较四种方法，包括纯里程计、标准扩展卡尔曼滤波（EKF）、99% 卡方门控 EKF 和新息饱和 EKF（IS-EKF）。

项目复现了 [Fang 等人](https://www.merl.com/publications/TR2021-078) 的离散时间 IS-EKF 算法。这里将它应用于 MR.CLAM 的真实距离和方位观测，使用本项目的传感器模型和参数。下表是本项目实测结果，原文的仿真实验不在复现范围内。

![Dataset 1 中机器人 1 的四种定位方法随时间变化的位置误差，单位为米](results/errors.png)

## 运行复现实验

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
python -m mrclam data/MRCLAM_Dataset1.zip --robots 1 2 3 4 5 --output runs/dataset1
python tests/compare_metrics.py runs/dataset1/metrics.csv
```

第二条命令会核对全部 20 行指标。只看单台机器人时，可用解压目录运行 `python -m mrclam data/MRCLAM_Dataset1 --robots 3`。默认输出到 `runs/latest`，再次使用同一输出目录会覆盖其中的两个同名文件。

- `metrics.csv` 包含评分样本数、地标观测数、更新次数、限幅次数、位置均方根误差和位置误差的第 95 百分位数。
- `errors.png` 展示命令中第一台机器人的每秒位置均方根误差。左侧标注为全程均方根误差。

## Dataset 1 实测结果

表中位置均方根误差（RMSE）的单位为米，数值越小越好。四种方法对每台机器人使用相同的评分时刻。

| 机器人 | 纯里程计 | EKF | 99% 门控 EKF | IS-EKF |
|---:|---:|---:|---:|---:|
| 1 | 5.145 | 1.812 | **0.218** | 1.291 |
| 2 | 4.495 | 1.793 | **0.201** | 0.671 |
| 3 | 6.181 | 1.347 | **0.272** | 1.379 |
| 4 | 1.661 | 2.720 | **0.299** | 3.023 |
| 5 | 6.261 | 1.807 | **0.262** | 1.151 |

在这组数据和当前参数下，99% 门控 EKF 在五台机器人上的误差均为最低。IS-EKF 相比标准 EKF 在机器人 1、2、5 上降低了误差，在机器人 3、4 上误差更高。方法排名会随数据和参数变化。本实验只使用静态地标观测，各台机器人独立定位。

## 代码导读

[数据读取](mrclam/data.py) 负责时间对齐和条码映射，[滤波器](mrclam/filters.py) 实现预测与观测更新，[回放程序](mrclam/replay.py) 按时间处理事件并评分。[方法说明](docs/methods.md) 列出了公式、参数和评分规则。

## 来源与使用说明

本仓库独立实现了相关算法。[指标表](results/metrics.csv)和[误差图](results/errors.png)由本项目在 UTIAS MR.CLAM Dataset 1 上运行生成。请从 [UTIAS 官网](https://asrl.utias.utoronto.ca/datasets/mrclam/)获取数据，并按官网要求引用 Leung 等人的数据集论文。使用 IS-EKF 时请同时引用 Fang 等人的论文。

仓库未收录 UTIAS 原始数据、第三方源码包或论文副本。目前尚未为本仓库授予开源许可证。引用作品和外部依赖各自适用其原有的使用条款。

## 参考文献

- K. Y. K. Leung, Y. Halpern, T. D. Barfoot and H. H. T. Liu. [The UTIAS Multi-Robot Cooperative Localization and Mapping Dataset](https://doi.org/10.1177/0278364911398404). *International Journal of Robotics Research*, 30(8), 969–974, 2011.
- H. Fang, M. A. Haile and Y. Wang. [Robust Extended Kalman Filtering for Systems with Measurement Outliers](https://doi.org/10.1109/TCST.2021.3077535). *IEEE Transactions on Control Systems Technology*, 30(2), 795–802. [MERL report](https://www.merl.com/publications/TR2021-078).
