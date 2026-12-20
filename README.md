# Robot localization on UTIAS MR.CLAM

[简体中文](README_CN.md) · [Model and parameters](docs/methods.md) · [Reference results](results/metrics.csv)

**[Nine-dataset benchmark](docs/benchmark.md)** · 45 robot trajectories, six estimators, three passes. Compare position accuracy, elapsed time, CPU time and resident memory. The examples below focus on Dataset 1.

Compare six estimators on recorded robot motion. Each robot starts at a known pose and localizes against a fixed landmark map. Run odometry, a standard extended Kalman filter (EKF), a 99% gated EKF, an innovation-saturated EKF (IS-EKF), an unscented Kalman filter (UKF) and a bootstrap particle filter (PF) with one command.

This project implements the discrete IS-EKF of [Fang et al.](https://www.merl.com/publications/TR2021-078) for real range and bearing measurements. The sensor model, tuning and evaluation use MR.CLAM. The reference numbers below come from this implementation and experiment.

![Robot 1 on Dataset 1. Reference path and six position estimates over the first 90 seconds.](results/trajectories.png)

All panels use the same scale. Dashed paths show ground truth, circles mark starts and squares mark endpoints. The map shows the first 90 seconds. The scores and error curves cover the full recording.

## Reproduce the Dataset 1 comparison

Use Python 3.10 or newer from the repository root. The example was generated with Python 3.14.7, NumPy 2.5.4 and Matplotlib 3.11.2.

```sh
python -m venv .venv
```

Activate with `.\.venv\Scripts\Activate.ps1` in PowerShell or `source .venv/bin/activate` in Bash. The tests use synthetic measurements and run without a dataset download.

```sh
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
```

Download Dataset 1 from [UTIAS](https://asrl.utias.utoronto.ca/datasets/mrclam/#Download). Save it as `data/MRCLAM_Dataset1.zip` or substitute your own path below. The CLI also accepts an extracted recording directory. Data stay local. The official site provides FTP links that may require an FTP client.

```sh
python -m mrclam data/MRCLAM_Dataset1.zip --robots 1 2 3 4 5 --particles 512 --seeds 42 43 44 45 46 --output runs/dataset1
python tests/compare_metrics.py runs/dataset1/metrics.csv --pf-runs runs/dataset1/pf_runs.csv
```

The second command checks 30 comparison rows and 25 PF runs against the reference tables. To try one robot on an extracted recording, run `python -m mrclam data/MRCLAM_Dataset1 --robots 3`. The default output directory is `runs/latest`. Each run replaces the five output files there or in the directory you specify.

- `metrics.csv` reports sample and observation counts, updates, clipping events, position RMSE and the 95th percentile of position error.
- `errors.png` shows one-second error summaries for the first requested robot. The labels give full-recording RMSE.
- `trajectories.png` compares XY paths for the first requested robot. Add `--trajectory-seconds 30` to show the first 30 seconds, or `--trajectory-seconds 0` to show the full recording. This option changes only the map.

- `pf_runs.csv` records each robot and seed, errors, resampling count and mean effective sample size (ESS) before resampling.
- `particles.png` illustrates a landmark update and the first 100 ESS values for the first robot.

The defaults are 512 particles and seed 42. The full command above runs PF with five seeds. Only PF repeats. The first seed supplies the comparison table and plots. Each robot restarts the random generator, so robot order has no effect. Small numerical differences across NumPy versions or hardware can change resampling decisions.

## Dataset 1 results

![Robot 1 on Dataset 1. One-second position RMSE in metres over time.](results/errors.png)

Position RMSE in metres, lower is better. Each row uses the same scoring timestamps for all estimators.

| Robot | Odometry | EKF | 99% gated EKF | IS-EKF | UKF | PF (42) |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 5.145 | 1.812 | **0.218** | 1.291 | 1.808 | 1.481 |
| 2 | 4.495 | 1.793 | **0.201** | 0.671 | 1.784 | 1.109 |
| 3 | 6.181 | 1.347 | **0.272** | 1.379 | 1.347 | 0.707 |
| 4 | 1.661 | 2.720 | **0.299** | 3.023 | 2.694 | 2.114 |
| 5 | 6.261 | 1.807 | **0.262** | 1.151 | 1.804 | 1.163 |

UKF slightly lowers position RMSE relative to EKF on all five runs. The gap ranges from 0.00031 m for robot 3 (both round to 1.347 m) to 0.027 m for robot 4.

With these settings, the 99% gate gives the lowest RMSE for all five robots on Dataset 1. IS-EKF reduces RMSE relative to EKF on robots 1, 2 and 5. The ranking can change with the recording and filter parameters. The evaluation assumes a known map and initial pose and excludes observations of other robots.

## How much does the seed matter?

[All PF runs](results/pf_runs.csv) cover seeds 42 through 46. Each entry below summarizes five full-recording position RMSE values in metres. SD is the sample standard deviation.

| Robot | Mean | SD | Min | Max |
|---:|---:|---:|---:|---:|
| 1 | 1.449 | 0.040 | 1.381 | 1.481 |
| 2 | 1.126 | 0.011 | 1.109 | 1.139 |
| 3 | 0.723 | 0.012 | 0.707 | 0.739 |
| 4 | 2.182 | 0.162 | 2.026 | 2.394 |
| 5 | 1.153 | 0.014 | 1.133 | 1.169 |

Across these five seeds on Dataset 1, PF beats EKF and UKF on every robot, while the 99% gated EKF has lower error throughout. Robot 4 shows the most variation. On robot 5, PF scores fall on both sides of the IS-EKF score, so a single seed can change their ranking.

![Robot 1 particle weights, parent copy counts and effective sample size](results/particles.png)

For robot 1 with seed 42, the first resampling event occurs at 4.932 s. ESS drops from about 261 after the first update to 138 after the second, below the threshold of 256. Coloured marker areas show prior weight, posterior weight and parent copy count, scaled separately per panel. Red dots below mark resampling events.

## Code guide

[Data loading](mrclam/data.py) aligns timestamps and resolves barcodes. [EKF](mrclam/filters.py), [UKF](mrclam/ukf.py) and [PF](mrclam/pf.py) implement prediction and measurement updates. [Replay](mrclam/replay.py) processes events in timestamp order and computes metrics. The [method notes](docs/methods.md) document the equations, settings and scoring policy.

## Attribution and reuse

This is an independent implementation. The project generated the [metrics](results/metrics.csv), [particle plot](results/particles.png), [trajectory plot](results/trajectories.png) and [error plot](results/errors.png) by running the estimators on UTIAS MR.CLAM Dataset 1. Obtain the recordings directly from [UTIAS](https://asrl.utias.utoronto.ca/datasets/mrclam/) and cite Leung et al. when using them. Please also cite Fang et al. when using IS-EKF.

The repository contains no UTIAS recordings, third-party source distributions or copies of the papers. No open-source license has been granted for this repository. The cited works and external dependencies remain subject to their respective terms.

## References

- K. Y. K. Leung, Y. Halpern, T. D. Barfoot and H. H. T. Liu. [The UTIAS Multi-Robot Cooperative Localization and Mapping Dataset](https://doi.org/10.1177/0278364911398404). *International Journal of Robotics Research*, 30(8), 969–974, 2011.
- H. Fang, M. A. Haile and Y. Wang. [Robust Extended Kalman Filtering for Systems with Measurement Outliers](https://doi.org/10.1109/TCST.2021.3077535). *IEEE Transactions on Control Systems Technology*, 30(2), 795–802. [MERL report](https://www.merl.com/publications/TR2021-078).
- E. A. Wan and R. van der Merwe. [The Unscented Kalman Filter for Nonlinear Estimation](https://doi.org/10.1109/ASSPCC.2000.882463), 2000.
- S. J. Julier and J. K. Uhlmann. [Unscented Filtering and Nonlinear Estimation](https://doi.org/10.1109/JPROC.2003.823141). *Proceedings of the IEEE*, 92(3), 401–422, 2004.
- N. J. Gordon, D. J. Salmond and A. F. M. Smith. [Novel approach to nonlinear/non-Gaussian Bayesian state estimation](https://doi.org/10.1049/ip-f-2.1993.0015), 1993.
- M. S. Arulampalam, S. Maskell, N. Gordon and T. Clapp. [A tutorial on particle filters for online nonlinear/non-Gaussian Bayesian tracking](https://doi.org/10.1109/78.978374), 2002.
