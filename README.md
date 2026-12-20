# Robot localization on UTIAS MR.CLAM

[简体中文](README_CN.md) · [Model and parameters](docs/methods.md) · [Reference results](results/metrics.csv)

Compare five estimators on recorded robot motion. Each robot starts at a known pose and localizes against a fixed landmark map. Run odometry, a standard extended Kalman filter (EKF), a 99% gated EKF, an innovation-saturated EKF (IS-EKF) and an unscented Kalman filter (UKF) with one command.

This project implements the discrete IS-EKF of [Fang et al.](https://www.merl.com/publications/TR2021-078) for real range and bearing measurements. The sensor model, tuning and evaluation use MR.CLAM. The reference numbers below come from this implementation and experiment.

![Robot 1 on Dataset 1. Reference path and five position estimates over the first 90 seconds.](results/trajectories.png)

All panels use the same scale. Dashed paths show ground truth, circles mark starts and squares mark endpoints. The map shows the first 90 seconds. The scores and error curves cover the full recording.

## Reproduce the comparison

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
python -m mrclam data/MRCLAM_Dataset1.zip --robots 1 2 3 4 5 --output runs/dataset1
python tests/compare_metrics.py runs/dataset1/metrics.csv
```

The second command checks all 25 rows against the included CSV. To try one robot on an extracted recording, run `python -m mrclam data/MRCLAM_Dataset1 --robots 3`. The default output directory is `runs/latest`. Each run replaces the three output files there or in the directory you specify.

- `metrics.csv` reports sample and observation counts, updates, clipping events, position RMSE and the 95th percentile of position error.
- `errors.png` shows one-second error summaries for the first requested robot. The labels give full-recording RMSE.
- `trajectories.png` compares XY paths for the first requested robot. Add `--trajectory-seconds 30` to show the first 30 seconds, or `--trajectory-seconds 0` to show the full recording. This option changes only the map.

## Dataset 1 results

![Robot 1 on Dataset 1. One-second position RMSE in metres over time.](results/errors.png)

Position RMSE in metres, lower is better. Each row uses the same scoring timestamps for all estimators.

| Robot | Odometry | EKF | 99% gated EKF | IS-EKF | UKF |
|---:|---:|---:|---:|---:|---:|
| 1 | 5.145 | 1.812 | **0.218** | 1.291 | 1.808 |
| 2 | 4.495 | 1.793 | **0.201** | 0.671 | 1.784 |
| 3 | 6.181 | 1.347 | **0.272** | 1.379 | 1.347 |
| 4 | 1.661 | 2.720 | **0.299** | 3.023 | 2.694 |
| 5 | 6.261 | 1.807 | **0.262** | 1.151 | 1.804 |

UKF slightly lowers position RMSE relative to EKF on all five runs. The gap ranges from 0.00031 m for robot 3 (both round to 1.347 m) to 0.027 m for robot 4.

With these settings, the 99% gate gives the lowest RMSE for all five robots on Dataset 1. IS-EKF reduces RMSE relative to EKF on robots 1, 2 and 5. The ranking can change with the recording and filter parameters. The evaluation assumes a known map and initial pose and excludes observations of other robots.

## Code guide

[Data loading](mrclam/data.py) aligns timestamps and resolves barcodes. [EKF](mrclam/filters.py) and [UKF](mrclam/ukf.py) implement prediction and measurement updates. [Replay](mrclam/replay.py) processes events in timestamp order and computes metrics. The [method notes](docs/methods.md) document the equations, settings and scoring policy.

## Attribution and reuse

This is an independent implementation. The project generated the [metrics](results/metrics.csv), [trajectory plot](results/trajectories.png) and [error plot](results/errors.png) by running the estimators on UTIAS MR.CLAM Dataset 1. Obtain the recordings directly from [UTIAS](https://asrl.utias.utoronto.ca/datasets/mrclam/) and cite Leung et al. when using them. Please also cite Fang et al. when using IS-EKF.

The repository contains no UTIAS recordings, third-party source distributions or copies of the papers. No open-source license has been granted for this repository. The cited works and external dependencies remain subject to their respective terms.

## References

- K. Y. K. Leung, Y. Halpern, T. D. Barfoot and H. H. T. Liu. [The UTIAS Multi-Robot Cooperative Localization and Mapping Dataset](https://doi.org/10.1177/0278364911398404). *International Journal of Robotics Research*, 30(8), 969–974, 2011.
- H. Fang, M. A. Haile and Y. Wang. [Robust Extended Kalman Filtering for Systems with Measurement Outliers](https://doi.org/10.1109/TCST.2021.3077535). *IEEE Transactions on Control Systems Technology*, 30(2), 795–802. [MERL report](https://www.merl.com/publications/TR2021-078).
- E. A. Wan and R. van der Merwe. [The Unscented Kalman Filter for Nonlinear Estimation](https://doi.org/10.1109/ASSPCC.2000.882463), 2000.
- S. J. Julier and J. K. Uhlmann. [Unscented Filtering and Nonlinear Estimation](https://doi.org/10.1109/JPROC.2003.823141). *Proceedings of the IEEE*, 92(3), 401–422, 2004.
