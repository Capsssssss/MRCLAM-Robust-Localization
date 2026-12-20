# Accuracy and computing cost across nine MR.CLAM datasets

[Home](../README.md) · [简体中文](benchmark_CN.md) · [Measurements](../results/benchmark/measurements.csv) · [Trajectories](../results/benchmark/trajectories.csv) · [Summary](../results/benchmark/summary.csv)

**PF had the lowest mean position RMSE. Standard EKF came close on a typical trajectory at a lower cost.** PF improved on EKF on 37 of 45 trajectories. Its mean RMSE was 0.403 m against 0.505 m for EKF, a 20.2% reduction. The median of the per-trajectory PF to EKF elapsed-time ratios was 4.99.

We replayed the nine [UTIAS MR.CLAM recordings](https://asrl.utias.utoronto.ca/datasets/mrclam/) for five robots each, six estimators and three passes, giving 810 independent process runs. Each robot localized independently with the same map, initial pose information, odometry and landmark stream across methods. See the [models and settings](methods.md).

## 1. Position accuracy

Errors are in metres. For each trajectory we averaged the three RMSE values, then weighted all 45 trajectories equally. Mean P95 averages the within-run 95th percentiles of position error the same way. Wins use unrounded trajectory scores.

| Method | Mean RMSE | Median RMSE | Worst RMSE | Mean P95 | Track wins |
|---|---:|---:|---:|---:|---:|
| Odometry | 4.7000 | 4.0902 | 16.4378 | 8.0914 | 0 |
| EKF | 0.5053 | 0.3228 | 2.7203 | 1.0655 | 1 |
| 99% gate | 0.9721 | 0.3330 | 7.4300 | 1.9279 | 10 |
| IS-EKF | 0.7765 | 0.3565 | 7.3560 | 1.7142 | 9 |
| UKF | 0.5056 | 0.3330 | 2.6935 | 1.0676 | 4 |
| PF | 0.4032 | 0.3125 | 2.1634 | 0.8528 | 21 |

![Mean position RMSE for six methods across nine datasets](../results/benchmark/accuracy.png)

- **Typical and large errors.** The median RMSE gap between PF and EKF was about 1 cm. The gap in means was about 10 cm. Larger errors on a few tracks affect the mean more strongly.
- **Rankings change.** The 99% gate had the lowest dataset mean on recordings 1, 3, 4 and 5, yet reached 7.43 m on its worst trajectory. PF led on 2, 6, 7 and 8. UKF led on 9. Outlines use unrounded values. Submillimetre margins provide weak evidence of a reliable advantage.
- **PF variability.** With 512 particles, seeds 42, 43 and 44 gave mean RMSEs of 0.4028, 0.4058 and 0.4012 m. The median within-track range was 0.0126 m and the largest was 0.2484 m. Three seeds give a descriptive check on variability.

## 2. Time and memory

Take the median across passes for each trajectory, then the median across trajectories. Elapsed time covers one full replay. Normalizing by odometry steps reduces sensitivity to recording length. Each column is summarized separately.

| Method | Elapsed (s) | CPU (s) | ms / 1k steps | Peak RSS (MiB) | Extra RSS (MiB) |
|---|---:|---:|---:|---:|---:|
| Odometry | 1.29 | 1.25 | 13.20 | 40.69 | 4.81 |
| EKF | 1.62 | 1.56 | 15.99 | 40.90 | 4.10 |
| 99% gate | 1.69 | 1.62 | 16.26 | 40.87 | 4.86 |
| IS-EKF | 1.76 | 1.69 | 17.31 | 40.46 | 4.79 |
| UKF | 6.91 | 6.58 | 69.45 | 40.84 | 4.61 |
| PF | 7.88 | 7.58 | 79.41 | 44.58 | 8.54 |

![Time and working set distributions by method](../results/benchmark/resources.png)

- **When compute is tight**, start with EKF. UKF took 69.45 ms per 1,000 steps versus 15.99 ms for EKF. Their mean RMSEs differed by only about 0.0003 m. Odometry was fastest and had the largest mean error.
- **When larger errors matter**, PF is worth testing. Its mean P95 was lowest. The median paired increase in sampled peak RSS over EKF was 4.42 MiB. The other methods had median process peaks between 40 and 41 MiB. Allocation patterns and sampling timing can account for small differences.

<details>
<summary>Median elapsed milliseconds per 1,000 steps by dataset</summary>

| Dataset | Odometry | EKF | 99% gate | IS-EKF | UKF | PF |
|---|---:|---:|---:|---:|---:|---:|
| 1 | 12.94 | 16.06 | 15.93 | 17.41 | 70.68 | 80.38 |
| 2 | 13.10 | 16.04 | 16.26 | 17.21 | 68.85 | 81.96 |
| 3 | 13.20 | 15.99 | 16.48 | 17.42 | 70.61 | 80.96 |
| 4 | 13.22 | 16.36 | 16.19 | 17.50 | 70.67 | 80.98 |
| 5 | 13.00 | 14.98 | 15.49 | 16.00 | 66.45 | 77.13 |
| 6 | 13.22 | 15.24 | 16.47 | 16.73 | 67.81 | 78.14 |
| 7 | 13.28 | 15.55 | 16.19 | 17.31 | 69.40 | 77.78 |
| 8 | 12.99 | 15.66 | 15.95 | 16.50 | 68.43 | 79.41 |
| 9 | 18.01 | 38.07 | 32.12 | 47.85 | 132.22 | 149.62 |

</details>

<details>
<summary>Median sampled peak RSS in MiB by dataset</summary>

| Dataset | Odometry | EKF | 99% gate | IS-EKF | UKF | PF |
|---|---:|---:|---:|---:|---:|---:|
| 1 | 40.40 | 39.82 | 39.49 | 40.46 | 40.84 | 44.58 |
| 2 | 42.22 | 42.38 | 43.47 | 41.60 | 41.12 | 47.36 |
| 3 | 42.83 | 42.15 | 42.85 | 42.98 | 42.73 | 46.44 |
| 4 | 39.66 | 39.92 | 40.37 | 40.24 | 40.14 | 43.65 |
| 5 | 45.83 | 45.83 | 45.88 | 45.36 | 46.47 | 48.66 |
| 6 | 36.45 | 37.32 | 36.62 | 36.79 | 36.50 | 40.99 |
| 7 | 36.11 | 36.34 | 36.48 | 36.84 | 36.47 | 40.78 |
| 8 | 56.13 | 56.62 | 56.84 | 57.07 | 57.57 | 61.16 |
| 9 | 35.31 | 35.29 | 35.43 | 35.39 | 35.48 | 39.84 |

</details>

## 3. Measurement scope

- **Coverage.** Each pass per method processed 5,105,496 odometry samples and encountered 306,801 landmark readings. Odometry splits steps at observation times but skips corrections. The 0.5 s reference-gap rule left 4,931,930 scored timestamps. Equal track weighting limits the influence of long recordings.
- **Timing.** A fresh Python process measured each call to `replay_path` using [Python clocks](https://docs.python.org/3/library/time.html). Elapsed and process CPU times include estimator initialization, prediction, correction, trajectory storage and scoring. Startup, imports, file loading, alignment, CSV export and plotting are excluded. CPU time includes monitoring. Odometry uses the common prediction path, including covariance propagation.
- **Memory.** We sampled the [Windows working set](https://learn.microsoft.com/en-us/windows/win32/api/psapi/ns-psapi-process_memory_counters) after loading, during replay and at return. Extra RSS is the highest reading minus the baseline. The sampler waits 10 ms between reads. Scheduling raised the median estimated interval to about 31 ms, using elapsed time divided by the number of intervals. Short peaks can be missed. RSS includes the interpreter, libraries, inputs, paths and scoring buffers, so it cannot isolate filter state size.
- **Environment.** Windows x64, AMD Ryzen 7 8745H, 16 logical CPUs, Python 3.14.7 and NumPy 2.5.4. Each pass used a fixed shuffle seed of 2026, up to six simultaneous processes and single-thread limits for common BLAS backends. Contention and hardware affect timings. These offline results do not establish real-time performance. [Settings](../results/benchmark/settings.json)

## 4. Reproduction

After [installing the dependencies](../README.md), run this from the repository root to regenerate the tables and figures using only the published measurements and settings.

```sh
python -m mrclam.report --archive results/benchmark --output runs/rebuilt
```

To remeasure, obtain the nine recordings from [UTIAS](https://asrl.utias.utoronto.ca/datasets/mrclam/) and save them as `data/MRCLAM_Dataset1.zip` through `data/MRCLAM_Dataset9.zip`. Extracted directories are supported, including the MRSLAM name for dataset 4. Use fresh output directories for each pass.

```sh
python -m mrclam.benchmark data --workers 6 --seed 42 --output runs/b42
python -m mrclam.benchmark data --workers 6 --seed 43 --output runs/b43
python -m mrclam.benchmark data --workers 6 --seed 44 --output runs/b44
python -m mrclam.report runs/b42 runs/b43 runs/b44 --output runs/report
```

Use `--datasets 1 2 --robots 1 3` for a subset or `--workers 1` for serial execution. Pass configurations must agree except for the PF seed. Windows and Linux use native memory counters. Other systems require `psutil`. CI uses synthetic inputs. No recordings are distributed.
