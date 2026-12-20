"""Run with python -m mrclam SOURCE --robots 1 2 3 4 5."""

import argparse
import csv
import math
from pathlib import Path
from zipfile import BadZipFile

from .data import load
from .pf import DEFAULT_COUNT, DEFAULT_SEED
from .replay import METHODS, replay_path


def write_table(path, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def run(source, robots, output, trajectory_seconds=90, particles=DEFAULT_COUNT, seeds=(DEFAULT_SEED,)):
    if particles < 2 or not seeds or min(seeds) < 0 or len(set(seeds)) != len(seeds):
        raise ValueError("Use at least 2 particles and distinct, nonnegative seeds")
    rows, runs = [], []
    preview = None
    for robot in robots:
        recording = load(source, robot)
        errors, paths, first_pf = {}, {}, None
        for method in METHODS:
            for seed in (seeds if method == "pf" else seeds[:1]):
                diag = {}
                xy, error, metrics = replay_path(recording, method, particles=particles,
                                                 seed=seed, diagnostics=diag)
                if method == "pf":
                    mean = float(diag["ess"].mean()) if diag["ess"].size else None
                    runs.append(dict(robot=robot, particles=particles, seed=seed, **metrics,
                                     resamples=diag["resamples"], mean_ess=mean))
                    if seed == seeds[0]:
                        first_pf = diag
                if seed == seeds[0]:
                    paths[method], errors[method] = xy, error
                    rows.append(dict(robot=robot, **metrics))
                label = f"pf ({seed})" if method == "pf" else method
                print(f"Robot {robot}  {label:10s}  RMSE {metrics['rmse_m']:.4f} m", flush=True)
        if preview is None:
            preview = (robot, recording.controls[:, 0], recording.truth_xy, paths,
                       errors, rows.copy(), first_pf)

    from .plot import plot_errors, plot_particles, plot_trajectories

    output.mkdir(exist_ok=True, parents=True)
    robot, times, truth, paths, errors, first_rows, first_pf = preview
    plot_errors(robot, times, errors, first_rows, output / "errors.png")
    plot_trajectories(robot, times, truth, paths, trajectory_seconds, output / "trajectories.png")
    plot_particles(robot, first_pf, output / "particles.png")
    write_table(output / "metrics.csv", rows)
    write_table(output / "pf_runs.csv", runs)
    print(f"Wrote two result tables and three plots in {output}")


def main():
    parser = argparse.ArgumentParser(description="Replay one UTIAS MR.CLAM recording.")
    parser.add_argument("source", type=Path, help="Dataset ZIP or extracted directory")
    parser.add_argument("--robots", type=int, nargs="+", choices=range(1, 6), default=[1],
                        help="Robot IDs, with the first used for the error plot (default 1)")
    parser.add_argument("--trajectory-seconds", type=float, default=90,
                        help="First seconds to plot in XY, 0 for full recording (default 90)")
    parser.add_argument("--particles", type=int, default=DEFAULT_COUNT,
                        help="Number of PF particles (default 512)")
    parser.add_argument("--seeds", type=int, nargs="+", default=[DEFAULT_SEED],
                        help="PF seeds (default 42). First seed supplies the main scores and plots")
    parser.add_argument("--output", type=Path, default=Path("runs/latest"),
                        help="Destination for the metrics and plots (files replaced)")
    args = parser.parse_args()
    if not math.isfinite(args.trajectory_seconds) or args.trajectory_seconds < 0:
        parser.error("Trajectory duration must be finite and nonnegative")
    if len(set(args.robots)) != len(args.robots):
        parser.error("Specify each robot only once")
    try:
        run(args.source, args.robots, args.output, args.trajectory_seconds, args.particles, args.seeds)
    except (OSError, BadZipFile, KeyError, ValueError, ArithmeticError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
