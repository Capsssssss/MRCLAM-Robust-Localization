"""Run with python -m mrclam SOURCE --robots 1 2 3 4 5."""

import argparse
import csv
import math
from pathlib import Path
from zipfile import BadZipFile

from .data import load
from .replay import METHODS, replay_path


def run(source, robots, output, trajectory_seconds=90):
    rows = []
    preview = None
    for robot in robots:
        recording = load(source, robot)
        errors, paths = {}, {}
        for method in METHODS:
            paths[method], errors[method], metrics = replay_path(recording, method)
            rows.append(dict(robot=robot, **metrics))
            print(f"Robot {robot}  {method:10s}  RMSE {metrics['rmse_m']:.4f} m", flush=True)
        if preview is None:
            preview = (robot, recording.controls[:, 0], recording.truth_xy, paths, errors, rows.copy())

    from .plot import plot_errors, plot_trajectories

    output.mkdir(exist_ok=True, parents=True)
    robot, times, truth, paths, errors, first_rows = preview
    plot_errors(robot, times, errors, first_rows, output / "errors.png")
    plot_trajectories(robot, times, truth, paths, trajectory_seconds, output / "trajectories.png")
    with (output / "metrics.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    print(f"Wrote metrics.csv, errors.png and trajectories.png in {output}")


def main():
    parser = argparse.ArgumentParser(description="Replay one UTIAS MR.CLAM recording.")
    parser.add_argument("source", type=Path, help="Dataset ZIP or extracted directory")
    parser.add_argument("--robots", type=int, nargs="+", choices=range(1, 6), default=[1],
                        help="Robot IDs, with the first used for the error plot (default 1)")
    parser.add_argument("--trajectory-seconds", type=float, default=90,
                        help="First seconds to plot in XY, 0 for full recording (default 90)")
    parser.add_argument("--output", type=Path, default=Path("runs/latest"),
                        help="Destination for the metrics and plots (files replaced)")
    args = parser.parse_args()
    if not math.isfinite(args.trajectory_seconds) or args.trajectory_seconds < 0:
        parser.error("Trajectory duration must be finite and nonnegative")
    if len(set(args.robots)) != len(args.robots):
        parser.error("Specify each robot only once")
    try:
        run(args.source, args.robots, args.output, args.trajectory_seconds)
    except (OSError, BadZipFile, KeyError, ValueError, ArithmeticError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
