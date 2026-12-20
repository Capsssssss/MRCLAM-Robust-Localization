"""Run with python -m mrclam SOURCE --robots 1 2 3 4 5."""

import argparse
import csv
from pathlib import Path
from zipfile import BadZipFile

from .data import load
from .replay import METHODS, replay


def run(source, robots, output):
    rows = []
    preview = None
    for robot in robots:
        recording = load(source, robot)
        errors = {}
        for method in METHODS:
            errors[method], metrics = replay(recording, method)
            rows.append(dict(robot=robot, **metrics))
            print(f"Robot {robot}  {method:10s}  RMSE {metrics['rmse_m']:.4f} m", flush=True)
        if preview is None:
            preview = (robot, recording.controls[:, 0], errors, rows.copy())

    from .plot import plot_errors

    output.mkdir(exist_ok=True, parents=True)
    plot_errors(*preview, output / "errors.png")
    with (output / "metrics.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    print(f"Wrote {output / 'metrics.csv'} and {output / 'errors.png'}")


def main():
    parser = argparse.ArgumentParser(description="Replay one UTIAS MR.CLAM recording.")
    parser.add_argument("source", type=Path, help="Dataset ZIP or extracted directory")
    parser.add_argument("--robots", type=int, nargs="+", choices=range(1, 6), default=[1],
                        help="Robot IDs, with the first used for the error plot (default 1)")
    parser.add_argument("--output", type=Path, default=Path("runs/latest"),
                        help="Destination for metrics.csv and errors.png (files replaced)")
    args = parser.parse_args()
    if len(set(args.robots)) != len(args.robots):
        parser.error("Specify each robot only once")
    try:
        run(args.source, args.robots, args.output)
    except (OSError, BadZipFile, KeyError, ValueError, ArithmeticError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
