"""Validate one or more benchmark passes and export paired comparisons."""

import argparse
import csv
from itertools import product
import json
import math
from pathlib import Path
from statistics import mean, median

import numpy as np

from .replay import METHODS

COUNTS = ("dataset", "robot", "samples", "observations", "updates", "clipped", "steps", "rss_reads")
VALUES = ("rmse_m", "p95_m", "duration_s", "wall_s", "cpu_s", "ms_per_1k",
          "baseline_mib", "peak_mib", "extra_mib")
COSTS = ("wall_s", "cpu_s", "ms_per_1k", "cpu_ms_per_1k", "peak_mib", "extra_mib")


def read_rows(path):
    with path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        for key in COUNTS:
            row[key] = int(row[key])
        for key in VALUES:
            row[key] = float(row[key])
        for key in ("particles", "seed"):
            if row[key] != "":
                row[key] = int(row[key])
    return rows


def read_pass(folder):
    config = json.loads((folder / "config.json").read_text(encoding="utf-8"))
    return config, read_rows(folder / "runs.csv")


def from_archive(folder):
    """Rebuild summaries from published measurements alone."""
    common = json.loads((folder / "settings.json").read_text(encoding="utf-8"))
    seeds = common.pop("seeds")
    by_trial = [[] for _ in seeds]
    for row in read_rows(folder / "measurements.csv"):
        trial = int(row.pop("trial"))
        if not 1 <= trial <= len(seeds):
            raise ValueError("Invalid trial number")
        by_trial[trial - 1].append(row)
    return combine([(dict(common, seed=seed), rows) for seed, rows in zip(seeds, by_trial)])


def validate(config, rows):
    """Require all methods to see the same number of steps, observations and scores."""
    expected = set(product(config["datasets"], config["robots"], METHODS))
    actual = {(r["dataset"], r["robot"], r["method"]) for r in rows}
    if not expected or expected != actual or len(rows) != len(expected):
        raise ValueError("Missing, duplicate or unexpected benchmark cases")
    coverage = {}
    for r in rows:
        pair = r["dataset"], r["robot"]
        signature = tuple(r[k] for k in ("steps", "samples", "observations", "duration_s"))
        if coverage.setdefault(pair, signature) != signature:
            raise ValueError(f"Inconsistent coverage for {pair}")
        if not (0 < r["samples"] <= r["steps"] and 0 <= r["clipped"] <= r["updates"]
                <= r["observations"] and r["rss_reads"] >= 2):
            raise ValueError(f"Invalid counts for {pair}")
        if not all(math.isfinite(r[k]) and r[k] >= 0 for k in VALUES):
            raise ValueError(f"Invalid measurement for {pair}")
        if (r["wall_s"] <= 0 or r["baseline_mib"] <= 0 or
                not math.isclose(r["ms_per_1k"], r["wall_s"] * 1e6 / r["steps"]) or
                not math.isclose(r["extra_mib"], r["peak_mib"] - r["baseline_mib"])):
            raise ValueError(f"Inconsistent cost for {pair}")
        if r["method"] == "pf" and (r["seed"], r["particles"]) != (config["seed"], config["particles"]):
            raise ValueError(f"Inconsistent particle settings for {pair}")


def combine(passes):
    config = passes[0][0].copy()
    config.pop("seed")
    trials, raw, groups = [], [], {}
    for settings, rows in passes:
        if {k: v for k, v in settings.items() if k != "seed"} != config:
            raise ValueError("Pass metadata differs beyond the PF seed")
        validate(settings, rows)
        trials.append(settings["seed"])
        for r in rows:
            raw.append(dict(trial=len(trials), **r))
            key = r["dataset"], r["robot"], r["method"]
            group = groups.setdefault(key, [])
            if group:
                fixed = ["steps", "samples", "observations", "duration_s"]
                if key[2] != "pf":
                    fixed.extend(["updates", "clipped", "rmse_m", "p95_m"])
                if any(group[0][k] != r[k] for k in fixed):
                    raise ValueError(f"Passes disagree for {key}")
            group.append(dict(r, cpu_ms_per_1k=r["cpu_s"] * 1e6 / r["steps"]))
    paired = []
    for (dataset, robot, method), group in groups.items():
        accuracy = [r["rmse_m"] for r in group]
        paired.append(dict(dataset=dataset, robot=robot, method=method, trials=len(group),
                           steps=group[0]["steps"], samples=group[0]["samples"],
                           rmse_m=mean(accuracy), min_rmse_m=min(accuracy), max_rmse_m=max(accuracy),
                           p95_m=mean(r["p95_m"] for r in group),
                           **{k: median(r[k] for r in group) for k in COSTS}))
    return dict(config, seeds=trials), raw, paired


def summarize(paired):
    """Equal weight per trajectory. Repeats are already reduced within trajectory."""
    datasets = sorted({r["dataset"] for r in paired})
    summary = []
    for dataset in ["all", *datasets]:
        for method in METHODS:
            group = [r for r in paired if r["method"] == method and
                     (dataset == "all" or r["dataset"] == dataset)]
            rmse = [r["rmse_m"] for r in group]
            row = dict(dataset=dataset, method=method, tracks=len(group),
                       mean_rmse_m=mean(rmse), median_rmse_m=median(rmse),
                       worst_rmse_m=max(rmse), mean_p95_m=mean(r["p95_m"] for r in group))
            for metric in COSTS:
                values = [r[metric] for r in group]
                for prefix, value in zip(("q25", "median", "q75"), np.percentile(values, [25, 50, 75])):
                    row[f"{prefix}_{metric}"] = float(value)
            summary.append(row)
    return summary


def write_csv(path, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def render(output, config, raw, paired):
    from .benchmark_plots import plot_accuracy, plot_costs

    summary = summarize(paired)
    output.mkdir(parents=True, exist_ok=True)
    write_csv(output / "measurements.csv", raw)
    write_csv(output / "trajectories.csv", paired)
    write_csv(output / "summary.csv", summary)
    (output / "settings.json").write_text(json.dumps(config, indent=2) + "\n",
                                          encoding="utf-8", newline="\n")
    plot_accuracy(output / "accuracy.png", summary)
    plot_costs(output / "resources.png", paired)
    print(f"Verified {len(raw)} runs, {len(paired)} trajectory/method pairs. Results in {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("passes", nargs="*", type=Path, help="Benchmark output directories")
    parser.add_argument("--archive", type=Path, help="Rebuild from settings.json and measurements.csv")
    parser.add_argument("--output", type=Path, default=Path("runs/report"))
    args = parser.parse_args()
    if bool(args.archive) == bool(args.passes):
        parser.error("Select pass directories or one --archive directory")
    if len({p.resolve() for p in args.passes}) != len(args.passes):
        parser.error("Specify each pass directory once")
    data = from_archive(args.archive) if args.archive else combine([read_pass(p) for p in args.passes])
    render(args.output, *data)


if __name__ == "__main__":
    main()
