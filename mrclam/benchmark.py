"""Batch benchmark. Run python -m mrclam.benchmark --help for options."""

import argparse
import csv
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
import os
from pathlib import Path
import platform
import random
import subprocess
import sys
import time

import numpy as np

from .measure import INTERVAL
from .pf import DEFAULT_COUNT, DEFAULT_SEED
from .replay import METHODS


def locate(root, number):
    names = (f"MRCLAM_Dataset{number}", f"MRSLAM_Dataset{number}", f"MRCLAM{number}")
    for name in names:
        folder = root / name
        if folder.is_dir():
            if (folder / "Barcodes.dat").is_file() or any(folder.glob("*/Barcodes.dat")):
                return folder
            archives = list(folder.glob("*.zip"))
            if len(archives) == 1:
                return archives[0]
        archive = root / (name + ".zip")
        if archive.is_file():
            return archive
    raise FileNotFoundError(f"Cannot locate dataset {number} under {root}")


def isolated(job):
    source, dataset, robot, method, seed = job
    env = os.environ.copy()
    for name in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS",
                 "BLIS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
        env[name] = "1"
    cmd = [sys.executable, "-m", "mrclam.measure", str(source), str(dataset),
           str(robot), method, str(seed)]
    result = subprocess.run(cmd, env=env, capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(f"D{dataset} R{robot} {method}: {result.stderr.strip()}")
    return json.loads(result.stdout)


def run(root, output, datasets, robots, workers, seed):
    sources = {d: locate(root, d) for d in datasets}
    jobs = [(sources[d], d, robot, method, seed)
            for d in datasets for robot in robots for method in METHODS]
    random.Random(2026).shuffle(jobs)
    output.mkdir(parents=True, exist_ok=True)
    config = dict(datasets=list(datasets), robots=list(robots), methods=list(METHODS),
                  workers=workers, seed=seed, particles=DEFAULT_COUNT, shuffle_seed=2026,
                  python=platform.python_version(), numpy=np.__version__, os=platform.system(),
                  machine=platform.machine(), logical_cpus=os.cpu_count(),
                  rss_interval_ms=1000 * INTERVAL)
    # Publish metadata last. A partial pass must never look like a new complete run.
    if (output / "runs.csv").exists() or (output / "config.json").exists():
        raise FileExistsError(f"Pass already exists at {output}. Choose a new --output directory.")
    started = time.perf_counter()
    rows = []
    with (output / "progress.jsonl").open("w", encoding="utf-8") as log:
        with ThreadPoolExecutor(max_workers=workers) as pool:
            futures = [pool.submit(isolated, job) for job in jobs]
            for future in as_completed(futures):
                try:
                    row = future.result()
                except Exception:
                    for pending in futures:
                        pending.cancel()
                    raise
                rows.append(row)
                print(json.dumps(row), file=log, flush=True)
                print(f"{len(rows)}/{len(jobs)} D{row['dataset']} R{row['robot']} "
                      f"{row['method']} {row['rmse_m']:.3f} m "
                      f"{time.perf_counter()-started:.1f} s elapsed", flush=True)
    rows.sort(key=lambda row: (row["dataset"], row["robot"], METHODS.index(row["method"])))
    with (output / "runs.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    (output / "config.json").write_text(json.dumps(config, indent=2) + "\n",
                                        encoding="utf-8", newline="\n")
    return rows


def main():
    parser = argparse.ArgumentParser(description="Benchmark all six estimators on MR.CLAM.")
    parser.add_argument("root", type=Path, help="Parent of dataset directories or archives")
    parser.add_argument("--datasets", type=int, nargs="+", choices=range(1, 10),
                        default=list(range(1, 10)))
    parser.add_argument("--robots", type=int, nargs="+", choices=range(1, 6),
                        default=list(range(1, 6)))
    parser.add_argument("--workers", type=int, default=1, help="Concurrent isolated processes")
    parser.add_argument("--seed", type=int, default=DEFAULT_SEED, help="PF seed for each robot")
    parser.add_argument("--output", type=Path, default=Path("runs/benchmark"))
    args = parser.parse_args()
    if args.workers < 1 or args.seed < 0:
        parser.error("Use positive workers and a nonnegative seed")
    if any(len(set(ids)) != len(ids) for ids in (args.datasets, args.robots)):
        parser.error("Each dataset and robot must appear only once")
    run(args.root, args.output, args.datasets, args.robots, args.workers, args.seed)


if __name__ == "__main__":
    main()
