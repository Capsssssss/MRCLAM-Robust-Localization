"""Check a complete Dataset 1 replay against the published reference CSV."""

import argparse
import csv
import math
from pathlib import Path

REFERENCE = Path(__file__).resolve().parents[1] / "results" / "metrics.csv"


def read_table(path, keys=("robot", "method")):
    with path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    table = {tuple(row[field] for field in keys): row for row in rows}
    if len(table) != len(rows):
        raise ValueError(f"Duplicate {keys} in {path}")
    return table


def compare(path, *, pf_runs=False):
    source = REFERENCE.with_name("pf_runs.csv") if pf_runs else REFERENCE
    keys = ("robot", "method", "particles", "seed") if pf_runs else ("robot", "method")
    reference, actual = read_table(source, keys), read_table(path, keys)
    if actual.keys() != reference.keys():
        raise ValueError(f"Expected Dataset 1 and the same run settings as {source.name}")
    fields = ["samples", "observations", "updates", "clipped", "rmse_m", "p95_m"]
    if pf_runs:
        fields.extend(["resamples", "mean_ess"])
    for key, row in reference.items():
        for field in fields:
            expected, value = row[field], actual[key][field]
            if field.endswith("_m") or field == "mean_ess":
                ok = math.isclose(float(expected), float(value), rel_tol=1e-6, abs_tol=1e-8)
            else:
                ok = int(expected) == int(value)
            if not ok:
                raise ValueError(f"{key} {field} expected {expected}, got {value}")
    print(f"Matched all {len(actual)} rows of {source.name}.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("metrics", type=Path)
    parser.add_argument("--pf-runs", type=Path, help="Also check all reference particle runs")
    args = parser.parse_args()
    try:
        compare(args.metrics)
        if args.pf_runs:
            compare(args.pf_runs, pf_runs=True)
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.error(str(error))
