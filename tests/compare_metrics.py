"""Check a complete Dataset 1 replay against the published reference CSV."""

import argparse
import csv
import math
from pathlib import Path

REFERENCE = Path(__file__).resolve().parents[1] / "results" / "metrics.csv"


def read_table(path):
    with path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    table = {(row["robot"], row["method"]): row for row in rows}
    if len(table) != len(rows):
        raise ValueError(f"Duplicate robot/method in {path}")
    return table


def compare(path):
    reference, actual = read_table(REFERENCE), read_table(path)
    if actual.keys() != reference.keys():
        raise ValueError("Expected Dataset 1, robots 1 to 5, with all four methods")
    for key, row in reference.items():
        for field in ("samples", "observations", "updates", "clipped", "rmse_m", "p95_m"):
            expected, value = row[field], actual[key][field]
            if field.endswith("_m"):
                ok = math.isclose(float(expected), float(value), rel_tol=1e-6, abs_tol=1e-8)
            else:
                ok = int(expected) == int(value)
            if not ok:
                raise ValueError(f"{key} {field} expected {expected}, got {value}")
    print(f"Matched all {len(actual)} robot/method pairs.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("metrics", type=Path)
    args = parser.parse_args()
    try:
        compare(args.metrics)
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.error(str(error))
