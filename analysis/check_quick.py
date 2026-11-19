"""Compare a fresh `sweep --quick` with the committed one.

Usage: python3 analysis/check_quick.py results/quick results/ci

The simulation uses its own RNG and normal transform, so the same seed gives the
same noise on every platform. Floating-point results can still differ in the
last bits between compilers and libm versions, and in a closed-loop simulation
those differences can change a borderline event (a gated measurement, a near
miss). The tolerances below are loose enough for that and tight enough to catch
a real regression. Standard library only, so CI needs no pip install.
"""
import csv
import math
import sys
from pathlib import Path

# (file, key columns, {column: (relative tolerance, absolute tolerance)})
CHECKS = [
    ("estimation_summary.csv", ["condition", "filter"], {
        "rmse_all_m": (0.10, 0.05),
        "rmse_outage_m": (0.10, 0.10),
        "nees_mean": (0.10, 0.3),
        "nees_frac_in": (0.0, 0.08),
        "gps_nis_mean": (0.10, 0.2),
    }),
    ("detection_summary.csv", ["attack", "detection", "detector"], {
        "detect_rate": (0.0, 0.07),
        "median_delay_s": (0.15, 0.5),
        "honest_declared_rate": (0.0, 0.07),
        "honest_rmse_m": (0.10, 0.05),
    }),
    ("collision_summary.csv", ["condition", "avoidance", "position_source", "margin_sigma"], {
        "collisions_per_1000": (0.25, 40.0),
        "near_misses_per_1000": (0.25, 150.0),
    }),
]


def load(path, keys):
    with open(path, newline="") as f:
        return {tuple(row[k] for k in keys): row for row in csv.DictReader(f)}


def main(expected_dir, actual_dir):
    failures = 0
    compared = 0
    for name, keys, cols in CHECKS:
        exp = load(Path(expected_dir) / name, keys)
        act = load(Path(actual_dir) / name, keys)
        for key, erow in exp.items():
            if key not in act:
                print(f"MISSING {name} {key}")
                failures += 1
                continue
            for col, (rel, abs_tol) in cols.items():
                e, a = float(erow[col]), float(act[key][col])
                compared += 1
                if math.isnan(e) and math.isnan(a):
                    continue
                if math.isnan(e) != math.isnan(a) or abs(a - e) > max(abs_tol, rel * abs(e)):
                    print(f"FAIL {name} {key} {col}: expected {e}, got {a}")
                    failures += 1
    print(f"{compared} values compared, {failures} outside tolerance")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2]))
