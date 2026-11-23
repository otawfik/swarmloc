"""Compare a fresh `sweep --quick` with the committed one.

Usage: python3 analysis/check_quick.py results/quick results/ci

The simulation uses its own RNG and normal transform, so a seed gives the same
noise on every platform, and on one platform a seed reproduces bit for bit
(tests/test_sim.cpp checks that). Across platforms it does not: libm's log,
sin and cos differ in the last bit between macOS/clang and Linux/GCC, and the
closed loop (gates, CUSUM thresholds, avoidance) amplifies that until a run on
one platform is a different sample from the same distribution. The committed
reference comes from macOS/arm64 and CI runs on Linux/x86-64, so this is a
statistical comparison and each tolerance is chosen for what the number is:

* Well-behaved filters (solo, CI): relative tolerances. These agree to a few
  per cent across platforms at the quick sample size.
* The naive filter: it is the diverging baseline, and how far a diverged
  filter has run away is not a reproducible quantity. Its rows are checked for
  the property the README claims (grossly overconfident, worse than CI), and
  for order of magnitude only.
* Collision counts: rare, clustered events. Compared against the Monte Carlo
  standard error that the sweep writes next to each count.

Standard library only, so CI needs no pip install.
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
    # 50 runs per row and several rows sit on the detection threshold, where a
    # handful of runs flip between platforms; the band is two binomial SEs wide.
    ("attack_magnitude.csv", ["attack", "magnitude", "detector"], {
        "detect_rate": (0.0, 0.15),
        "honest_rmse_m": (0.10, 0.05),
    }),
    ("collision_summary.csv", ["condition", "avoidance", "position_source", "margin_sigma"], {
        "near_misses_per_1000": (0.25, 150.0),
    }),
]

NAIVE_FACTOR = 3.0  # order-of-magnitude band for the diverging baseline
NAIVE_COLUMNS = ["rmse_all_m", "nees_mean", "gps_nis_mean"]
NEES_DOF = 9
COLLISION_SIGMAS = 4.0
COLLISION_FLOOR = 40.0  # per 1,000 runs; the SE estimate is itself noisy near zero


def load(path, keys):
    with open(path, newline="") as f:
        return {tuple(row[k] for k in keys): row for row in csv.DictReader(f)}


class Report:
    def __init__(self):
        self.compared = 0
        self.failures = 0

    def check(self, ok, message):
        self.compared += 1
        if not ok:
            self.failures += 1
            print("FAIL " + message)


def within(e, a, rel, abs_tol):
    if math.isnan(e) and math.isnan(a):
        return True
    if math.isnan(e) != math.isnan(a):
        return False
    return abs(a - e) <= max(abs_tol, rel * abs(e))


def check_naive(rep, exp, act):
    """The baseline must be inconsistent and worse than CI; magnitudes only roughly."""
    for key, erow in exp.items():
        cond, filt = key
        if filt != "naive":
            continue
        arow = act[key]
        for col in NAIVE_COLUMNS:
            e, a = float(erow[col]), float(arow[col])
            rep.check(e / NAIVE_FACTOR <= a <= e * NAIVE_FACTOR,
                      f"estimation_summary.csv {key} {col}: expected within x{NAIVE_FACTOR:g} "
                      f"of {e}, got {a}")
        rep.check(float(arow["nees_mean"]) > 10 * NEES_DOF,
                  f"estimation_summary.csv {key}: naive NEES mean {arow['nees_mean']} is not "
                  f"clearly above its {NEES_DOF} dof")
        rep.check(float(arow["nees_frac_above"]) > 0.9,
                  f"estimation_summary.csv {key}: naive NEES above its bounds in only "
                  f"{arow['nees_frac_above']} of cells")
        ci = act[(cond, "ci")]
        rep.check(float(arow["rmse_all_m"]) > float(ci["rmse_all_m"]),
                  f"estimation_summary.csv {key}: naive RMSE {arow['rmse_all_m']} not above "
                  f"CI RMSE {ci['rmse_all_m']}")


def main(expected_dir, actual_dir):
    rep = Report()
    for name, keys, cols in CHECKS:
        exp = load(Path(expected_dir) / name, keys)
        act = load(Path(actual_dir) / name, keys)
        for key, erow in exp.items():
            if key not in act:
                rep.check(False, f"{name} {key}: row missing")
                continue
            if name == "estimation_summary.csv" and erow["filter"] == "naive":
                continue  # handled by check_naive
            for col, (rel, abs_tol) in cols.items():
                e, a = float(erow[col]), float(act[key][col])
                rep.check(within(e, a, rel, abs_tol), f"{name} {key} {col}: expected {e}, got {a}")
            if name == "collision_summary.csv":
                e, a = float(erow["collisions_per_1000"]), float(act[key]["collisions_per_1000"])
                se = math.hypot(float(erow["collisions_se_per_1000"]),
                                float(act[key]["collisions_se_per_1000"]))
                tol = max(COLLISION_FLOOR, COLLISION_SIGMAS * se)
                rep.check(abs(a - e) <= tol,
                          f"{name} {key} collisions_per_1000: expected {e}, got {a} "
                          f"(tolerance {tol:.1f} from the two standard errors)")
        if name == "estimation_summary.csv":
            check_naive(rep, exp, act)
    print(f"{rep.compared} checks, {rep.failures} failed")
    return 1 if rep.failures else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2]))
