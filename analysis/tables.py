"""Print the README's result tables as Markdown, straight from results/*.csv.

    python3 analysis/tables.py [results_dir] > results/tables.md

Standard library only. The README tables are pasted from this output; nothing
in them is typed by hand.
"""
import csv
import sys
from pathlib import Path

LABEL = {"solo": "single-drone EKF", "naive": "naive cooperative", "ci": "CI cooperative"}
COND = {"nominal": "nominal", "outage_3_of_6": "3 of 6 lose GPS (20-50 s)",
        "outage_all": "all 6 lose GPS (20-50 s)"}
ATTACK = {"none": "clean", "gps_spoof": "GPS spoof", "byzantine": "Byzantine"}
MAGNITUDE = {"byz_bias": "constant offset", "byzantine": "drifting lie", "replay": "replay"}


def rows(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def pct(x, digits=1):
    return f"{100 * float(x):.{digits}f}%"


def table(header, body):
    out = ["| " + " | ".join(header) + " |", "|" + "|".join("---" for _ in header) + "|"]
    out += ["| " + " | ".join(str(c) for c in r) + " |" for r in body]
    return "\n".join(out)


def main(res):
    res = Path(res)
    est = rows(res / "estimation_summary.csv")
    runs = est[0]["runs"]
    print(f"### Estimation error ({runs} runs per row)\n")
    body = []
    for r in est:
        out = r["rmse_outage_m"]
        body.append([COND[r["condition"]], LABEL[r["filter"]], f"{float(r['rmse_all_m']):.2f}",
                     "-" if out == "nan" else f"{float(out):.2f}"])
    print(table(["condition", "filter", "RMSE, all drones (m)",
                 "RMSE, drones without GPS, in outage (m)"], body))

    print(f"\n### Consistency ({runs} runs; fraction of (epoch, drone) cells whose Monte Carlo"
          " mean lies inside the two-sided 95% chi-square bounds)\n")
    body = []
    for r in est:
        rn = r["range_nis_frac_in"]
        body.append([COND[r["condition"]], LABEL[r["filter"]],
                     f"{float(r['nees_mean']):.2f}", pct(r["nees_frac_in"]),
                     pct(r["nees_frac_above"]), pct(r["nees_frac_below"]),
                     f"{float(r['gps_nis_mean']):.2f}", pct(r["gps_nis_frac_in"]),
                     "-" if rn == "nan" else f"{float(r['range_nis_mean']):.2f}",
                     "-" if rn == "nan" else pct(rn)])
    print(table(["condition", "filter", "NEES mean (9 dof)", "NEES in", "above", "below",
                 "GPS NIS mean (3)", "GPS NIS in", "range NIS mean (1)", "range NIS in"], body))

    cal = rows(res / "detector_calibration.csv")
    print(f"\n### Detector calibration ({cal[0]['runs']} runs per row, calibration seeds"
          " 100001+, disjoint from evaluation seeds)\n")
    body = [[r["detector"], r["threshold"], f"{r['false_alarm_runs']}/{r['runs']}",
             f"[{pct(r['false_alarm_lo'])}, {pct(r['false_alarm_hi'])}]",
             r["spoof_median_delay_s"], r["byz_median_delay_s"]] for r in cal]
    print(table(["detector", "threshold", "clean runs with a false declaration", "95% CI",
                 "spoof median delay (s)", "Byzantine median delay (s)"], body))

    det = rows(res / "detection_summary.csv")
    print(f"\n### Compromised drone ({det[0]['runs']} runs per row, evaluation seeds)\n")
    body = []
    for r in det:
        attacked = r["attack"] != "none"
        body.append([
            ATTACK[r["attack"]], {"-": "off", "cusum": "CUSUM", "chi2": "single-sample"}[r["detector"]],
            (f"{pct(r['detect_rate'])} [{pct(r['detect_lo'])}, {pct(r['detect_hi'])}]"
             if attacked and r["detection"] == "on" else "-"),
            r["median_delay_s"] if r["median_delay_s"] != "nan" else "-",
            r["p90_delay_s"] if r["p90_delay_s"] != "nan" else "-",
            (f"{r['honest_declared_runs']}/{r['runs']}" if r["detection"] == "on" else "-"),
            f"{float(r['honest_rmse_m']):.2f}", f"{float(r['honest_max_err_p95_m']):.2f}",
            r["collisions_per_1000"],
        ])
    print(table(["attack", "detector", "detected [95% CI]", "median delay (s)",
                 "p90 delay (s)", "runs with an honest drone declared",
                 "honest RMSE after onset (m)", "honest worst error, p95 of runs (m)",
                 "collisions / 1,000 runs"], body))

    sr = rows(res / "spoof_rate_sweep.csv")
    sr.sort(key=lambda r: (float(r["spoof_rate_mps"]), r["detector"] != "cusum"))
    print(f"\n### GPS spoof walk-off rate ({sr[0]['runs']} runs per row)\n")
    body = [[r["spoof_rate_mps"], {"cusum": "CUSUM", "chi2": "single-sample"}[r["detector"]],
             pct(r["detect_rate"]), r["median_delay_s"], r["p90_delay_s"],
             r["median_offset_at_detection_m"], r["honest_declared_runs"]] for r in sr]
    print(table(["rate (m/s)", "detector", "detected within the run", "median delay (s)", "p90 delay (s)",
                 "spoof offset at median delay (m)", "runs with an honest drone declared"], body))

    col = rows(res / "collision_summary.csv")
    print(f"\n### Collisions ({col[0]['runs']} runs per row; collision = centres within 0.8 m,"
          " near miss = within 2.0 m, each encounter counted once)\n")
    body = []
    for r in col:
        av = r["avoidance"]
        if av != "none" and float(r["margin_sigma"]) > 0:
            av += f" + {float(r['margin_sigma']):g}-sigma margin"
        body.append([COND[r["condition"]], av, r["position_source"],
                     f"{r['collisions_per_1000']} ± {r['collisions_se_per_1000']}",
                     r["near_misses_per_1000"],
                     f"{pct(r['collision_run_rate'])} [{pct(r['collision_run_lo'])}, "
                     f"{pct(r['collision_run_hi'])}]",
                     r["min_separation_p05_m"]])
    print(table(["condition", "avoidance", "positions used", "collisions / 1,000 runs (± 1 SE)",
                 "near misses / 1,000 runs", "runs with >= 1 collision [95% CI]",
                 "min separation, 5th pct of runs (m)"], body))

    mag_path = res / "attack_magnitude.csv"
    if mag_path.exists():
        mag = rows(mag_path)
        print(f"\n### Size of the lie ({mag[0]['runs']} runs per row, evaluation seeds; honest"
              " errors are over the honest drones from attack onset to the end of the run;"
              " worst error p95 = the largest error in a run, 95th percentile over runs)\n")
        body = []
        for r in mag:
            delay = r["median_delay_s"]
            body.append([MAGNITUDE[r["attack"]], f"{float(r['magnitude']):g} {r['unit']}",
                         {"cusum": "CUSUM", "chi2": "single-sample"}[r["detector"]],
                         f"{pct(r['detect_rate'])} [{pct(r['detect_lo'])}, {pct(r['detect_hi'])}]",
                         "-" if delay == "nan" else delay,
                         f"{r['honest_declared_runs']}/{r['runs']}",
                         f"{float(r['honest_rmse_no_detection_m']):.3f}",
                         f"{float(r['honest_max_err_p95_no_detection_m']):.2f}",
                         f"{float(r['honest_max_err_p95_m']):.2f}"])
        print(table(["attack", "size", "detector", "attacker declared [95% CI]",
                     "median delay (s)", "runs with an honest drone declared",
                     "honest RMSE, liar believed (m)",
                     "honest worst error p95, liar believed (m)",
                     "honest worst error p95, with detection (m)"], body))

    bench_path = res / "benchmark.csv"
    if bench_path.exists():
        with open(bench_path, newline="") as f:
            note = f.readline().lstrip("# ").strip()
            bench = list(csv.DictReader(f))
        stack = {"ekf_only": "per-drone EKF only", "ci_fusion": "+ CI range fusion",
                 "full_stack": "+ detector and ORCA"}
        print(f"\n### Throughput, one 60 s run on one thread ({note}; fastest repetition)\n")
        body = [[r["n_drones"], stack[r["stack"]], f"{float(r['wall_s_best']) * 1000:.1f}",
                 f"{float(r['steps_per_s']):,.0f}", f"{float(r['drone_steps_per_s']):,.0f}",
                 f"{float(r['realtime_factor']):,.0f}x"]
                for r in bench if r["part"] == "single_run"]
        print(table(["drones", "what runs", "wall time (ms)", "sim steps / s",
                     "drone-steps / s", "faster than real time"], body))
        print("\n### Monte Carlo throughput (full 6-drone stack, 60 s runs)\n")
        body = [[r["threads"], r["runs"], f"{float(r['runs_per_s']):.1f}"]
                for r in bench if r["part"] == "monte_carlo"]
        print(table(["threads", "runs timed", "runs / s"], body))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "results")
