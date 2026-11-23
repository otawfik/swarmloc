"""Figures for the README, drawn only from files in results/.

    .venv/bin/python analysis/plot.py [--results results] [--docs docs] [--trace trace.csv]

The replay GIF needs a per-epoch trace from one seed:

    ./build/simulate --seed 5 --trace results/replay_trace.csv \
        attack=byzantine detection=on avoidance=orca
"""
import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402

# Fixed slot order: one colour per filter wherever it appears.
COLORS = {"solo": "#2a78d6", "naive": "#eb6834", "ci": "#1baf7a"}
LABELS = {"solo": "single-drone EKF", "naive": "naive cooperative", "ci": "CI cooperative"}
INK, INK2, GRID, SURFACE = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"

plt.rcParams.update({
    "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
    "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2, "ytick.color": INK2,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8,
    "axes.spines.top": False, "axes.spines.right": False,
    "font.size": 10, "axes.titlesize": 11, "axes.titleweight": "bold", "lines.linewidth": 2,
    "legend.frameon": False,
})


def error_bands(results, docs):
    ts = pd.read_csv(results / "estimation_timeseries.csv")
    fig, axes = plt.subplots(1, 2, figsize=(11, 4), sharey=False)
    for ax, cond, title in [
        (axes[0], "nominal", "All drones, GPS mostly available"),
        (axes[1], "outage_3_of_6", "Drones 0-2 lose GPS for t = 20-50 s"),
    ]:
        for f in ["solo", "ci"]:
            d = ts[(ts.condition == cond) & (ts["filter"] == f)]
            ax.fill_between(d.t, d.err_p05, d.err_p95, color=COLORS[f], alpha=0.15, linewidth=0)
            ax.plot(d.t, d.err_p50, color=COLORS[f], label=f"{LABELS[f]}: median, 5-95%")
            ax.plot(d.t, d.sigma_mean, color=COLORS[f], linestyle=":", linewidth=1.5,
                    label=f"{LABELS[f]}: filter's own sigma")
        if cond != "nominal":
            ax.axvspan(20, 50, color=GRID, alpha=0.5, linewidth=0)
        ax.set_title(title, loc="left")
        ax.set_xlabel("time (s)")
        ax.set_ylabel("3-D position error (m)")
        ax.set_ylim(bottom=0)
    axes[1].legend(loc="upper left", fontsize=8)
    fig.tight_layout()
    fig.savefig(docs / "error_over_time.png", dpi=150)
    plt.close(fig)


def nees(results, docs):
    ts = pd.read_csv(results / "estimation_timeseries.csv")
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for ax, cond, title in [
        (axes[0], "nominal", "Mean NEES across runs, drone 0, nominal"),
        (axes[1], "outage_3_of_6", "Same, drone 0 loses GPS for t = 20-50 s"),
    ]:
        for f in ["solo", "naive", "ci"]:
            d = ts[(ts.condition == cond) & (ts["filter"] == f)]
            ax.plot(d.t, d.nees_drone0_mean, color=COLORS[f], label=LABELS[f], linewidth=1.5)
        d = ts[(ts.condition == cond) & (ts["filter"] == "ci")]
        ax.plot(d.t, d.nees_lo, color=INK2, linewidth=1, linestyle="--",
                label="95% bounds for a consistent filter")
        ax.plot(d.t, d.nees_hi, color=INK2, linewidth=1, linestyle="--")
        ax.set_yscale("log")
        ax.set_title(title, loc="left")
        ax.set_xlabel("time (s)")
        ax.set_ylabel("NEES (9 states, log scale)")
    axes[0].legend(loc="center right", fontsize=8)
    fig.tight_layout()
    fig.savefig(docs / "nees.png", dpi=150)
    plt.close(fig)


def detection(results, docs):
    times = pd.read_csv(results / "detection_times.csv")
    rate = pd.read_csv(results / "spoof_rate_sweep.csv")
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    ax = axes[0]
    for attack, color, label in [("gps_spoof", COLORS["solo"], "GPS spoof, 0.3 m/s walk-off"),
                                 ("byzantine", COLORS["naive"], "Byzantine, lie grows 1 m/s")]:
        d = times[(times.attack == attack) & (times.detector == "cusum")].delay_s
        n = len(d)
        x = np.sort(d.dropna().values)
        y = np.arange(1, len(x) + 1) / n
        ax.step(np.r_[0, x], np.r_[0, y], where="post", color=color, label=label)
    ax.set_xlabel("time from attack onset to declaration (s)")
    ax.set_ylabel("fraction of runs detected")
    ax.set_title("Detection time, CUSUM + majority vote", loc="left")
    ax.set_ylim(0, 1.02)
    ax.set_xlim(left=0)
    ax.legend(loc="lower right", fontsize=8)

    ax = axes[1]
    for det, color, name in [("cusum", COLORS["solo"], "CUSUM (k=4, h=150)"),
                             ("chi2", COLORS["naive"], "single-sample (s >= 16)")]:
        d = rate[rate.detector == det]
        ax.plot(d.spoof_rate_mps, d.median_delay_s, color=color, marker="o", markersize=5,
                label=f"{name}: median")
        ax.fill_between(d.spoof_rate_mps, d.median_delay_s, d.p90_delay_s, color=color,
                        alpha=0.12, linewidth=0)
    ax.set_yscale("log")
    ax.set_xscale("log")
    ax.set_xlabel("spoof walk-off rate (m/s, log scale)")
    ax.set_ylabel("seconds to declare (log)")
    ax.set_title("Time to declare vs spoof rate (band: median to p90)", loc="left")
    ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(docs / "detection.png", dpi=150)
    plt.close(fig)


def collisions(results, docs):
    c = pd.read_csv(results / "collision_summary.csv")
    c = c[c.avoidance != "none"]
    labels = []
    for _, r in c[c.condition == "nominal"].iterrows():
        lab = f"{r.avoidance}, {r.position_source}"
        if r.margin_sigma > 0:
            lab += f" + {r.margin_sigma:g}-sigma margin"
        labels.append(lab)
    y = np.arange(len(labels))
    fig, ax = plt.subplots(figsize=(8, 3.6))
    h = 0.38
    for k, (cond, color, name) in enumerate([("nominal", COLORS["solo"], "nominal"),
                                             ("outage_3_of_6", COLORS["naive"],
                                              "3 of 6 drones lose GPS 20-50 s")]):
        d = c[c.condition == cond]
        ax.barh(y + (k - 0.5) * h, d.collisions_per_1000, height=h - 0.04, color=color, label=name)
        for yy, v in zip(y + (k - 0.5) * h, d.collisions_per_1000):
            ax.text(v, yy, f" {v:g}", va="center", fontsize=8, color=INK)
    ax.set_yticks(y, labels)
    ax.invert_yaxis()
    ax.set_xscale("symlog", linthresh=10)
    ax.set_xlabel("collisions per 1,000 runs (symlog)")
    ax.set_title("Avoidance on true vs estimated positions", loc="left")
    ax.legend(loc="lower right", fontsize=8)
    ax.grid(axis="y", visible=False)
    fig.tight_layout()
    fig.savefig(docs / "collisions.png", dpi=150)
    plt.close(fig)


def attack_magnitude(results, docs):
    path = results / "attack_magnitude.csv"
    if not path.exists():
        return
    a = pd.read_csv(path)
    panels = [("byz_bias", "Constant broadcast offset", "offset (m, log scale)"),
              ("byzantine", "Drifting broadcast lie (capped at 12 m)", "drift rate (m/s, log scale)"),
              ("replay", "Replayed old broadcasts", "age of replayed message (s, log scale)")]
    dets = [("cusum", COLORS["solo"], "CUSUM (k=4, h=150)"),
            ("chi2", COLORS["naive"], "single-sample (s >= 16)")]
    fig, axes = plt.subplots(2, 3, figsize=(12.5, 6.6), sharex="col")
    for col, (attack, title, xlabel) in enumerate(panels):
        d = a[a.attack == attack]
        ax = axes[0, col]
        for det, color, name in dets:
            g = d[d.detector == det]
            ax.fill_between(g.magnitude, g.detect_lo, g.detect_hi, color=color, alpha=0.15,
                            linewidth=0)
            ax.plot(g.magnitude, g.detect_rate, color=color, marker="o", markersize=5, label=name)
        ax.set_xscale("log")
        ax.set_ylim(-0.03, 1.03)
        ax.set_title(title, loc="left")
        if col == 0:
            ax.set_ylabel("attacker declared (fraction of runs)")
            ax.legend(loc="lower right", fontsize=8, title="band: 95% Wilson interval",
                      title_fontsize=7)
        ax = axes[1, col]
        g = d[d.detector == "cusum"]
        ax.plot(g.magnitude, g.honest_max_err_p95_no_detection_m, color=INK2, marker="s",
                markersize=5, linestyle="--", label="liar believed (no detection)")
        ax.plot(g.magnitude, g.honest_max_err_p95_m, color=COLORS["ci"], marker="o", markersize=5,
                label="liar isolated (CUSUM + vote)")
        ax.set_xscale("log")
        ax.set_ylim(0, 1.08 * a.honest_max_err_p95_no_detection_m.max())
        ax.set_xlabel(xlabel)
        if col == 0:
            ax.set_ylabel("worst honest position error in a run,\n95th percentile of runs (m)")
            ax.legend(loc="lower left", fontsize=8)
    fig.tight_layout()
    fig.savefig(docs / "attack_magnitude.png", dpi=150)
    plt.close(fig)


def ellipses(results, docs):
    """Top view of one drone through a GPS outage: truth, estimate, 95% ellipses."""
    from matplotlib.patches import Ellipse
    panels = [("solo", results / "trace_outage_solo.csv"), ("ci", results / "trace_outage_ci.csv")]
    if not all(path.exists() for _, path in panels):
        return
    drone, scale = 0, np.sqrt(5.991)  # 95% of a 2-D Gaussian
    fig, axes = plt.subplots(1, 2, figsize=(12, 5.2), sharex=True, sharey=True)
    for ax, (f, path) in zip(axes, panels):
        t = pd.read_csv(path)
        d = t[(t.drone == drone) & (t.t >= 15) & (t.t <= 55)]
        ax.plot(d.true_x, d.true_y, color=INK, linewidth=1.5, label="true path")
        ax.plot(d.est_x, d.est_y, color=COLORS[f], linewidth=1.5, label="estimated path")
        for _, r in d.iloc[::4].iterrows():
            cov = np.array([[r.pxx, r.pxy], [r.pxy, r.pyy]])
            w, v = np.linalg.eigh(cov)
            ang = np.degrees(np.arctan2(v[1, 1], v[0, 1]))
            ax.add_patch(Ellipse((r.est_x, r.est_y), 2 * scale * np.sqrt(w[1]),
                                 2 * scale * np.sqrt(w[0]), angle=ang, facecolor=COLORS[f],
                                 alpha=0.10, edgecolor=COLORS[f], linewidth=0.8))
        out = d[(d.t >= 20) & (d.t < 50)]
        ax.plot(out.true_x, out.true_y, color=INK, linewidth=3.5, alpha=0.25,
                label="true path while GPS is out (20-50 s)")
        err = np.hypot(out.est_x - out.true_x, out.est_y - out.true_y)
        half = 0.5 * (out.pxx + out.pyy)
        major = scale * np.sqrt(half + np.hypot(0.5 * (out.pxx - out.pyy), out.pxy))
        ax.set_title(f"{LABELS[f]}\n95% region grows to {major.max():.1f} m, "
                     f"worst error {err.max():.1f} m", loc="left")
        ax.set_aspect("equal")
        ax.set_xlabel("x (m)")
        ax.legend(loc="upper right", fontsize=8, title="ellipses: filter's own 95% region, every 2 s",
                  title_fontsize=7)
    axes[0].set_ylabel("y (m)")
    fig.tight_layout()
    fig.savefig(docs / "trajectory_ellipses.png", dpi=150)
    plt.close(fig)


def scaling(results, docs):
    path = results / "benchmark.csv"
    if not path.exists():
        return
    b = pd.read_csv(path, comment="#")
    b = b[b.part == "single_run"]
    names = [("ekf_only", COLORS["solo"], "per-drone EKF only"),
             ("ci_fusion", COLORS["ci"], "+ CI range fusion"),
             ("full_stack", COLORS["naive"], "+ detector and ORCA avoidance")]
    fig, ax = plt.subplots(figsize=(6.4, 4))
    for stack, color, label in names:
        d = b[b["stack"] == stack]
        ax.plot(d.n_drones, d.steps_per_s, color=color, marker="o", markersize=5, label=label)
    ax.axhline(100, color=INK2, linewidth=1, linestyle="--")
    ax.text(b.n_drones.min(), 115, "real time (100 steps/s)", fontsize=8, color=INK2)
    ax.set_xscale("log", base=2)
    ax.set_yscale("log")
    ax.set_xticks(sorted(b.n_drones.unique()), [str(n) for n in sorted(b.n_drones.unique())])
    ax.set_xlabel("drones in the swarm")
    ax.set_ylabel("simulation steps per second (one thread, log)")
    ax.set_title("Throughput vs swarm size", loc="left")
    ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(docs / "scaling.png", dpi=150)
    plt.close(fig)


def replay(trace_path, docs):
    t = pd.read_csv(trace_path)
    times = np.sort(t.t.unique())
    frames = times[::5]  # 2 Hz of sim time per frame
    n = t.drone.nunique()
    attacker = t[t.is_attacker == 1].drone.unique()
    attacker = int(attacker[0]) if len(attacker) else -1

    fig, ax = plt.subplots(figsize=(6, 6))
    lim = 45
    trails = {d: ax.plot([], [], color=GRID, linewidth=1)[0] for d in range(n)}
    true_pts = ax.scatter([], [], s=60, color=INK, zorder=3, label="true position")
    est_pts = ax.scatter([], [], s=60, facecolors="none", edgecolors=COLORS["ci"], linewidths=2,
                         zorder=4, label="own estimate")
    bc_pts = ax.scatter([], [], s=70, marker="x", color=COLORS["naive"], zorder=5,
                        label="what it broadcasts")
    trk_pts = ax.scatter([], [], s=90, marker="s", facecolors="none", edgecolors=COLORS["solo"],
                         linewidths=1.5, zorder=5, label="swarm's range-only track")
    labels = [ax.text(0, 0, str(d), fontsize=8, color=INK2) for d in range(n)]
    status = ax.text(-lim + 2, lim - 5, "", fontsize=9, color=INK, va="top")
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.legend(loc="lower left", fontsize=7)

    def draw(i):
        now = frames[i]
        f = t[t.t == now].sort_values("drone")
        hist = t[t.t <= now]
        for d in range(n):
            h = hist[hist.drone == d]
            trails[d].set_data(h.true_x.values[-60:], h.true_y.values[-60:])
            labels[d].set_position((f.true_x.values[d] + 1.5, f.true_y.values[d] + 1.5))
        true_pts.set_offsets(np.c_[f.true_x, f.true_y])
        est_pts.set_offsets(np.c_[f.est_x, f.est_y])
        lying = f[(f.drone == attacker) & (f.attack_active == 1)]
        bc_pts.set_offsets(np.c_[lying.bc_x, lying.bc_y] if len(lying) else np.empty((0, 2)))
        trk = f[f.track_x.notna()]
        trk_pts.set_offsets(np.c_[trk.track_x, trk.track_y] if len(trk) else np.empty((0, 2)))
        a = f[f.drone == attacker]
        msg = f"t = {now:5.1f} s"
        if len(a) and a.attack_active.values[0]:
            msg += f"\ndrone {attacker} broadcasting false position"
            msg += f"\naccusations against it: {int(a.accusations.values[0])}/{n - 1}"
            if a.declared.values[0]:
                msg += "\nDECLARED: broadcasts ignored, tracked by range"
        status.set_text(msg)
        return []

    anim = FuncAnimation(fig, draw, frames=len(frames), blit=False)
    anim.save(docs / "replay.gif", writer=PillowWriter(fps=8), dpi=80)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--results", default="results")
    p.add_argument("--docs", default="docs")
    p.add_argument("--trace", default="results/replay_trace.csv")
    a = p.parse_args()
    results, docs = Path(a.results), Path(a.docs)
    docs.mkdir(exist_ok=True)
    error_bands(results, docs)
    nees(results, docs)
    detection(results, docs)
    collisions(results, docs)
    attack_magnitude(results, docs)
    ellipses(results, docs)
    scaling(results, docs)
    if Path(a.trace).exists():
        replay(a.trace, docs)


if __name__ == "__main__":
    main()
