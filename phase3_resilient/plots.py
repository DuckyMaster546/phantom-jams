"""Phase 3 figures from the benchmark CSV.

* phase3_resilience_comparison.png - throughput, speed std, hard brakes, and
  cut-ins per controller, cut-ins OFF vs ON, at 5% and 10% AV.
* phase3_sensitivity_and_tradeoff.png - cut-in gap threshold sweep, cloud
  latency sweep, and throughput-vs-hard-brakes scatter (cut-ins ON).

Usage: python phase3_resilient/plots.py
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

import sys

HERE = Path(__file__).resolve().parent
if str(HERE.parent) not in sys.path:
    sys.path.insert(0, str(HERE.parent))
from bench_stats import mean_ci95  # noqa: E402
RESULTS_DIR = HERE / "results"
FIGURES_DIR = HERE / "figures"

CONTROLLERS = ("human", "follower_stopper", "cloud_lookahead", "gap_ceiling_cloud", "resilient_cloud")
LABELS = {
    "human": "Human (0% AV)",
    "follower_stopper": "FollowerStopper",
    "cloud_lookahead": "Cloud Look-Ahead",
    "gap_ceiling_cloud": "Gap-Ceiling Cloud",
    "resilient_cloud": "Resilient Cloud",
}
SHORT = {
    "human": "Human",
    "follower_stopper": "FollowerStopper",
    "cloud_lookahead": "Cloud Look-Ahead",
    "gap_ceiling_cloud": "Gap-Ceiling Cloud (24 m)",
    "resilient_cloud": "Resilient Cloud (ours)",
}
COLORS = {
    "human": "#555555",
    "follower_stopper": "#1f77b4",
    "cloud_lookahead": "#2ca02c",
    "gap_ceiling_cloud": "#ff7f0e",
    "resilient_cloud": "#9467bd",
}
MARKERS = {"human": "x", "follower_stopper": "o", "cloud_lookahead": "^", "gap_ceiling_cloud": "s", "resilient_cloud": "D"}


def _stats(df: pd.DataFrame, col: str) -> tuple[float, float]:
    """Mean and two-sided 95% Student-t CI half-width."""
    st = mean_ci95(df[col].to_numpy())
    half = st["ci95_half"]
    return st["mean"], (half if np.isfinite(half) else 0.0)


def _n_seeds(df: pd.DataFrame) -> int:
    return int(df.groupby(["experiment", "controller", "penetration_pct", "cutins_enabled"])["seed"].nunique().max())


def plot_resilience_comparison(df: pd.DataFrame, out_path: Path) -> None:
    main = df[df["experiment"] == "main"]
    metrics = [
        ("throughput_vph", "Throughput (veh/hr)", "Higher = more capacity"),
        ("speed_std_kmh", "Speed Std. Dev. (km/h)", "Lower = smoother flow"),
        ("hard_brake_events", "Hard Brakes per Run (a < -2 m/s\u00b2)", "Lower = safer, calmer"),
        ("cutin_events", "Cut-Ins per Run", "Impatient merges into AV gaps"),
    ]
    scenarios = [(5.0, False), (5.0, True), (10.0, False), (10.0, True)]

    fig, axes = plt.subplots(len(metrics), len(scenarios), figsize=(15.5, 14.5), dpi=150)
    x = np.arange(len(CONTROLLERS))
    for j, (pen, cut) in enumerate(scenarios):
        for i, (col, ylabel, hint) in enumerate(metrics):
            ax = axes[i, j]
            means, stds, colors = [], [], []
            for ctrl in CONTROLLERS:
                if ctrl == "human":
                    sub = main[(main["controller"] == "human") & (main["cutins_enabled"] == cut)]
                else:
                    sub = main[(main["controller"] == ctrl) & (main["cutins_enabled"] == cut)
                               & (main["penetration_pct"] == pen)]
                m, s = _stats(sub, col)
                means.append(m)
                stds.append(s)
                colors.append(COLORS[ctrl])
            bars = ax.bar(x, means, yerr=stds, color=colors, capsize=3, edgecolor="black", linewidth=0.5,
                          error_kw={"elinewidth": 1.0})
            bars[CONTROLLERS.index("resilient_cloud")].set_edgecolor("#4a235a")
            bars[CONTROLLERS.index("resilient_cloud")].set_linewidth(1.8)
            top = max(m + s for m, s in zip(means, stds))
            for xi, m, s in zip(x, means, stds):
                ax.text(xi, m + s + 0.03 * max(top, 1.0), f"{m:,.0f}" if m >= 100 else f"{m:.1f}",
                        ha="center", va="bottom", fontsize=8)
            ax.set_ylim(0, max(top * 1.22, 1.0))
            ax.set_xticks(x)
            ax.set_xticklabels([LABELS[c] for c in CONTROLLERS], fontsize=8, rotation=28, ha="right",
                               rotation_mode="anchor")
            ax.grid(True, axis="y", alpha=0.25)
            if j == 0:
                ax.set_ylabel(ylabel, fontsize=10)
            if i == 0:
                ax.set_title(f"{pen:.0f}% AV, cut-ins {'ON' if cut else 'OFF'}\n({hint})", fontsize=10.5)
            elif j == 0:
                ax.set_title(hint, fontsize=9, color="#444444")

    fig.suptitle(
        f"Phase 3: Cut-In Resilience on the 100-Car Corridor ({_n_seeds(main)} paired seeds, mean \u00b1 95% CI, \u03c4_cloud = 2 s)",
        fontsize=13.5, fontweight="bold", y=0.995,
    )
    fig.subplots_adjust(left=0.06, right=0.985, top=0.93, bottom=0.04, hspace=0.55, wspace=0.22)
    fig.savefig(out_path)
    plt.close(fig)


def _line_panel(ax, df, xcol, ycol, ylabel, title):
    for ctrl in ("cloud_lookahead", "resilient_cloud"):
        xs, ms, ss = [], [], []
        for xv in sorted(df[xcol].unique()):
            sub = df[(df["controller"] == ctrl) & (df[xcol] == xv)]
            m, s = _stats(sub, ycol)
            xs.append(xv)
            ms.append(m)
            ss.append(s)
        ax.errorbar(xs, ms, yerr=ss, label=SHORT[ctrl], color=COLORS[ctrl], marker=MARKERS[ctrl],
                    linewidth=2.0, markersize=6.5, capsize=3.5)
    ax.set_ylabel(ylabel)
    ax.set_title(title, fontsize=10.5)
    ax.grid(True, alpha=0.25)


def plot_sensitivity_and_tradeoff(df: pd.DataFrame, out_path: Path) -> None:
    thr = df[df["experiment"] == "threshold_sweep"]
    lat = df[df["experiment"] == "latency_sweep"]
    main_on = df[(df["experiment"] == "main") & (df["cutins_enabled"] == True)]  # noqa: E712

    fig = plt.figure(figsize=(16.5, 8.6), dpi=150)
    gs = fig.add_gridspec(2, 3, width_ratios=[1.0, 1.0, 1.25])
    ax_t_thr = fig.add_subplot(gs[0, 0])
    ax_h_thr = fig.add_subplot(gs[1, 0])
    ax_t_lat = fig.add_subplot(gs[0, 1])
    ax_h_lat = fig.add_subplot(gs[1, 1])
    ax = fig.add_subplot(gs[:, 2])

    _line_panel(ax_t_thr, thr, "cutin_gap_threshold_m", "throughput_vph", "Throughput (veh/hr)",
                "Cut-in gap threshold: throughput")
    _line_panel(ax_h_thr, thr, "cutin_gap_threshold_m", "hard_brake_events", "Hard Brakes per Run",
                "Cut-in gap threshold: hard brakes")
    for a_ in (ax_t_thr, ax_h_thr):
        a_.set_xlabel("Cut-in gap threshold (m)")
        a_.set_xticks([20, 28, 36])

    _line_panel(ax_t_lat, lat, "tau_cloud_s", "throughput_vph", "Throughput (veh/hr)",
                "Cloud latency: throughput")
    _line_panel(ax_h_lat, lat, "tau_cloud_s", "hard_brake_events", "Hard Brakes per Run",
                "Cloud latency: hard brakes")
    for a_ in (ax_t_lat, ax_h_lat):
        a_.set_xlabel("Cloud latency \u03c4 (s)")
        a_.set_xticks([0, 2, 5, 10])
    ax_t_thr.legend(frameon=False, fontsize=9, loc="lower right")

    # Pareto scatter: throughput vs hard brakes with cut-ins ON, 5% and 10% AV.
    for ctrl in CONTROLLERS:
        for pen, filled in ((5.0, True), (10.0, False)):
            if ctrl == "human":
                if pen != 5.0:
                    continue
                sub = main_on[main_on["controller"] == "human"]
            else:
                sub = main_on[(main_on["controller"] == ctrl) & (main_on["penetration_pct"] == pen)]
            hb, hb_s = _stats(sub, "hard_brake_events")
            tp, tp_s = _stats(sub, "throughput_vph")
            label = None
            if ctrl == "human":
                label = "Human (0% AV)"
            elif pen == 5.0:
                label = SHORT[ctrl]
            ax.errorbar(hb, tp, xerr=hb_s, yerr=tp_s, fmt=MARKERS[ctrl], color=COLORS[ctrl],
                        markersize=10 if ctrl == "resilient_cloud" else 8,
                        markerfacecolor=COLORS[ctrl] if filled else "white",
                        markeredgecolor=COLORS[ctrl], markeredgewidth=1.6, capsize=3, elinewidth=1.0,
                        label=label, zorder=3)
    ax.set_xlabel("Hard Brakes per Run (lower is better)")
    ax.set_ylabel("Throughput (veh/hr, higher is better)")
    ax.set_title("Throughput vs hard brakes, cut-ins ON\n(filled markers = 5% AV, open markers = 10% AV)",
                 fontsize=10.5)
    ax.grid(True, alpha=0.25)
    ax.legend(frameon=False, fontsize=8.5, loc="lower left")
    ax.margins(x=0.12, y=0.12)

    fig.suptitle(
        "Phase 3: Sensitivity to Cut-In Threshold and Cloud Latency (5% AV, cut-ins ON), "
        f"and the Throughput / Hard-Brake Tradeoff ({_n_seeds(df)} paired seeds, mean \u00b1 95% CI)",
        fontsize=12.5, fontweight="bold", y=0.985,
    )
    fig.subplots_adjust(left=0.05, right=0.985, top=0.90, bottom=0.08, hspace=0.36, wspace=0.24)
    fig.savefig(out_path)
    plt.close(fig)


def make_all_plots(results_dir: Path = RESULTS_DIR, figures_dir: Path = FIGURES_DIR) -> list[Path]:
    df = pd.read_csv(results_dir / "phase3_benchmarks.csv")
    figures_dir.mkdir(parents=True, exist_ok=True)
    p1 = figures_dir / "phase3_resilience_comparison.png"
    p2 = figures_dir / "phase3_sensitivity_and_tradeoff.png"
    plot_resilience_comparison(df, p1)
    plot_sensitivity_and_tradeoff(df, p2)
    print(f"Saved {p1}")
    print(f"Saved {p2}")
    return [p1, p2]


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate Phase 3 figures from benchmark results.")
    parser.add_argument("--results", type=Path, default=RESULTS_DIR)
    parser.add_argument("--figures", type=Path, default=FIGURES_DIR)
    args = parser.parse_args()
    make_all_plots(args.results, args.figures)


if __name__ == "__main__":
    main()
