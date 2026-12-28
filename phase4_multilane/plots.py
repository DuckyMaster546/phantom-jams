"""Phase 4 figures from the multi-lane benchmark.

* phase4_multilane_comparison.png - throughput, hard brakes, and natural
  cut-in rate for human, Cloud Look-Ahead, and Resilient Cloud.
* phase4_lane_spacetime.png - lane-by-lane spacetime speeds for seed 42.
* phase4_lane_spacetime_seed46.png - the same view for seed 46, where
  Resilient Cloud at 10% AV has its worst lane-change churn.

Usage: python phase4_multilane/plots.py
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Optional

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
RESULTS_DIR = HERE / "results"
FIGURES_DIR = HERE / "figures"

SERIES = (
    ("human", 0.0, "Human\n(0% AV)"),
    ("cloud_lookahead", 5.0, "Cloud\nLook-Ahead\n5% AV"),
    ("resilient_cloud", 5.0, "Resilient\nCloud\n5% AV"),
    ("cloud_lookahead", 10.0, "Cloud\nLook-Ahead\n10% AV"),
    ("resilient_cloud", 10.0, "Resilient\nCloud\n10% AV"),
)
COLORS = {
    ("human", 0.0): "#555555",
    ("cloud_lookahead", 5.0): "#2ca02c",
    ("resilient_cloud", 5.0): "#9467bd",
    ("cloud_lookahead", 10.0): "#98df8a",
    ("resilient_cloud", 10.0): "#c5b0d5",
}


def _subset(df: pd.DataFrame, controller: str, pen: float) -> pd.DataFrame:
    return df[(df["controller"] == controller) & (df["penetration_pct"] == pen)]


def _mean_ci(values: np.ndarray) -> tuple[float, float]:
    import sys

    root = HERE.parent
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    from bench_stats import mean_ci95

    st = mean_ci95(values)
    half = st["ci95_half"]
    return float(st["mean"]), float(half if np.isfinite(half) else 0.0)


def plot_comparison(df: pd.DataFrame, out_path: Path) -> None:
    metrics = [
        ("throughput_vph", "Throughput (veh/hr)", "Higher = more vehicles past a point"),
        ("hard_brake_events", "Hard brakes per run (a < -2 m/s²)", "Lower = calmer traffic"),
        ("natural_cutin_rate_per_h", "Natural cut-ins per hour", "MOBIL moves in front of another car"),
    ]
    fig, axes = plt.subplots(1, 3, figsize=(13.2, 4.6), dpi=160)
    x = np.arange(len(SERIES))
    for ax, (col, ylabel, hint) in zip(axes, metrics):
        means = []
        errs = []
        colors = []
        for ctrl, pen, _label in SERIES:
            sub = _subset(df, ctrl, pen)
            mean, half = _mean_ci(sub[col].to_numpy())
            means.append(mean)
            errs.append(half)
            colors.append(COLORS[(ctrl, pen)])
        ax.bar(x, means, yerr=errs, color=colors, capsize=4, width=0.72, edgecolor="white", linewidth=0.6)
        # Show each seed so a wide CI driven by one or two runs is visible.
        for xi, (ctrl, pen, _label) in zip(x, SERIES):
            vals = _subset(df, ctrl, pen)[col].to_numpy(dtype=float)
            jitter = np.linspace(-0.16, 0.16, len(vals)) if len(vals) > 1 else np.zeros(len(vals))
            ax.scatter(xi + jitter, vals, s=14, color="#111111", zorder=3, linewidths=0)
        top = max(max(m + e for m, e in zip(means, errs)), max(float(_subset(df, c, p_)[col].max()) for c, p_, _l in SERIES))
        ax.set_ylim(0.0, top * 1.12 if top > 0 else 1.0)
        ax.set_xticks(x)
        ax.set_xticklabels([s[2] for s in SERIES], fontsize=8)
        ax.set_ylabel(ylabel)
        ax.set_title(hint, fontsize=9, color="#333333")
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
        ax.grid(axis="y", color="#dddddd", linewidth=0.7)
        ax.set_axisbelow(True)
    n = int(df["seed"].nunique())
    fig.suptitle(
        f"Phase 4 multi-lane benchmark with natural MOBIL lane changes ({n} paired seeds, mean ± 95% CI)",
        fontsize=11,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path)
    plt.close(fig)


def plot_spacetime(npz_path: Path, out_path: Path, seed: Optional[int] = None) -> None:
    data = np.load(npz_path)
    if seed is None:
        digits = "".join(ch for ch in npz_path.stem.split("seed")[-1] if ch.isdigit())
        seed = int(digits) if digits else None
    panels = (
        ("human", "Human (0% AV)"),
        ("cloud_lookahead_10", "Cloud Look-Ahead, 10% AV"),
        ("resilient_cloud_10", "Resilient Cloud, 10% AV"),
    )
    n_lanes = 3
    fig, axes = plt.subplots(n_lanes, len(panels), figsize=(12.6, 8.4), dpi=160, sharex=True, sharey=True)
    vmin, vmax = 0.0, 32.0
    mesh = None
    for j, (prefix, title) in enumerate(panels):
        t = data[f"{prefix}__t"]
        x = data[f"{prefix}__x"]
        v = data[f"{prefix}__v"]
        lane = data[f"{prefix}__lane"]
        for li in range(n_lanes):
            ax = axes[li, j]
            # Scatter each car at its recorded position, colored by speed.
            tt = np.repeat(t[:, None], x.shape[1], axis=1)
            mask = lane == li
            mesh = ax.scatter(
                tt[mask],
                x[mask] / 1000.0,
                c=v[mask],
                s=3.0,
                cmap="RdYlGn",
                vmin=vmin,
                vmax=vmax,
                linewidths=0,
                rasterized=True,
            )
            ax.set_xlim(float(t.min()), float(t.max()))
            ax.set_ylim(0.0, 2.0)
            if li == 0:
                ax.set_title(title, fontsize=10)
            if j == 0:
                ax.set_ylabel(f"Lane {li}\nposition (km)")
            if li == n_lanes - 1:
                ax.set_xlabel("Time (s)")
            ax.spines["top"].set_visible(False)
            ax.spines["right"].set_visible(False)
    seed_txt = f"seed {seed}" if seed is not None else "one seed"
    fig.suptitle(f"Lane-by-lane spacetime, {seed_txt} (color = speed, m/s)", fontsize=12)
    fig.tight_layout(rect=(0, 0, 0.92, 0.95))
    if mesh is not None:
        cax = fig.add_axes((0.935, 0.18, 0.015, 0.64))
        fig.colorbar(mesh, cax=cax, label="Speed (m/s)")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Draw Phase 4 multi-lane figures.")
    parser.add_argument("--results", type=Path, default=RESULTS_DIR)
    parser.add_argument("--figures", type=Path, default=FIGURES_DIR)
    args = parser.parse_args()
    df = pd.read_csv(args.results / "phase4_benchmarks.csv")
    plot_comparison(df, args.figures / "phase4_multilane_comparison.png")
    plot_spacetime(args.results / "phase4_spacetime_seed42.npz", args.figures / "phase4_lane_spacetime.png", seed=42)
    print(f"wrote {args.figures / 'phase4_multilane_comparison.png'}")
    print(f"wrote {args.figures / 'phase4_lane_spacetime.png'}")
    seed46 = args.results / "phase4_spacetime_seed46.npz"
    if seed46.exists():
        plot_spacetime(seed46, args.figures / "phase4_lane_spacetime_seed46.png", seed=46)
        print(f"wrote {args.figures / 'phase4_lane_spacetime_seed46.png'}")


if __name__ == "__main__":
    main()
