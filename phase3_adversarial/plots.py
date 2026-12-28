"""Figures for the adversarial fake-alert stress test.

* adversarial_attack_defense.png - throughput and hard brakes vs number of
  attackers (0-5), undefended mean vs median vs consensus, for the spoof and
  brake-check attacks at 5% and 10% AV (Cloud Look-Ahead and Resilient Cloud).
* adversarial_spacetime.png - time-space diagrams for one seed: no attack,
  3 attackers undefended, 3 attackers with the consensus defense.

Usage: python phase3_adversarial/plots.py
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

HERE = Path(__file__).resolve().parent
if str(HERE.parent) not in sys.path:
    sys.path.insert(0, str(HERE.parent))

from bench_stats import mean_ci95  # noqa: E402

RESULTS_DIR = HERE / "results"
FIGURES_DIR = HERE / "figures"

AGG_LABELS = {"mean": "Undefended (mean)", "median": "Median", "consensus": "Consensus defense (k = 3)"}
AGG_COLORS = {"mean": "#d62728", "median": "#1f77b4", "consensus": "#2ca02c"}
AGG_MARKERS = {"mean": "o", "median": "s", "consensus": "D"}
CTRL_LABELS = {"cloud_lookahead": "Cloud Look-Ahead", "resilient_cloud": "Resilient Cloud"}


def _stats(df: pd.DataFrame, col: str) -> tuple[float, float]:
    st = mean_ci95(df[col].to_numpy())
    half = st["ci95_half"]
    return st["mean"], (half if np.isfinite(half) else 0.0)


def plot_attack_defense(df: pd.DataFrame, out_path: Path) -> None:
    from matplotlib.lines import Line2D

    cols = [("spoof", 5.0), ("spoof", 10.0), ("brake_check", 5.0)]
    rows = [("throughput_vph", "Throughput (veh/hr)"), ("hard_brake_events", "Hard brakes per run")]
    attack_names = {"spoof": "fake slowdown alerts", "brake_check": "fake alerts + brake-checks"}
    fig, axes = plt.subplots(2, 3, figsize=(15.0, 8.6), dpi=150)
    for j, (exp, pen) in enumerate(cols):
        sub_exp = df[(df["experiment"] == exp) & (df["penetration_pct"] == pen)]
        for i, (col, ylabel) in enumerate(rows):
            ax = axes[i, j]
            for ctrl, ls in (("cloud_lookahead", "-"), ("resilient_cloud", "--")):
                for agg in ("mean", "median", "consensus"):
                    xs, ms, hs = [], [], []
                    for na in sorted(sub_exp["n_attackers"].unique()):
                        sub = sub_exp[(sub_exp["controller"] == ctrl) & (sub_exp["aggregation"] == agg)
                                      & (sub_exp["n_attackers"] == na)]
                        if sub.empty:
                            continue
                        m, h = _stats(sub, col)
                        xs.append(na)
                        ms.append(m)
                        hs.append(h)
                    if not xs:
                        continue
                    ax.errorbar(xs, ms, yerr=hs, color=AGG_COLORS[agg], marker=AGG_MARKERS[agg], linestyle=ls,
                                linewidth=1.8, markersize=5.5, capsize=3,
                                markerfacecolor=AGG_COLORS[agg] if ctrl == "cloud_lookahead" else "white")
            ax.set_xlabel("Number of cars sending fake slowdown alerts")
            ax.set_ylabel(ylabel)
            ax.set_xticks([0, 1, 2, 3, 4, 5])
            ax.grid(True, alpha=0.25)
            if i == 0:
                ax.set_title(f"{pen:.0f}% AV, {attack_names[exp]}\n{ylabel.lower()}", fontsize=10.5)
            if col == "hard_brake_events":
                ax.set_ylim(bottom=-0.05 * max(ax.get_ylim()[1], 1.0))

    handles = [Line2D([], [], color=AGG_COLORS[a], marker=AGG_MARKERS[a], linewidth=1.8, label=AGG_LABELS[a])
               for a in ("mean", "median", "consensus")]
    handles += [Line2D([], [], color="#444444", linestyle="-", label="Cloud Look-Ahead (solid, filled markers)"),
                Line2D([], [], color="#444444", linestyle="--", marker="o", markerfacecolor="white",
                       label="Resilient Cloud (dashed, open markers)")]
    fig.legend(handles=handles, loc="lower center", ncol=5, frameon=False, fontsize=9)
    n_seeds = int(df["seed"].nunique())
    fig.suptitle(
        f"Adversarial stress test: fake slowdown alerts vs consensus defense ({n_seeds} paired seeds, mean ± 95% CI)",
        fontsize=12.5, fontweight="bold",
    )
    fig.tight_layout(rect=(0, 0.05, 1, 0.95))
    fig.savefig(out_path)
    plt.close(fig)


def _draw_segments(ax, ts, xs, cs, cmap, norm) -> None:
    from matplotlib.collections import LineCollection

    if len(ts) < 2:
        return
    pts = np.column_stack([ts, xs]).reshape(-1, 1, 2)
    segs = np.concatenate([pts[:-1], pts[1:]], axis=1)
    lc = LineCollection(segs, colors=cmap(norm(np.asarray(cs))), linewidths=1.1)
    ax.add_collection(lc)


def plot_spacetime(out_path: Path, seed: int = 42, n_attackers: int = 3, penetration: float = 0.05) -> None:
    from phase2_sim.highway_env import CorridorConfig
    from phase3_adversarial.corridor import AttackConfig, run_adversarial_corridor

    cases = [
        ("No attack, undefended", AttackConfig(n_attackers=0), "mean"),
        (f"{n_attackers} fake-alert cars, undefended", AttackConfig(n_attackers=n_attackers), "mean"),
        (f"{n_attackers} fake-alert cars, consensus defense", AttackConfig(n_attackers=n_attackers), "consensus"),
    ]
    fig, axes = plt.subplots(1, 3, figsize=(15.5, 5.2), dpi=150, sharey=True)
    norm = plt.Normalize(0, 60)
    cmap = plt.get_cmap("RdYlGn")
    for ax, (title, attack, agg) in zip(axes, cases):
        res = run_adversarial_corridor(
            CorridorConfig(seed=seed), "cloud_lookahead", penetration, 2.0, attack=attack,
            aggregation=agg, record_trajectories=True, record_stride=5,
        )
        t_hist, x_hist, v_hist = res.t_hist, res.x_hist, res.v_hist * 3.6
        n_cars = x_hist.shape[1]
        for car in range(n_cars):
            xs_t, xs_x, cs = [t_hist[0]], [x_hist[0, car]], []
            for k in range(1, len(t_hist)):
                if abs(x_hist[k, car] - x_hist[k - 1, car]) > 500.0:  # wrapped around the loop
                    _draw_segments(ax, xs_t, xs_x, cs, cmap, norm)
                    xs_t, xs_x, cs = [t_hist[k]], [x_hist[k, car]], []
                    continue
                xs_t.append(t_hist[k])
                xs_x.append(x_hist[k, car])
                cs.append(0.5 * (v_hist[k, car] + v_hist[k - 1, car]))
            _draw_segments(ax, xs_t, xs_x, cs, cmap, norm)
        ax.set_xlim(t_hist[0], t_hist[-1])
        ax.set_ylim(0, 2000)
        ax.set_title(f"{title}\nmean speed {res.metrics['mean_speed_kmh']:.1f} km/h, "
                     f"throughput {res.metrics['throughput_vph']:,.0f} veh/hr", fontsize=10)
        ax.set_xlabel("Time (s)")
        ax.axvline(120, color="black", linestyle=":", linewidth=0.8)
    sm = plt.cm.ScalarMappable(norm=norm, cmap=cmap)
    axes[0].set_ylabel("Position on loop (m)")
    fig.colorbar(sm, ax=axes, label="Speed (km/h)", fraction=0.025, pad=0.01)
    fig.suptitle(
        f"Cloud Look-Ahead at {penetration * 100:.0f}% AV, seed {seed} "
        "(dotted line: self-driving cars and any fake alerts switch on at 120 s)",
        fontsize=12, fontweight="bold",
    )
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def make_all_plots(results_dir: Path = RESULTS_DIR, figures_dir: Path = FIGURES_DIR) -> list[Path]:
    df = pd.read_csv(results_dir / "adversarial_benchmarks.csv")
    figures_dir.mkdir(parents=True, exist_ok=True)
    p1 = figures_dir / "adversarial_attack_defense.png"
    p2 = figures_dir / "adversarial_spacetime.png"
    plot_attack_defense(df, p1)
    plot_spacetime(p2)
    print(f"Saved {p1}")
    print(f"Saved {p2}")
    return [p1, p2]


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate adversarial stress-test figures.")
    parser.add_argument("--results", type=Path, default=RESULTS_DIR)
    parser.add_argument("--figures", type=Path, default=FIGURES_DIR)
    args = parser.parse_args()
    make_all_plots(args.results, args.figures)


if __name__ == "__main__":
    main()
