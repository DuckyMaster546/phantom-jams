"""Phase 2 benchmark runner: penetration sweep, cloud latency sweep, and cut-in stress test.

Runs three structured experiments on the heterogeneous IDM highway corridor:
  - Experiment A: AV penetration sweep (0%, 2%, 5%, 10%, 20%), with and without
    impatient-driver lane cut-ins, across 30 paired random seeds (seeds 42-71,
    mean +/- 95% Student-t CI). The same seeds are used for every controller,
    so paired differences between controllers are matched by seed.
  - Experiment B: Cloud latency sweep (tau_cloud = 0, 2, 5, 10, 20 s) at 5% AV
    penetration compared head-to-head against local-only FollowerStopper,
    local-only Bilateral control, and the Human baseline.
  - Experiment C: Paired cut-in stress test (no cut-ins vs. cut-ins > 28 m) at
    5% and 10% AV penetration.

Outputs compact summary CSVs and three publication-grade PNG figures to
`results/phase2_sim/` (or `--out`).
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import os
from pathlib import Path
import time
from typing import Dict, List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

import sys
REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from bench_stats import mean_ci95, paired_diff_ci95
from phase2_sim.highway_env import DRIVER_PARAM_MODES, CorridorConfig, SimResult, run_simulation

DEFAULT_OUT_DIR = Path(__file__).resolve().parent.parent / "results" / "phase2_sim"
DEFAULT_SEEDS = tuple(range(42, 72))  # 30 paired seeds
PAIRED_METRICS = ("throughput_vph", "mean_speed_kmh", "speed_std_kmh", "hard_brake_events", "cutin_events")
PENETRATION_RATES = (0.02, 0.05, 0.10, 0.20)
LATENCIES_S = (0.0, 2.0, 5.0, 10.0, 20.0)
AV_CONTROLLERS = ("follower_stopper", "bilateral", "cloud_lookahead")

CTRL_LABELS = {
    "human": "Human (IDM)",
    "follower_stopper": "FollowerStopper (local)",
    "bilateral": "Bilateral (local)",
    "cloud_lookahead": "Cloud Look-Ahead (2 s)",
}
CTRL_COLORS = {
    "human": "#555555",
    "follower_stopper": "#1f77b4",
    "bilateral": "#d62728",
    "cloud_lookahead": "#2ca02c",
}
CTRL_MARKERS = {
    "human": "x",
    "follower_stopper": "o",
    "bilateral": "s",
    "cloud_lookahead": "^",
}

METRIC_COLS = [
    "mean_speed_kmh",
    "speed_std_kmh",
    "throughput_vph",
    "hard_brake_events",
    "min_gap_m",
    "collisions",
    "rms_accel_mps2",
    "pos_power_w_per_kg",
    "cutin_events",
]


def _run_one_job(job: Tuple[str, float, float, bool, int, float, float, float, str]) -> Dict[str, object]:
    controller, pen, tau, cutins, seed, duration_s, activate_s, warmup_s, driver_params = job
    cfg = CorridorConfig(
        duration_s=duration_s,
        av_activate_s=activate_s,
        warmup_s=warmup_s,
        cutins_enabled=cutins,
        seed=seed,
        driver_params=driver_params,
    )
    res = run_simulation(
        cfg,
        controller=controller,
        penetration_rate=pen,
        tau_cloud_s=tau,
        record_trajectories=False,
    )
    row: Dict[str, object] = {
        "controller": controller,
        "penetration_pct": round(pen * 100.0, 1),
        "tau_cloud_s": tau,
        "cutins_enabled": cutins,
        "seed": seed,
    }
    row.update(res.metrics)
    return row


def _aggregate(df: pd.DataFrame, group_cols: List[str]) -> pd.DataFrame:
    """Per-group mean, std, and two-sided 95% Student-t CI half-width for each metric."""
    rows = []
    for keys, g in df.groupby(group_cols, sort=True):
        keys = keys if isinstance(keys, tuple) else (keys,)
        rec: Dict[str, object] = dict(zip(group_cols, keys))
        for col in METRIC_COLS:
            st = mean_ci95(g[col].to_numpy())
            rec[f"{col}_mean"] = st["mean"]
            rec[f"{col}_std"] = st["std"]
            rec[f"{col}_ci95"] = st["ci95_half"]
        rec["n_seeds"] = int(len(g))
        rows.append(rec)
    out = pd.DataFrame(rows)
    for col in out.columns:
        if col.endswith(("_mean", "_std", "_ci95")):
            out[col] = out[col].astype(float).round(3)
    return out


def _by_seed(df: pd.DataFrame, metric: str) -> Dict[int, float]:
    return {int(s): float(v) for s, v in zip(df["seed"], df[metric])}


def paired_comparisons(raw_df: pd.DataFrame) -> pd.DataFrame:
    """Paired (same-seed) differences: each AV controller minus the human baseline.

    The human baseline has no AVs, so cut-ins never trigger for it; the single
    human run per seed is the paired reference for both cut-in settings.
    """
    human = raw_df[raw_df["controller"] == "human"]
    rows = []
    av = raw_df[raw_df["controller"] != "human"]
    # Cloud latency variants other than the default 2 s are compared separately below.
    av_default = av[(av["controller"] != "cloud_lookahead") | (av["tau_cloud_s"] == 2.0)]
    groups = list(av_default.groupby(["controller", "penetration_pct", "cutins_enabled", "tau_cloud_s"]))
    lat = raw_df[(raw_df["controller"] == "cloud_lookahead") & (raw_df["penetration_pct"] == 5.0)
                 & (raw_df["cutins_enabled"] == False) & (raw_df["tau_cloud_s"] != 2.0)]  # noqa: E712
    groups += list(lat.groupby(["controller", "penetration_pct", "cutins_enabled", "tau_cloud_s"]))
    for (ctrl, pen, cutins, tau), g in groups:
        for metric in PAIRED_METRICS:
            d = paired_diff_ci95(_by_seed(g, metric), _by_seed(human, metric))
            rows.append({
                "controller": ctrl,
                "penetration_pct": pen,
                "cutins_enabled": cutins,
                "tau_cloud_s": tau,
                "reference": "human",
                "metric": metric,
                **{k: (round(v, 3) if isinstance(v, float) else v) for k, v in d.items()},
            })
    return pd.DataFrame(rows)


def plot_controller_comparison(pen_df: pd.DataFrame, out_path: Path) -> None:
    """2x2 plot: AV penetration sweep (0% to 20%, no cut-ins, mean +/- 95% CI)."""
    no_cut = pen_df[pen_df["cutins_enabled"] == False].copy()  # noqa: E712
    human_row = no_cut[no_cut["controller"] == "human"].iloc[0]

    fig, axes = plt.subplots(2, 2, figsize=(11.5, 8.0), dpi=160)
    panels = [
        ("speed_std_kmh", "Speed Std. Dev. (km/h)", "Lower = smoother flow"),
        ("throughput_vph", "Corridor Throughput (veh/hr)", "Higher = more capacity"),
        ("hard_brake_events", "Hard-Braking Events (a < -2.0 m/s²)", "Lower = safer, calmer"),
        ("pos_power_w_per_kg", "Accel. Energy Proxy: mean max(0, v·a) (W/kg)", "Lower = less fuel/energy"),
    ]

    for ax, (metric, ylabel, subtitle) in zip(axes.flat, panels):
        h_mean = float(human_row[f"{metric}_mean"])
        h_std = float(human_row[f"{metric}_ci95"])
        ax.axhline(h_mean, color=CTRL_COLORS["human"], linestyle="--", linewidth=1.4, label="Human baseline (0% AV)")
        ax.axhspan(h_mean - h_std, h_mean + h_std, color=CTRL_COLORS["human"], alpha=0.10)

        for ctrl in AV_CONTROLLERS:
            sub = no_cut[no_cut["controller"] == ctrl].sort_values("penetration_pct")
            x = np.concatenate([[0.0], sub["penetration_pct"].to_numpy()])
            y = np.concatenate([[h_mean], sub[f"{metric}_mean"].to_numpy()])
            yerr = np.concatenate([[h_std], sub[f"{metric}_ci95"].to_numpy()])

            ax.errorbar(
                x,
                y,
                yerr=yerr,
                label=CTRL_LABELS[ctrl],
                color=CTRL_COLORS[ctrl],
                marker=CTRL_MARKERS[ctrl],
                linewidth=2.0,
                markersize=6.5,
                capsize=3.5,
            )

        ax.set_xlabel("AV Penetration (%)")
        ax.set_ylabel(ylabel)
        ax.set_title(subtitle, fontsize=10.5, pad=6)
        ax.set_xticks([0, 2, 5, 10, 20])
        ax.grid(True, alpha=0.25)

    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", ncol=4, frameon=False, bbox_to_anchor=(0.5, 0.965), fontsize=9.5)
    fig.suptitle(
        f"Phase 2: AV Penetration Sweep on Heterogeneous 100-Car Corridor "
        f"(No Cut-Ins, {int(no_cut['n_seeds'].max())} Paired Seeds, Mean ± 95% CI)",
        fontsize=12.5,
        fontweight="bold",
        y=0.995,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def plot_latency_and_cutins(
    lat_df: pd.DataFrame,
    cut_df: pd.DataFrame,
    out_path: Path,
) -> None:
    """1x2 figure: (Left) Cloud latency sweep at 5% AV; (Right) Cut-in stress test."""
    fig, (ax_l, ax_r) = plt.subplots(1, 2, figsize=(12.2, 4.9), dpi=160)

    # --- Left panel: Cloud latency sweep ---
    cloud_sub = lat_df[lat_df["controller"] == "cloud_lookahead"].sort_values("tau_cloud_s")
    taus = cloud_sub["tau_cloud_s"].to_numpy()
    c_std = cloud_sub["speed_std_kmh_mean"].to_numpy()
    c_std_err = cloud_sub["speed_std_kmh_ci95"].to_numpy()

    ax_l.errorbar(
        taus,
        c_std,
        yerr=c_std_err,
        color=CTRL_COLORS["cloud_lookahead"],
        marker="^",
        linewidth=2.2,
        markersize=7,
        capsize=4,
        label="Cloud Look-Ahead (5% AV)",
    )
    for ref_ctrl, ls in [("follower_stopper", "-."), ("bilateral", ":"), ("human", "--")]:
        row = lat_df[lat_df["controller"] == ref_ctrl].iloc[0]
        val = float(row["speed_std_kmh_mean"])
        ax_l.axhline(
            val,
            color=CTRL_COLORS[ref_ctrl],
            linestyle=ls,
            linewidth=1.8,
            label=f"{CTRL_LABELS[ref_ctrl].replace(' (2 s)', '')} ({val:.1f} km/h)",
        )

    ax_l.set_xlabel("Cloud Telemetry Latency τ_cloud (s)")
    ax_l.set_ylabel("Speed Std. Dev. (km/h) — lower is smoother")
    ax_l.set_title(f"A. Cloud Latency Sensitivity (5% AV, No Cut-Ins, {int(lat_df['n_seeds'].max())} Seeds, Mean ± 95% CI)",
                   fontsize=11, fontweight="bold")
    ax_l.set_xticks(list(LATENCIES_S))
    ax_l.grid(True, alpha=0.25)
    ax_l.legend(loc="center right", fontsize=8.5, frameon=True, framealpha=0.9)

    # --- Right panel: Cut-in stress test at 5% and 10% AV ---
    sub5 = cut_df[(cut_df["penetration_pct"] == 5.0) & (cut_df["controller"].isin(AV_CONTROLLERS))]
    x = np.arange(len(AV_CONTROLLERS))
    width = 0.34

    no_vals, no_errs, yes_vals, yes_errs, cut_counts = [], [], [], [], []
    for ctrl in AV_CONTROLLERS:
        r_no = sub5[(sub5["controller"] == ctrl) & (sub5["cutins_enabled"] == False)].iloc[0]  # noqa: E712
        r_yes = sub5[(sub5["controller"] == ctrl) & (sub5["cutins_enabled"] == True)].iloc[0]  # noqa: E712
        no_vals.append(float(r_no["speed_std_kmh_mean"]))
        no_errs.append(float(r_no["speed_std_kmh_ci95"]))
        yes_vals.append(float(r_yes["speed_std_kmh_mean"]))
        yes_errs.append(float(r_yes["speed_std_kmh_ci95"]))
        cut_counts.append(float(r_yes["cutin_events_mean"]))

    bars_no = ax_r.bar(
        x - width / 2,
        no_vals,
        width,
        yerr=no_errs,
        capsize=3.5,
        color="#4c78a8",
        label="No Cut-Ins",
    )
    bars_yes = ax_r.bar(
        x + width / 2,
        yes_vals,
        width,
        yerr=yes_errs,
        capsize=3.5,
        color="#e45756",
        label="With Lane Cut-Ins (> 28 m gap)",
    )

    h_std = float(cut_df[cut_df["controller"] == "human"].iloc[0]["speed_std_kmh_mean"])
    ax_r.axhline(h_std, color=CTRL_COLORS["human"], linestyle="--", linewidth=1.4, label=f"Human baseline ({h_std:.1f} km/h)")

    for bar, err, cnt in zip(bars_yes, yes_errs, cut_counts):
        ax_r.text(
            bar.get_x() + bar.get_width() / 2,
            bar.get_height() + err + 0.7,
            f"{cnt:.0f} cuts",
            ha="center",
            va="bottom",
            fontsize=8.5,
            fontweight="bold",
            color="#a32626",
        )

    ax_r.set_xticks(x)
    ax_r.set_xticklabels(["FollowerStopper\n(local)", "Bilateral\n(local)", "Cloud Look-Ahead\n(τ = 2 s)"], fontsize=9.5)
    ax_r.set_ylabel("Speed Std. Dev. (km/h)")
    n_seeds_c = int(cut_df["n_seeds"].max())
    ax_r.set_title(f"B. Lane Cut-In Stress Test (5% AV, {n_seeds_c} Paired Seeds, Mean ± 95% CI)",
                   fontsize=11, fontweight="bold")
    ax_r.set_ylim(0, max(h_std, max(v + e for v, e in zip(yes_vals, yes_errs))) + 7.5)
    ax_r.grid(True, axis="y", alpha=0.25)
    ax_r.legend(loc="upper left", fontsize=8.5, frameon=True, framealpha=0.9)

    fig.tight_layout()
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def plot_spacetime_comparison(results: List[Tuple[str, SimResult]], out_path: Path) -> None:
    """2x2 time-space trajectory diagram comparing controllers at 5% AV (seed 42)."""
    fig, axes = plt.subplots(2, 2, figsize=(12.2, 8.2), dpi=160, sharex=True, sharey=True)
    cmap = plt.get_cmap("RdYlGn")

    for ax, (title, res) in zip(axes.flat, results):
        assert res.t_hist is not None and res.x_hist is not None and res.v_hist is not None
        t = res.t_hist
        x = res.x_hist
        v_kmh = res.v_hist * 3.6
        is_av = res.is_av_hist

        # Plot every 2nd human car for crisp readability, plus all AVs in bold dark blue
        n_cars = x.shape[1]
        t_grid = np.broadcast_to(t[:, None], x.shape)

        sc = ax.scatter(
            t_grid[:, ::2].ravel(),
            x[:, ::2].ravel(),
            c=v_kmh[:, ::2].ravel(),
            cmap=cmap,
            vmin=0.0,
            vmax=65.0,
            s=1.4,
            alpha=0.85,
            linewidths=0,
            rasterized=True,
        )

        if is_av is not None and np.any(is_av):
            av_t = t_grid[is_av]
            av_x = x[is_av]
            ax.scatter(av_t, av_x, color="#111111", s=2.2, alpha=0.65, linewidths=0, rasterized=True, label="AV trajectories")

        ax.axvline(120.0, color="black", linestyle="--", linewidth=1.1, alpha=0.75)
        m = res.metrics
        ax.set_title(
            f"{title}\nmean={m['mean_speed_kmh']:.1f} km/h | std={m['speed_std_kmh']:.1f} km/h | HB={m['hard_brake_events']:.0f}",
            fontsize=9.8,
            pad=5,
        )
        ax.set_xlim(60, t[-1])
        ax.set_ylim(0, 2000)

    axes[1, 0].set_xlabel("Time (s)  [dashed line: AVs activate at t = 120 s]")
    axes[1, 1].set_xlabel("Time (s)  [dashed line: AVs activate at t = 120 s]")
    axes[0, 0].set_ylabel("Position along corridor (m)")
    axes[1, 0].set_ylabel("Position along corridor (m)")

    cbar_ax = fig.add_axes((0.92, 0.14, 0.018, 0.72))
    cbar = fig.colorbar(sc, cax=cbar_ax)
    cbar.set_label("Vehicle Speed (km/h)")

    fig.suptitle(
        "Phase 2 Time-Space Diagrams (100 Cars on 2 km Corridor, 5% AVs, Seed 42)",
        fontsize=12.5,
        fontweight="bold",
        y=0.985,
    )
    fig.subplots_adjust(left=0.07, right=0.90, top=0.90, bottom=0.08, wspace=0.10, hspace=0.22)
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def run_all_experiments(
    out_dir: Path = DEFAULT_OUT_DIR,
    seeds: Tuple[int, ...] = DEFAULT_SEEDS,
    duration_s: float = 420.0,
    activate_s: float = 120.0,
    warmup_s: float = 200.0,
    workers: int = 0,
    driver_params: str = "default",
) -> Dict[str, pd.DataFrame]:
    """Execute Experiments A, B, C, save CSVs and PNGs, and return summary DataFrames."""
    out_dir.mkdir(parents=True, exist_ok=True)
    t0 = time.time()

    # Build deduplicated job list across Experiments A, B, and C
    jobs_set = set()
    # Human baseline (0% AV, no cut-ins)
    for seed in seeds:
        jobs_set.add(("human", 0.0, 0.0, False, seed, duration_s, activate_s, warmup_s, driver_params))

    # Experiment A & C: penetration sweep (with and without cut-ins)
    for ctrl in AV_CONTROLLERS:
        tau = 2.0 if ctrl == "cloud_lookahead" else 0.0
        for pen in PENETRATION_RATES:
            for cutins in (False, True):
                for seed in seeds:
                    jobs_set.add((ctrl, pen, tau, cutins, seed, duration_s, activate_s, warmup_s, driver_params))

    # Experiment B: cloud latency sweep at 5% AV, no cut-ins
    for tau in LATENCIES_S:
        for seed in seeds:
            jobs_set.add(("cloud_lookahead", 0.05, tau, False, seed, duration_s, activate_s, warmup_s, driver_params))

    jobs = sorted(jobs_set)
    n_workers = workers if workers > 0 else max(1, min(os.cpu_count() or 1, 8))
    if n_workers > 1 and len(jobs) > 4:
        with ProcessPoolExecutor(max_workers=n_workers) as pool:
            rows = list(pool.map(_run_one_job, jobs))
    else:
        rows = [_run_one_job(j) for j in jobs]

    raw_df = pd.DataFrame(rows)

    # Experiment A: Penetration sweep (human + AVs at default tau)
    exp_a_mask = (raw_df["controller"] == "human") | (
        (raw_df["controller"] != "cloud_lookahead") | (raw_df["tau_cloud_s"] == 2.0)
    )
    pen_df = _aggregate(
        raw_df[exp_a_mask],
        ["controller", "penetration_pct", "tau_cloud_s", "cutins_enabled"],
    )
    pen_df.to_csv(out_dir / "penetration_sweep.csv", index=False)

    # Experiment B: Cloud latency sweep at 5% AV (no cut-ins) + local & human baselines
    exp_b_mask = (raw_df["cutins_enabled"] == False) & (  # noqa: E712
        (raw_df["controller"] == "human")
        | ((raw_df["controller"].isin(["follower_stopper", "bilateral"])) & (raw_df["penetration_pct"] == 5.0))
        | ((raw_df["controller"] == "cloud_lookahead") & (raw_df["penetration_pct"] == 5.0))
    )
    lat_df = _aggregate(
        raw_df[exp_b_mask],
        ["controller", "penetration_pct", "tau_cloud_s"],
    )
    lat_df.to_csv(out_dir / "latency_sweep.csv", index=False)

    # Experiment C: Cut-in stress test (5% and 10% AV, no cut-ins vs. with cut-ins, + human)
    exp_c_mask = (raw_df["controller"] == "human") | (
        raw_df["penetration_pct"].isin([5.0, 10.0])
        & ((raw_df["controller"] != "cloud_lookahead") | (raw_df["tau_cloud_s"] == 2.0))
    )
    cut_df = _aggregate(
        raw_df[exp_c_mask],
        ["controller", "penetration_pct", "cutins_enabled"],
    )
    cut_df.to_csv(out_dir / "cutin_stress.csv", index=False)

    # Paired same-seed differences vs. the human baseline, with 95% CIs
    paired_df = paired_comparisons(raw_df)
    paired_df.to_csv(out_dir / "paired_vs_human.csv", index=False)

    # Generate spacetime trajectories for seed 42 at 5% AV
    st_cfg = CorridorConfig(
        duration_s=duration_s,
        av_activate_s=activate_s,
        warmup_s=warmup_s,
        cutins_enabled=False,
        seed=seeds[0],
        driver_params=driver_params,
    )
    st_results = [
        ("Human Baseline (0% AV)", run_simulation(st_cfg, "human", 0.0, 0.0, record_trajectories=True, record_stride=5)),
        ("Bilateral Control (5% AV, local)", run_simulation(st_cfg, "bilateral", 0.05, 0.0, record_trajectories=True, record_stride=5)),
        ("FollowerStopper (5% AV, local)", run_simulation(st_cfg, "follower_stopper", 0.05, 0.0, record_trajectories=True, record_stride=5)),
        ("Cloud Look-Ahead (5% AV, τ = 2 s)", run_simulation(st_cfg, "cloud_lookahead", 0.05, 2.0, record_trajectories=True, record_stride=5)),
    ]

    # Save plots
    plot_controller_comparison(pen_df, out_dir / "controller_comparison.png")
    plot_latency_and_cutins(lat_df, cut_df, out_dir / "latency_and_cutins.png")
    plot_spacetime_comparison(st_results, out_dir / "spacetime_comparison.png")

    elapsed = time.time() - t0
    human_wave = st_results[0][1].metrics.get("wave_speed_kmh", float("nan"))
    total_collisions = int(raw_df["collisions"].sum())
    print(f"Phase 2 benchmark complete in {elapsed:.1f}s ({len(jobs)} runs, {n_workers} workers).")
    print(f"Total collisions across all {len(jobs)} runs: {total_collisions}")
    print(f"Human baseline backward wave speed (seed {seeds[0]}): {human_wave:.2f} km/h")
    print(f"Saved CSVs and PNGs to: {out_dir}")

    return {"penetration": pen_df, "latency": lat_df, "cutin": cut_df, "paired": paired_df}


def main() -> None:
    parser = argparse.ArgumentParser(description="Run Phase 2 highway corridor benchmarks.")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT_DIR, help="Output directory for CSVs and PNGs.")
    parser.add_argument("--fast", action="store_true", help="Quick 2-seed smoke run for CI or fast verification.")
    parser.add_argument("--workers", type=int, default=0, help="Parallel worker processes (0 = auto).")
    parser.add_argument(
        "--driver-params",
        choices=DRIVER_PARAM_MODES,
        default="default",
        help="Human IDM parameter set: 'default' (hand-picked) or 'calibrated' (NGSIM US-101).",
    )
    args = parser.parse_args()

    if args.fast:
        run_all_experiments(
            out_dir=args.out,
            seeds=(42, 43),
            duration_s=280.0,
            activate_s=80.0,
            warmup_s=140.0,
            workers=args.workers,
            driver_params=args.driver_params,
        )
    else:
        run_all_experiments(out_dir=args.out, workers=args.workers, driver_params=args.driver_params)


if __name__ == "__main__":
    main()
