"""Phase 5 Milestone 3D: Fixed Resilient Cloud, Cloud Look-Ahead robustness sweep,
and low-merge free-flow trade-off diagnosis.

Reproduces Parts 1, 2, and 3 in one command:
    python phase5_trajectories/bottleneck_robustness.py

Outputs:
    results/phase5/bottleneck_robustness.json
    results/phase5/bottleneck_robustness.csv
    results/phase5/bottleneck_robustness.png
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase2_sim.controllers import ControllerConfig  # noqa: E402
from phase2_sim.highway_env import load_calibrated_driver_bank  # noqa: E402
from phase3_resilient.controllers import ResilientConfig  # noqa: E402
from phase5_trajectories.open_road_bottleneck import (  # noqa: E402
    CONDITIONS as BASE_CONDITIONS,
    MAINLINE_INFLOW_VEH_H,
    MERGE_RATES,
    RESULTS_JSON as PR24_JSON,
    SEEDS,
    BottleneckConfig,
    simulate_bottleneck,
)
from phase5_trajectories.wave_validation import summarize_ci  # noqa: E402

RESULTS_DIR = REPO_ROOT / "results" / "phase5"
OUT_JSON = RESULTS_DIR / "bottleneck_robustness.json"
OUT_CSV = RESULTS_DIR / "bottleneck_robustness.csv"
OUT_FIG = RESULTS_DIR / "bottleneck_robustness.png"

SUMMARY_METRICS = (
    "throughput_veh_h",
    "travel_time_s",
    "mean_speed_kmh",
    "speed_std_kmh",
    "peak_upstream_drop_kmh",
    "wave_amp_growth_kmh",
    "hard_brake_events",
    "hard_brake_events_shield",
    "hard_brake_events_non_shield",
    "collisions",
    "min_gap_m",
    "cloud_window_hit_fraction",
    "cloud_updates_dropped_fraction",
    "resilient_cutin_detections",
    "resilient_ignored_merge_events",
    "shield_override_rate_per_car_min",
    "shield_override_rate_human_per_car_min",
    "shield_override_rate_av_per_car_min",
    "mean_active_cars",
    "mean_active_avs",
    "ramp_merged_scored",
    "max_main_queue",
)

PENETRATION_SWEEP = (0.01, 0.02, 0.05, 0.10, 0.15, 0.20)
DELAY_SWEEP_S = (0.0, 2.0, 5.0, 10.0)
DROP_SWEEP_RATES = (0.0, 0.10, 0.30)
WINDOW_SWEEP_M = (
    ("100_400m", 100.0, 400.0),
    ("250_550m", 250.0, 550.0),
    ("500_1000m", 500.0, 1000.0),
)


def _init_worker() -> None:
    load_calibrated_driver_bank()


def _run_job(job: Dict[str, Any]) -> Dict[str, Any]:
    cfg = BottleneckConfig(ramp_inflow_veh_h=job["ramp_inflow_veh_h"])
    ctrl_cfg = ControllerConfig(
        cloud_lookahead_min_m=job["window_min_m"],
        cloud_lookahead_max_m=job["window_max_m"],
    )
    res_cfg = None
    if job["controller"] == "resilient_cloud":
        res_cfg = ResilientConfig(
            alert_duration_s=10.0,
            merge_ignore_x_m=cfg.merge_x_m,
            merge_ignore_half_width_m=100.0,
        )
    res = simulate_bottleneck(
        cfg=cfg,
        seed=job["seed"],
        condition=job["condition"],
        penetration=job["penetration"],
        controller=job["controller"],
        tau_cloud_s=job["tau_cloud_s"],
        merge_rate_label=job["merge_rate"],
        ctrl_cfg=ctrl_cfg,
        resilient_cfg=res_cfg,
        cloud_drop_rate=job["cloud_drop_rate"],
        record_freeflow_diag=job["record_freeflow_diag"],
    )
    row = {
        "job_key": job["job_key"],
        "merge_rate": job["merge_rate"],
        "ramp_inflow_veh_h": job["ramp_inflow_veh_h"],
        "condition": job["condition"],
        "penetration": job["penetration"],
        "penetration_pct": int(round(job["penetration"] * 100)),
        "controller": job["controller"],
        "tau_cloud_s": job["tau_cloud_s"],
        "cloud_drop_rate": job["cloud_drop_rate"],
        "window_min_m": job["window_min_m"],
        "window_max_m": job["window_max_m"],
        "seed": job["seed"],
    }
    row.update(res.metrics)
    if res.freeflow_diag is not None:
        for k, v in res.freeflow_diag.items():
            row[f"ff_{k}"] = v
    return row


def _summarize_group(
    rows: List[Dict[str, Any]],
    human_by_seed: Optional[Dict[int, Dict[str, Any]]] = None,
    extra_keys: Tuple[str, ...] = (),
) -> Dict[str, Any]:
    rows_sorted = sorted(rows, key=lambda r: r["seed"])
    first = rows_sorted[0]
    metrics_out: Dict[str, Any] = {}
    paired_out: Dict[str, Any] = {}

    all_keys = list(SUMMARY_METRICS) + list(extra_keys)
    for k in all_keys:
        vals = [r[k] for r in rows_sorted if k in r and r[k] is not None and np.isfinite(r[k])]
        if vals:
            metrics_out[k] = summarize_ci(vals)
        if human_by_seed is not None and first["condition"] != "human":
            diffs = []
            for r in rows_sorted:
                h = human_by_seed.get(r["seed"])
                if (
                    h is not None
                    and k in r
                    and k in h
                    and r[k] is not None
                    and h[k] is not None
                    and np.isfinite(r[k])
                    and np.isfinite(h[k])
                ):
                    diffs.append(float(r[k]) - float(h[k]))
            if diffs:
                paired_out[k] = summarize_ci(diffs)

    out = {
        "job_key": first["job_key"],
        "merge_rate": first["merge_rate"],
        "ramp_inflow_veh_h": first["ramp_inflow_veh_h"],
        "condition": first["condition"],
        "penetration": first["penetration"],
        "penetration_pct": first["penetration_pct"],
        "controller": first["controller"],
        "tau_cloud_s": first["tau_cloud_s"],
        "cloud_drop_rate": first["cloud_drop_rate"],
        "window_min_m": first["window_min_m"],
        "window_max_m": first["window_max_m"],
        "n_seeds": len(rows_sorted),
        "metrics": metrics_out,
    }
    if paired_out:
        out["paired_vs_human"] = paired_out
    return out


def build_jobs(seeds: Tuple[int, ...]) -> List[Dict[str, Any]]:
    """Build deduplicated list of simulation jobs for Parts 1, 2, and 3."""
    specs: List[Dict[str, Any]] = []
    seen_keys = set()

    def add_spec(
        job_key: str,
        merge_rate: str,
        ramp_inflow: float,
        condition: str,
        penetration: float,
        controller: str,
        tau_cloud_s: Optional[float],
        cloud_drop_rate: float = 0.0,
        window_min_m: float = 250.0,
        window_max_m: float = 550.0,
        record_freeflow_diag: bool = False,
    ) -> None:
        if job_key in seen_keys:
            return
        seen_keys.add(job_key)
        specs.append(
            {
                "job_key": job_key,
                "merge_rate": merge_rate,
                "ramp_inflow_veh_h": ramp_inflow,
                "condition": condition,
                "penetration": penetration,
                "controller": controller,
                "tau_cloud_s": tau_cloud_s,
                "cloud_drop_rate": cloud_drop_rate,
                "window_min_m": window_min_m,
                "window_max_m": window_max_m,
                "record_freeflow_diag": record_freeflow_diag,
            }
        )

    # Part 1: Full 3C-EXT grid (low/medium/high x 0/5/10% AV) with fixed Resilient Cloud
    for mr_label, ramp_q in MERGE_RATES:
        for cond, pen, ctrl, tau in BASE_CONDITIONS:
            pen_pct = int(round(pen * 100))
            jk = f"grid_{mr_label}_{cond}_{pen_pct}pct"
            ff = (mr_label == "low") and (cond in ("human", "cloud_lookahead_tau2", "follower_stopper"))
            add_spec(jk, mr_label, ramp_q, cond, pen, ctrl, tau, record_freeflow_diag=ff)

    # Part 2: Robustness sweeps at high merge rate (480 veh/h)
    high_q = 480.0
    # 2a. AV penetration sweep (1, 2, 5, 10, 15, 20%) at tau=2s, 250-550m
    for pen in PENETRATION_SWEEP:
        pen_pct = int(round(pen * 100))
        if pen_pct in (5, 10):
            continue  # already covered by grid_high_cloud_lookahead_tau2_{5,10}pct
        add_spec(
            f"pen_high_cloud_tau2_{pen_pct}pct",
            "high",
            high_q,
            f"cloud_lookahead_tau2_pen{pen_pct}",
            pen,
            "cloud_lookahead",
            2.0,
        )

    # 2b. Cloud delay sweep (0, 2, 5, 10 s) at 10% AV, 250-550m
    for tau in DELAY_SWEEP_S:
        if tau in (0.0, 2.0):
            continue  # already covered by grid_high_cloud_lookahead_tau{0,2}_10pct
        add_spec(
            f"delay_high_cloud_tau{int(tau)}_10pct",
            "high",
            high_q,
            f"cloud_lookahead_tau{int(tau)}",
            0.10,
            "cloud_lookahead",
            tau,
        )

    # 2c. Dropped cloud updates (10%, 30%) at tau=2s, 10% AV, 250-550m
    for dr in DROP_SWEEP_RATES:
        if dr == 0.0:
            continue
        dr_pct = int(round(dr * 100))
        add_spec(
            f"drop_high_cloud_tau2_drop{dr_pct}_10pct",
            "high",
            high_q,
            f"cloud_lookahead_tau2_drop{dr_pct}",
            0.10,
            "cloud_lookahead",
            2.0,
            cloud_drop_rate=dr,
        )

    # 2d. Look-ahead window sweep (100-400, 250-550, 500-1000 m) at tau=2s, 10% AV
    for wlabel, wmin, wmax in WINDOW_SWEEP_M:
        if wlabel == "250_550m":
            continue  # already covered by grid_high_cloud_lookahead_tau2_10pct
        add_spec(
            f"win_high_cloud_tau2_{wlabel}_10pct",
            "high",
            high_q,
            f"cloud_lookahead_tau2_{wlabel}",
            0.10,
            "cloud_lookahead",
            2.0,
            window_min_m=wmin,
            window_max_m=wmax,
        )

    jobs: List[Dict[str, Any]] = []
    for sp in specs:
        for s in seeds:
            j = dict(sp)
            j["seed"] = s
            jobs.append(j)
    return jobs


def plot_robustness(payload: Dict[str, Any], out_path: Path) -> None:
    """Create a clean 2x2 figure for Part 1 (Fixed Resilient) and Part 2 (Robustness)."""
    plt.rcParams.update(
        {
            "font.size": 9.5,
            "axes.titlesize": 10.5,
            "axes.labelsize": 9.5,
            "legend.fontsize": 8.0,
            "axes.spines.top": False,
            "axes.spines.right": False,
        }
    )
    fig, axes = plt.subplots(2, 2, figsize=(13.0, 9.2), dpi=180)

    # --- Panel A: Fixed Resilient Cloud vs Legacy Resilient vs Cloud Look-Ahead (10% AV)
    ax = axes[0, 0]
    mr_labels = ["low", "medium", "high"]
    mr_titles = ["Low (120)", "Medium (300)", "High (480)"]
    x_pos = np.arange(len(mr_labels))
    w = 0.20

    def get_grid(mr: str, cond: str, pen: int) -> Tuple[float, float]:
        for r in payload["part1_fixed_resilient_grid"][mr]:
            if r["condition"] == cond and r["penetration_pct"] == pen:
                m = r["metrics"]["throughput_veh_h"]
                return m["mean"], m["ci95_half"]
        return float("nan"), 0.0

    def get_pr24_resilient(mr: str, pen: int) -> Tuple[float, float]:
        for r in payload["part1_pr24_legacy_resilient"].get(mr, []):
            if r["penetration_pct"] == pen:
                m = r["metrics"]["throughput_veh_h"]
                return m["mean"], m["ci95_half"]
        return float("nan"), 0.0

    series_a = [
        ("All-Human (0%)", [get_grid(m, "human", 0) for m in mr_labels], "#64748b"),
        ("Legacy Resilient (PR #24, 10%)", [get_pr24_resilient(m, 10) for m in mr_labels], "#dc2626"),
        ("Cloud Look-Ahead tau=2s (10%)", [get_grid(m, "cloud_lookahead_tau2", 10) for m in mr_labels], "#2563eb"),
        ("Fixed Resilient tau=2s (10%)", [get_grid(m, "resilient_cloud_tau2", 10) for m in mr_labels], "#16a34a"),
    ]
    for idx, (label, vals, color) in enumerate(series_a):
        means = [v[0] for v in vals]
        cis = [v[1] for v in vals]
        ax.bar(
            x_pos + (idx - 1.5) * w,
            means,
            width=w,
            yerr=cis,
            capsize=3,
            color=color,
            alpha=0.9,
            label=label,
        )
    ax.set_xticks(x_pos)
    ax.set_xticklabels(mr_titles)
    ax.set_xlabel("On-ramp merge rate (veh/h)")
    ax.set_ylabel("Throughput past merge (veh/h)")
    ax.set_title("A. Fixed Resilient Cloud (Merge-Aware + 10 s Expiry)")
    ax.set_ylim(1150, 2050)
    ax.grid(axis="y", alpha=0.25)
    ax.legend(loc="lower left", frameon=True)

    # --- Panel B: AV Penetration Sweep (High merge rate)
    ax = axes[0, 1]
    pen_rows = payload["part2_robustness_high"]["penetration_sweep"]
    pens = [r["penetration_pct"] for r in pen_rows]
    means = [r["metrics"]["throughput_veh_h"]["mean"] for r in pen_rows]
    cis = [r["metrics"]["throughput_veh_h"]["ci95_half"] for r in pen_rows]
    human_mean = means[0]
    ax.axhline(human_mean, color="#64748b", linestyle="--", linewidth=1.2, label="All-Human baseline")
    ax.errorbar(pens, means, yerr=cis, fmt="-o", color="#2563eb", linewidth=2.0, capsize=4, markersize=6)
    for r in pen_rows:
        if r["penetration_pct"] == 0:
            continue
        pd_th = r["paired_vs_human"]["throughput_veh_h"]
        sig = (pd_th["mean"] - pd_th["ci95_half"]) > 0.0
        tag = f"{pd_th['mean']:+.0f}*" if sig else f"{pd_th['mean']:+.0f}"
        ax.annotate(
            tag,
            (r["penetration_pct"], r["metrics"]["throughput_veh_h"]["mean"] + r["metrics"]["throughput_veh_h"]["ci95_half"] + 12),
            ha="center",
            fontsize=8.0,
            fontweight="bold" if sig else "normal",
            color="#1e40af" if sig else "#475569",
        )
    min_sig = payload["part2_robustness_high"]["smallest_significant_penetration_pct"]
    ax.set_xlabel("AV penetration (%)")
    ax.set_ylabel("Throughput past merge (veh/h)")
    ax.set_title(f"B. Penetration Sweep (High Merge; smallest sig. = {min_sig}%*)")
    ax.set_xticks(pens)
    ax.set_ylim(1380, max(means) + 120)
    ax.grid(alpha=0.25)
    ax.legend(loc="lower right", frameon=True)

    # --- Panel C: Cloud Delay & Dropped Updates (High merge, 10% AV)
    ax = axes[1, 0]
    delay_rows = payload["part2_robustness_high"]["delay_sweep"]
    drop_rows = [r for r in payload["part2_robustness_high"]["drop_rate_sweep"] if r["cloud_drop_rate"] > 0.0]
    c_rows = delay_rows + drop_rows
    c_labels = [f"tau={int(r['tau_cloud_s'])}s\n0% drop" for r in delay_rows] + [
        f"tau=2s\n{int(round(r['cloud_drop_rate']*100))}% drop" for r in drop_rows
    ]
    c_means = [r["metrics"]["throughput_veh_h"]["mean"] for r in c_rows]
    c_cis = [r["metrics"]["throughput_veh_h"]["ci95_half"] for r in c_rows]
    c_colors = ["#2563eb"] * len(delay_rows) + ["#d97706"] * len(drop_rows)
    cx = np.arange(len(c_rows))
    ax.axhline(human_mean, color="#64748b", linestyle="--", linewidth=1.2, label="All-Human baseline")
    ax.bar(cx, c_means, yerr=c_cis, capsize=4, color=c_colors, alpha=0.9, width=0.6)
    for i, r in enumerate(c_rows):
        pd_th = r["paired_vs_human"]["throughput_veh_h"]
        ax.text(
            i,
            c_means[i] + c_cis[i] + 10,
            f"{pd_th['mean']:+.0f}",
            ha="center",
            fontsize=8.2,
            fontweight="bold",
        )
    ax.set_xticks(cx)
    ax.set_xticklabels(c_labels)
    ax.set_ylabel("Throughput past merge (veh/h)")
    ax.set_title("C. Cloud Delay & Dropped Updates (High Merge, 10% AV)")
    ax.set_ylim(1350, max(c_means) + 120)
    ax.grid(axis="y", alpha=0.25)
    ax.legend(loc="lower right", frameon=True)

    # --- Panel D: Look-Ahead Window Sweep (High merge, 10% AV, tau=2s)
    ax = axes[1, 1]
    win_rows = payload["part2_robustness_high"]["window_sweep"]
    w_labels = [
        f"{int(r['window_min_m'])}-{int(r['window_max_m'])} m\n(fill {r['metrics']['cloud_window_hit_fraction']['mean']*100:.1f}%)"
        for r in win_rows
    ]
    w_means = [r["metrics"]["throughput_veh_h"]["mean"] for r in win_rows]
    w_cis = [r["metrics"]["throughput_veh_h"]["ci95_half"] for r in win_rows]
    wx = np.arange(len(win_rows))
    ax.axhline(human_mean, color="#64748b", linestyle="--", linewidth=1.2, label="All-Human baseline")
    ax.bar(wx, w_means, yerr=w_cis, capsize=4, color=["#0ea5e9", "#2563eb", "#7c3aed"], alpha=0.9, width=0.52)
    for i, r in enumerate(win_rows):
        pd_th = r["paired_vs_human"]["throughput_veh_h"]
        ax.text(
            i,
            w_means[i] + w_cis[i] + 10,
            f"{pd_th['mean']:+.0f} +/- {pd_th['ci95_half']:.0f}",
            ha="center",
            fontsize=8.2,
            fontweight="bold",
        )
    ax.set_xticks(wx)
    ax.set_xticklabels(w_labels)
    ax.set_ylabel("Throughput past merge (veh/h)")
    ax.set_title("D. Look-Ahead Window Sweep (High Merge, 10% AV, tau=2s)")
    ax.set_ylim(1350, max(w_means) + 120)
    ax.grid(axis="y", alpha=0.25)
    ax.legend(loc="lower right", frameon=True)

    fig.suptitle(
        "5 km Open-Road Bottleneck: Fixed Resilient Cloud & Cloud Look-Ahead Robustness (30 Paired Seeds, 95% CIs)",
        fontsize=11.5,
        fontweight="bold",
    )
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=180)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Milestone 3D bottleneck robustness & fixed Resilient Cloud")
    parser.add_argument("--workers", type=int, default=max(1, min(8, (os.cpu_count() or 4))))
    parser.add_argument("--n-seeds", type=int, default=len(SEEDS))
    args = parser.parse_args()

    seeds = SEEDS[: args.n_seeds]
    jobs = build_jobs(seeds)
    t0 = time.perf_counter()
    print(f"Running {len(jobs)} bottleneck simulations across {args.workers} workers...", flush=True)

    raw_rows: List[Dict[str, Any]] = []
    with ProcessPoolExecutor(max_workers=args.workers, initializer=_init_worker) as pool:
        for i, row in enumerate(pool.map(_run_job, jobs, chunksize=2), 1):
            raw_rows.append(row)
            if i % 150 == 0 or i == len(jobs):
                print(f"  completed {i}/{len(jobs)} ({time.perf_counter() - t0:.1f}s)", flush=True)

    runtime_s = time.perf_counter() - t0
    by_key: Dict[str, List[Dict[str, Any]]] = {}
    for r in raw_rows:
        by_key.setdefault(r["job_key"], []).append(r)

    human_by_mr: Dict[str, Dict[int, Dict[str, Any]]] = {}
    for mr_label, _ in MERGE_RATES:
        human_by_mr[mr_label] = {r["seed"]: r for r in by_key[f"grid_{mr_label}_human_0pct"]}

    # Part 1: Full 3C-EXT grid with fixed Resilient Cloud
    part1_grid: Dict[str, List[Dict[str, Any]]] = {}
    for mr_label, _ in MERGE_RATES:
        mr_rows = []
        for cond, pen, _, _ in BASE_CONDITIONS:
            pen_pct = int(round(pen * 100))
            jk = f"grid_{mr_label}_{cond}_{pen_pct}pct"
            mr_rows.append(_summarize_group(by_key[jk], human_by_mr[mr_label]))
        part1_grid[mr_label] = mr_rows

    # Reference PR #24 legacy Resilient Cloud numbers
    pr24_legacy: Dict[str, List[Dict[str, Any]]] = {}
    if PR24_JSON.exists():
        pr24 = json.loads(PR24_JSON.read_text())
        for mr_label, _ in MERGE_RATES:
            pr24_legacy[mr_label] = [
                r for r in pr24["by_merge_rate"][mr_label] if r["condition"] == "resilient_cloud_tau2"
            ]

    # Paired difference: Fixed Resilient Cloud vs Cloud Look-Ahead (tau=2s)
    fixed_vs_cloud: Dict[str, Any] = {}
    for mr_label, _ in MERGE_RATES:
        fixed_vs_cloud[mr_label] = {}
        for pen_pct in (5, 10):
            res_by_s = {r["seed"]: r for r in by_key[f"grid_{mr_label}_resilient_cloud_tau2_{pen_pct}pct"]}
            cld_by_s = {r["seed"]: r for r in by_key[f"grid_{mr_label}_cloud_lookahead_tau2_{pen_pct}pct"]}
            diffs_th = [res_by_s[s]["throughput_veh_h"] - cld_by_s[s]["throughput_veh_h"] for s in seeds]
            diffs_tt = [res_by_s[s]["travel_time_s"] - cld_by_s[s]["travel_time_s"] for s in seeds]
            fixed_vs_cloud[mr_label][f"{pen_pct}pct"] = {
                "throughput_veh_h_diff": summarize_ci(diffs_th),
                "travel_time_s_diff": summarize_ci(diffs_tt),
                "exact_match": bool(max(abs(d) for d in diffs_th) < 1e-9),
            }

    # Part 2: High merge rate robustness sweeps
    h_high = human_by_mr["high"]
    pen_sweep_rows = [_summarize_group(by_key["grid_high_human_0pct"], h_high)]
    for pen in PENETRATION_SWEEP:
        pen_pct = int(round(pen * 100))
        jk = (
            f"grid_high_cloud_lookahead_tau2_{pen_pct}pct"
            if pen_pct in (5, 10)
            else f"pen_high_cloud_tau2_{pen_pct}pct"
        )
        pen_sweep_rows.append(_summarize_group(by_key[jk], h_high))

    smallest_sig = None
    for r in pen_sweep_rows:
        if r["penetration_pct"] == 0:
            continue
        pd_th = r["paired_vs_human"]["throughput_veh_h"]
        if (pd_th["mean"] - pd_th["ci95_half"]) > 0.0:
            smallest_sig = r["penetration_pct"]
            break

    delay_sweep_rows = []
    for tau in DELAY_SWEEP_S:
        jk = (
            f"grid_high_cloud_lookahead_tau{int(tau)}_10pct"
            if tau in (0.0, 2.0)
            else f"delay_high_cloud_tau{int(tau)}_10pct"
        )
        delay_sweep_rows.append(_summarize_group(by_key[jk], h_high))

    drop_sweep_rows = [_summarize_group(by_key["grid_high_cloud_lookahead_tau2_10pct"], h_high)]
    for dr in DROP_SWEEP_RATES:
        if dr == 0.0:
            continue
        dr_pct = int(round(dr * 100))
        drop_sweep_rows.append(_summarize_group(by_key[f"drop_high_cloud_tau2_drop{dr_pct}_10pct"], h_high))

    win_sweep_rows = []
    for wlabel, _, _ in WINDOW_SWEEP_M:
        jk = (
            "grid_high_cloud_lookahead_tau2_10pct"
            if wlabel == "250_550m"
            else f"win_high_cloud_tau2_{wlabel}_10pct"
        )
        win_sweep_rows.append(_summarize_group(by_key[jk], h_high))

    # Part 3: Low-merge free-flow trade-off diagnostics
    ff_keys = (
        "ff_av_mean_gap_m",
        "ff_human_mean_gap_m",
        "ff_av_mean_time_headway_s",
        "ff_human_mean_time_headway_s",
        "ff_av_mean_speed_kmh",
        "ff_human_mean_speed_kmh",
        "ff_av_mean_u_ema_kmh",
        "ff_av_mean_v_down_kmh",
        "ff_av_mean_u_eff_kmh",
        "ff_end_active_cars_0_3500m",
        "ff_total_main_entered",
        "ff_end_main_queue",
    )
    part3_low_diag = {
        "human_0pct": _summarize_group(by_key["grid_low_human_0pct"], human_by_mr["low"], extra_keys=ff_keys),
        "cloud_tau2_5pct": _summarize_group(
            by_key["grid_low_cloud_lookahead_tau2_5pct"], human_by_mr["low"], extra_keys=ff_keys
        ),
        "cloud_tau2_10pct": _summarize_group(
            by_key["grid_low_cloud_lookahead_tau2_10pct"], human_by_mr["low"], extra_keys=ff_keys
        ),
        "follower_stopper_10pct": _summarize_group(
            by_key["grid_low_follower_stopper_10pct"], human_by_mr["low"], extra_keys=ff_keys
        ),
    }

    total_collisions = int(sum(r["collisions"] for r in raw_rows))
    payload = {
        "schema_version": 1,
        "experiment": "phase5_milestone_3d_bottleneck_robustness",
        "config": {
            "mainline_inflow_veh_h": MAINLINE_INFLOW_VEH_H,
            "merge_rates": dict(MERGE_RATES),
            "seeds": list(seeds),
            "n_seeds": len(seeds),
            "resilient_fix": {
                "merge_ignore_x_m": 3000.0,
                "merge_ignore_half_width_m": 100.0,
                "alert_duration_s": 10.0,
            },
            "cloud_drop_rule": (
                "Deterministic per-seed RNG (seed*1000+4); at each 1.0 s cloud broadcast tick, "
                "each AV independently drops the update with probability cloud_drop_rate and holds "
                "its last received v_down (falling back to local u_ema if none received yet)."
            ),
        },
        "total_runs": len(raw_rows),
        "total_collisions": total_collisions,
        "runtime_s": round(runtime_s, 2),
        "part1_fixed_resilient_grid": part1_grid,
        "part1_pr24_legacy_resilient": pr24_legacy,
        "part1_fixed_resilient_vs_cloud_tau2": fixed_vs_cloud,
        "part2_robustness_high": {
            "smallest_significant_penetration_pct": smallest_sig,
            "penetration_sweep": pen_sweep_rows,
            "delay_sweep": delay_sweep_rows,
            "drop_rate_sweep": drop_sweep_rows,
            "window_sweep": win_sweep_rows,
        },
        "part3_low_merge_tradeoff_diag": part3_low_diag,
    }

    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    OUT_JSON.write_text(json.dumps(payload, indent=2))
    pd.DataFrame(raw_rows).to_csv(OUT_CSV, index=False)
    plot_robustness(payload, OUT_FIG)
    print(f"Saved {OUT_JSON}, {OUT_CSV}, {OUT_FIG} (total_collisions={total_collisions}, runtime={runtime_s:.1f}s)")


if __name__ == "__main__":
    main()
