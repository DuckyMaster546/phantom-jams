"""Milestone 5F-lite Part 1: 2-lane US-101-matched bottleneck robustness sweep.

Runs 30 paired seeds (42..71) on the realistic 2-lane MOBIL bottleneck
(1,650 veh/h/lane + 480 veh/h right-lane ramp, calibrated US-101 driver bank,
shared safety shield, 250-550 m Cloud Look-Ahead window):
  * All-Human baseline (0% AV)
  * Cloud Look-Ahead AV share sweep: 2%, 5%, 10%, 15%, 20% (tau = 2 s, 0% drop)
  * Cloud delay stress test: 10% AV with tau = 10 s (0% drop)
  * Packet-loss stress test: 10% AV with 30% dropped cloud updates (tau = 2 s)

Reproduce in one command:
    python phase5_trajectories/phase5f_2lane_robustness.py

Outputs (all under results/phase5f/):
    results/phase5f/bottleneck_2lane_robustness.json
    results/phase5f/bottleneck_2lane_robustness.csv
    results/phase5f/bottleneck_2lane_robustness.png
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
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

from bench_stats import mean_ci95, paired_diff_ci95  # noqa: E402
from phase2_sim.controllers import ControllerConfig  # noqa: E402
from phase2_sim.highway_env import load_calibrated_driver_bank  # noqa: E402
from phase5_trajectories.open_road_bottleneck_2lane import (  # noqa: E402
    Bottleneck2LaneConfig,
    simulate_bottleneck_2lane,
)

RESULTS_DIR = REPO_ROOT / "results" / "phase5f"
OUT_JSON = RESULTS_DIR / "bottleneck_2lane_robustness.json"
OUT_CSV = RESULTS_DIR / "bottleneck_2lane_robustness.csv"
OUT_FIG = RESULTS_DIR / "bottleneck_2lane_robustness.png"

SEEDS: Tuple[int, ...] = tuple(range(42, 72))  # 30 paired seeds
MAINLINE_PER_LANE_VPH = 1650.0
RAMP_VPH = 480.0

# (key, label, controller, penetration, tau_cloud_s, drop_rate, group)
CONDITIONS: Tuple[Tuple[str, str, str, float, Optional[float], float, str], ...] = (
    ("all_human", "All-Human (0%)", "human", 0.0, None, 0.0, "baseline"),
    ("cloud_2pct_t2", "Cloud 2% (tau=2s)", "cloud_lookahead", 0.02, 2.0, 0.0, "penetration"),
    ("cloud_5pct_t2", "Cloud 5% (tau=2s)", "cloud_lookahead", 0.05, 2.0, 0.0, "penetration"),
    ("cloud_10pct_t2", "Cloud 10% (tau=2s)", "cloud_lookahead", 0.10, 2.0, 0.0, "penetration"),
    ("cloud_15pct_t2", "Cloud 15% (tau=2s)", "cloud_lookahead", 0.15, 2.0, 0.0, "penetration"),
    ("cloud_20pct_t2", "Cloud 20% (tau=2s)", "cloud_lookahead", 0.20, 2.0, 0.0, "penetration"),
    ("cloud_10pct_t10", "Cloud 10% (tau=10s)", "cloud_lookahead", 0.10, 10.0, 0.0, "stress"),
    ("cloud_10pct_t2_drop30", "Cloud 10% (30% drop)", "cloud_lookahead", 0.10, 2.0, 0.30, "stress"),
)

METRICS: Tuple[str, ...] = (
    "throughput_veh_h",
    "throughput_per_lane_veh_h",
    "travel_time_s",
    "speed_std_kmh",
    "peak_upstream_drop_kmh",
    "hard_brake_events",
    "hard_brake_events_shield",
    "hard_brake_events_non_shield",
    "min_gap_m",
    "collisions",
    "cloud_window_hit_fraction",
    "cloud_updates_dropped_fraction",
)

_WORKER_BANK: Optional[np.ndarray] = None


def _init_worker() -> None:
    global _WORKER_BANK
    _WORKER_BANK = load_calibrated_driver_bank()


def _run_job(job: Tuple[str, str, str, float, Optional[float], float, str, int]) -> Dict[str, Any]:
    key, label, ctrl, pen, tau, drop_rate, group, seed = job
    bank = _WORKER_BANK if _WORKER_BANK is not None else load_calibrated_driver_bank()
    cfg = Bottleneck2LaneConfig(
        mainline_inflow_per_lane_veh_h=MAINLINE_PER_LANE_VPH,
        ramp_inflow_veh_h=RAMP_VPH,
    )
    res = simulate_bottleneck_2lane(
        cfg=cfg,
        seed=seed,
        condition=key,
        penetration=pen,
        controller=ctrl,
        tau_cloud_s=tau,
        bank=bank,
        ctrl_cfg=ControllerConfig(),
        cloud_drop_rate=drop_rate,
    )
    row: Dict[str, Any] = {
        "condition_key": key,
        "label": label,
        "group": group,
        "controller": ctrl,
        "penetration_pct": round(pen * 100.0, 1),
        "tau_cloud_s": float("nan") if tau is None else float(tau),
        "drop_rate": float(drop_rate),
        "seed": int(seed),
    }
    for m in METRICS:
        row[m] = float(res.metrics[m])
    return row


def summarize_condition(df: pd.DataFrame) -> Dict[str, Any]:
    out: Dict[str, Any] = {"n_seeds": int(len(df))}
    for m in METRICS:
        vals = df[m].to_numpy(dtype=float)
        finite = vals[np.isfinite(vals)]
        if len(finite) == 0:
            out[m] = {"mean": None, "std": None, "ci95": None, "ci95_low": None, "ci95_high": None}
            continue
        st = mean_ci95(finite)
        out[m] = {
            "mean": round(st["mean"], 3),
            "std": round(st["std"], 3),
            "ci95": round(st["ci95_half"], 3) if len(finite) > 1 else 0.0,
            "ci95_low": round(st["ci95_low"], 3),
            "ci95_high": round(st["ci95_high"], 3),
        }
    return out


def paired_vs_human(df_cond: pd.DataFrame, df_human: pd.DataFrame) -> Dict[str, Any]:
    out: Dict[str, Any] = {}
    for m in (
        "throughput_veh_h",
        "throughput_per_lane_veh_h",
        "travel_time_s",
        "speed_std_kmh",
        "peak_upstream_drop_kmh",
        "hard_brake_events",
        "hard_brake_events_non_shield",
    ):
        mc = {int(s): float(v) for s, v in zip(df_cond["seed"], df_cond[m])}
        mh = {int(s): float(v) for s, v in zip(df_human["seed"], df_human[m])}
        d = paired_diff_ci95(mc, mh)
        out[m] = {
            "mean_diff": round(d["mean_diff"], 3),
            "ci95": round(d["ci95_half"], 3),
            "ci95_low": round(d["ci95_low"], 3),
            "ci95_high": round(d["ci95_high"], 3),
            "significant_gt_0": bool(d["ci95_low"] > 0.0),
            "significant_lt_0": bool(d["ci95_high"] < 0.0),
        }
    return out


def find_smallest_significant_share(paired_summary: Dict[str, Any]) -> Optional[int]:
    for pct, key in (
        (2, "cloud_2pct_t2"),
        (5, "cloud_5pct_t2"),
        (10, "cloud_10pct_t2"),
        (15, "cloud_15pct_t2"),
        (20, "cloud_20pct_t2"),
    ):
        if key in paired_summary and paired_summary[key]["throughput_veh_h"]["significant_gt_0"]:
            return pct
    return None


def _make_figure(summary: Dict[str, Any], paired: Dict[str, Any], out_path: Path) -> None:
    fig, axes = plt.subplots(1, 2, figsize=(12.2, 4.8), dpi=180)

    # Panel A: AV penetration sweep (0, 2, 5, 10, 15, 20%)
    ax = axes[0]
    pen_keys = [
        (0, "all_human"),
        (2, "cloud_2pct_t2"),
        (5, "cloud_5pct_t2"),
        (10, "cloud_10pct_t2"),
        (15, "cloud_15pct_t2"),
        (20, "cloud_20pct_t2"),
    ]
    xs = [p for p, _ in pen_keys]
    ys = [summary[k]["throughput_veh_h"]["mean"] for _, k in pen_keys]
    es = [summary[k]["throughput_veh_h"]["ci95"] for _, k in pen_keys]
    h_mean = summary["all_human"]["throughput_veh_h"]["mean"]
    ax.axhline(h_mean, color="#666666", linestyle="--", linewidth=1.1, label="All-Human baseline")
    ax.errorbar(
        xs, ys, yerr=es, fmt="-o", color="#1f77b4", capsize=4, linewidth=2.0, markersize=6,
        label="Cloud Look-Ahead (tau=2 s, 250-550 m)",
    )
    for p, k in pen_keys[1:]:
        if paired[k]["throughput_veh_h"]["significant_gt_0"]:
            y_val = summary[k]["throughput_veh_h"]["mean"]
            e_val = summary[k]["throughput_veh_h"]["ci95"]
            ax.annotate("*", (p, y_val + e_val + 6.0), ha="center", va="bottom", fontsize=13, color="#1f77b4", fontweight="bold")
    ax.set_xlabel("AV Penetration (%)")
    ax.set_ylabel("2-Lane Downstream Throughput (veh/h)")
    ax.set_title("A. AV Share Sweep on Realistic 2-Lane US-101 Road")
    ax.set_xticks(xs)
    y_lo = min(y - e for y, e in zip(ys, es))
    y_hi = max(y + e for y, e in zip(ys, es))
    ax.set_ylim(y_lo - 18.0, y_hi + 28.0)
    ax.grid(True, alpha=0.25)
    ax.legend(loc="lower right", fontsize=8.5)

    # Panel B: 10% AV Delay & Packet-Loss Stress Test
    ax2 = axes[1]
    stress_items = [
        ("All-Human\n(0% AV)", "all_human", "#7f7f7f"),
        ("Cloud 10%\ntau=2 s, 0% drop", "cloud_10pct_t2", "#1f77b4"),
        ("Cloud 10%\ntau=10 s, 0% drop", "cloud_10pct_t10", "#ff7f0e"),
        ("Cloud 10%\ntau=2 s, 30% drop", "cloud_10pct_t2_drop30", "#2ca02c"),
    ]
    labels = [it[0] for it in stress_items]
    vals = [summary[it[1]]["throughput_veh_h"]["mean"] for it in stress_items]
    errs = [summary[it[1]]["throughput_veh_h"]["ci95"] for it in stress_items]
    cols = [it[2] for it in stress_items]
    bars = ax2.bar(range(len(stress_items)), vals, yerr=errs, capsize=5, color=cols, alpha=0.88, edgecolor="#222222")
    ax2.axhline(h_mean, color="#666666", linestyle="--", linewidth=1.0)
    for idx, (lbl, k, _) in enumerate(stress_items):
        if k == "all_human":
            txt = f"{vals[idx]:.0f}"
        else:
            diff = paired[k]["throughput_veh_h"]["mean_diff"]
            sig = "*" if paired[k]["throughput_veh_h"]["significant_gt_0"] else "ns"
            txt = f"{vals[idx]:.0f}\n({diff:+.1f}, {sig})"
        ax2.text(idx, vals[idx] + errs[idx] + 8.0, txt, ha="center", va="bottom", fontsize=8.5)
    ax2.set_xticks(range(len(stress_items)))
    ax2.set_xticklabels(labels, fontsize=8.5)
    ax2.set_ylabel("2-Lane Downstream Throughput (veh/h)")
    ax2.set_title("B. 10% AV Delay & Dropped-Update Robustness")
    ax2.set_ylim(min(vals) - 120, max(vals) + 120)
    ax2.grid(True, axis="y", alpha=0.25)

    fig.suptitle(
        "Phase 5F: Realistic 2-Lane US-101 Bottleneck (1,650 veh/h/lane + 480 veh/h ramp, 30 paired seeds)",
        fontsize=11,
        fontweight="bold",
    )
    fig.tight_layout()
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Phase 5F-lite 2-lane bottleneck robustness sweep")
    parser.add_argument("--workers", type=int, default=min(8, os.cpu_count() or 4))
    args = parser.parse_args()

    t0 = time.time()
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    jobs = [(*cond, s) for cond in CONDITIONS for s in SEEDS]
    print(f"Running {len(jobs)} 2-lane bottleneck simulations on {args.workers} workers...", flush=True)
    with ProcessPoolExecutor(max_workers=args.workers, initializer=_init_worker) as pool:
        rows = list(pool.map(_run_job, jobs))

    df = pd.DataFrame(rows)
    df.to_csv(OUT_CSV, index=False)

    total_collisions = int(df["collisions"].sum())
    summary: Dict[str, Any] = {}
    paired: Dict[str, Any] = {}
    df_human = df[df["condition_key"] == "all_human"]
    for cond in CONDITIONS:
        key = cond[0]
        sub = df[df["condition_key"] == key]
        summary[key] = summarize_condition(sub)
        if key != "all_human":
            paired[key] = paired_vs_human(sub, df_human)

    smallest_sig = find_smallest_significant_share(paired)
    payload = {
        "config": {
            "mainline_inflow_per_lane_veh_h": MAINLINE_PER_LANE_VPH,
            "ramp_inflow_veh_h": RAMP_VPH,
            "n_seeds": len(SEEDS),
            "seeds": list(SEEDS),
            "lookahead_window_m": [250.0, 550.0],
            "driver_bank": "results/phase5/idm_calibrated.json",
        },
        "total_collisions": total_collisions,
        "smallest_significant_av_share_pct": smallest_sig,
        "summary": summary,
        "paired_vs_human": paired,
    }
    OUT_JSON.write_text(json.dumps(payload, indent=2) + "\n")
    _make_figure(summary, paired, OUT_FIG)

    elapsed = time.time() - t0
    print(f"Done in {elapsed:.1f}s | total_collisions={total_collisions} | smallest_sig_av_pct={smallest_sig}%", flush=True)
    for cond in CONDITIONS:
        k = cond[0]
        tp = summary[k]["throughput_veh_h"]
        pd_drop = summary[k]["peak_upstream_drop_kmh"]
        hb = summary[k]["hard_brake_events"]
        hb_ns = summary[k]["hard_brake_events_non_shield"]
        diff_str = ""
        if k in paired:
            p = paired[k]["throughput_veh_h"]
            sig = "SIG" if p["significant_gt_0"] else ("NEG" if p["significant_lt_0"] else "ns")
            diff_str = f" | diff={p['mean_diff']:+.1f} +/- {p['ci95']:.1f} ({sig})"
        print(
            f"  {k:22s}: tp={tp['mean']:.1f} +/- {tp['ci95']:.1f}{diff_str}"
            f" | peak_drop={pd_drop['mean']:.1f} +/- {pd_drop['ci95']:.1f} km/h"
            f" | hb={hb['mean']:.1f} (non-shield {hb_ns['mean']:.1f})"
        )


if __name__ == "__main__":
    main()
