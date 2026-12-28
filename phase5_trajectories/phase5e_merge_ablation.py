"""Milestone 5E Part 2: Ablate merge-awareness on the 5 km High-merge bottleneck.

Tests Fixed Resilient Cloud (10% AV, tau_cloud = 2 s, 10 s temporary alert,
High merge = 480 veh/h, main-line = 1,750 veh/h, 30 paired seeds 42..71) under:
  * Exact merge map: x_merge = 3,000 m, ignore half-width = +/-100 m
  * Wrong merge positions (+/-100 m ignore zone): offsets -200, -100, -50, +50, +100, +200 m
  * Ignore zone widths (exact 3,000 m): +/-50 m and +/-200 m
  * No merge map at all: temporary 10 s alert only (merge_ignore_x_m = None)

Reproduce in one command:
    python phase5_trajectories/phase5e_merge_ablation.py

Outputs (all under results/phase5e/):
    results/phase5e/merge_awareness_ablation.json
    results/phase5e/merge_awareness_ablation.csv
    results/phase5e/merge_awareness_ablation.png
"""

from __future__ import annotations

import argparse
import json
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

from phase2_sim.highway_env import load_calibrated_driver_bank  # noqa: E402
from bench_stats import mean_ci95, paired_diff_ci95  # noqa: E402
from phase3_resilient.controllers import ResilientConfig  # noqa: E402
from phase5_trajectories.open_road_bottleneck import (  # noqa: E402
    MERGE_X_M,
    SEEDS,
    BottleneckConfig,
    simulate_bottleneck,
)

RESULTS_DIR = REPO_ROOT / "results" / "phase5e"
OUT_JSON = RESULTS_DIR / "merge_awareness_ablation.json"
OUT_CSV = RESULTS_DIR / "merge_awareness_ablation.csv"
OUT_FIG = RESULTS_DIR / "merge_awareness_ablation.png"

HIGH_RAMP_VEH_H = 480.0
AV_PEN = 0.10
TAU_CLOUD_S = 2.0
ALERT_DURATION_S = 10.0

# (label, category, controller, merge_ignore_x_m, merge_ignore_half_width_m, alert_duration_s)
ABLATION_CASES: Tuple[Tuple[str, str, str, Optional[float], float, Optional[float]], ...] = (
    ("human", "reference", "human", None, 0.0, None),
    ("cloud_lookahead", "reference", "cloud_lookahead", None, 0.0, None),
    ("exact_map_pm100", "baseline", "resilient_cloud", MERGE_X_M, 100.0, ALERT_DURATION_S),
    ("offset_m200", "position_error", "resilient_cloud", MERGE_X_M - 200.0, 100.0, ALERT_DURATION_S),
    ("offset_m100", "position_error", "resilient_cloud", MERGE_X_M - 100.0, 100.0, ALERT_DURATION_S),
    ("offset_m50", "position_error", "resilient_cloud", MERGE_X_M - 50.0, 100.0, ALERT_DURATION_S),
    ("offset_p50", "position_error", "resilient_cloud", MERGE_X_M + 50.0, 100.0, ALERT_DURATION_S),
    ("offset_p100", "position_error", "resilient_cloud", MERGE_X_M + 100.0, 100.0, ALERT_DURATION_S),
    ("offset_p200", "position_error", "resilient_cloud", MERGE_X_M + 200.0, 100.0, ALERT_DURATION_S),
    ("width_pm50", "ignore_width", "resilient_cloud", MERGE_X_M, 50.0, ALERT_DURATION_S),
    ("width_pm200", "ignore_width", "resilient_cloud", MERGE_X_M, 200.0, ALERT_DURATION_S),
    ("no_merge_map_temp10s", "no_map", "resilient_cloud", None, 0.0, ALERT_DURATION_S),
)


def _init_worker() -> None:
    load_calibrated_driver_bank()


def _run_job(job: Tuple[str, str, str, Optional[float], float, Optional[float], int]) -> Dict[str, Any]:
    label, category, ctrl, mx, hw, dur, seed = job
    cfg = BottleneckConfig(ramp_inflow_veh_h=HIGH_RAMP_VEH_H)
    r_cfg = (
        ResilientConfig(
            alert_duration_s=dur,
            merge_ignore_x_m=mx,
            merge_ignore_half_width_m=hw,
        )
        if ctrl == "resilient_cloud"
        else None
    )
    res = simulate_bottleneck(
        cfg=cfg,
        seed=seed,
        condition=label,
        penetration=0.0 if ctrl == "human" else AV_PEN,
        controller=ctrl,
        tau_cloud_s=None if ctrl == "human" else TAU_CLOUD_S,
        merge_rate_label="high",
        resilient_cfg=r_cfg,
    )
    m = res.metrics
    return {
        "case": label,
        "category": category,
        "controller": ctrl,
        "merge_ignore_x_m": mx,
        "merge_ignore_half_width_m": hw,
        "seed": seed,
        "throughput_veh_h": float(m["throughput_veh_h"]),
        "travel_time_s": float(m["travel_time_s"]),
        "speed_std_kmh": float(m["speed_std_kmh"]),
        "hard_brakes": float(m["hard_brake_events"]),
        "hard_brakes_non_shield": float(m["hard_brake_events_non_shield"]),
        "false_alerts": float(m["resilient_cutin_detections"]),
        "ignored_merge_events": float(m["resilient_ignored_merge_events"]),
        "min_gap_m": float(m["min_gap_m"]),
        "collisions": float(m["collisions"]),
    }


def _plot_ablation(summary: Dict[str, Any], out_path: Path) -> None:
    fig, axes = plt.subplots(1, 2, figsize=(13.2, 5.4))
    fig.patch.set_facecolor("white")

    order = [
        ("exact_map_pm100", "Exact (0 m, ±100 m)"),
        ("offset_m200", "Offset −200 m"),
        ("offset_m100", "Offset −100 m"),
        ("offset_m50", "Offset −50 m"),
        ("offset_p50", "Offset +50 m"),
        ("offset_p100", "Offset +100 m"),
        ("offset_p200", "Offset +200 m"),
        ("width_pm50", "Width ±50 m"),
        ("width_pm200", "Width ±200 m"),
        ("no_merge_map_temp10s", "No merge map (10 s)"),
    ]
    y = np.arange(len(order))
    aggs = summary["aggregates"]
    hu_mean = aggs["human"]["throughput_veh_h"]["mean"]
    cl_mean = aggs["cloud_lookahead"]["throughput_veh_h"]["mean"]

    # Panel A: Throughput
    ax = axes[0]
    tp_means = [aggs[k]["throughput_veh_h"]["mean"] for k, _ in order]
    tp_cis = [aggs[k]["throughput_veh_h"]["ci95"] for k, _ in order]
    bar_colors = [
        "#059669" if k == "exact_map_pm100"
        else ("#d97706" if k.startswith("width_") else ("#dc2626" if k == "no_merge_map_temp10s" else "#2563eb"))
        for k, _ in order
    ]
    ax.barh(y, tp_means, xerr=tp_cis, capsize=3, color=bar_colors, edgecolor="black", linewidth=0.5)
    ax.axvline(hu_mean, color="#6b7280", linestyle="--", linewidth=1.3, label=f"All-Human ({hu_mean:.0f} veh/h)")
    ax.axvline(cl_mean, color="#059669", linestyle=":", linewidth=1.3, label=f"Cloud Look-Ahead ({cl_mean:.0f} veh/h)")
    ax.set_yticks(y)
    ax.set_yticklabels([lbl for _, lbl in order], fontsize=8.8)
    ax.invert_yaxis()
    ax.set_xlabel("Throughput past 3.5 km detector (veh/h)")
    ax.set_title("A. High-Merge Throughput (10% AV, 30 seeds)", fontsize=10.5, fontweight="bold")
    ax.set_xlim(left=1350)
    ax.grid(axis="x", alpha=0.25)
    ax.legend(fontsize=8, loc="lower right")

    # Panel B: False alerts per run
    ax = axes[1]
    fa_means = [aggs[k]["false_alerts"]["mean"] for k, _ in order]
    fa_cis = [aggs[k]["false_alerts"]["ci95"] for k, _ in order]
    ax.barh(y, fa_means, xerr=fa_cis, capsize=3, color=bar_colors, edgecolor="black", linewidth=0.5)
    ax.set_yticks(y)
    ax.set_yticklabels(["" for _ in order])
    ax.invert_yaxis()
    ax.set_xlabel("False cut-in alerts / run")
    ax.set_title("B. False Alerts Triggered by Normal Merges", fontsize=10.5, fontweight="bold")
    ax.grid(axis="x", alpha=0.25)

    fig.suptitle(
        "Phase 5E Part 2: Merge-Awareness Ablation for Fixed Resilient Cloud (High Merge, 10% AV)",
        fontsize=12.0, fontweight="bold", y=0.98,
    )
    plt.tight_layout(rect=[0, 0, 1, 0.94])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=180)
    plt.close(fig)


def run_all(
    seeds: Tuple[int, ...] = SEEDS,
    workers: int = 0,
    out_dir: Path = RESULTS_DIR,
) -> Dict[str, Any]:
    t0 = time.time()
    out_dir.mkdir(parents=True, exist_ok=True)
    jobs = [(*case, seed) for case in ABLATION_CASES for seed in seeds]
    n_workers = workers if workers > 0 else None
    if workers == 1:
        rows = [_run_job(j) for j in jobs]
    else:
        with ProcessPoolExecutor(max_workers=n_workers, initializer=_init_worker) as pool:
            rows = list(pool.map(_run_job, jobs))
    df = pd.DataFrame(rows).sort_values(["case", "seed"]).reset_index(drop=True)
    assert int(df["collisions"].sum()) == 0, "Non-zero collisions in Part 2!"

    metrics = ("throughput_veh_h", "travel_time_s", "speed_std_kmh", "hard_brakes", "hard_brakes_non_shield", "false_alerts", "ignored_merge_events", "min_gap_m")
    aggs: Dict[str, Any] = {}
    for case_name, _, _, _, _, _ in ABLATION_CASES:
        g = df[df["case"] == case_name]
        rec: Dict[str, Any] = {"n_seeds": int(len(g))}
        for m in metrics:
            st = mean_ci95(g[m].to_numpy(dtype=float))
            rec[m] = {
                "mean": round(st["mean"], 3),
                "std": round(st["std"], 3),
                "ci95": round(st["ci95_half"], 3) if len(g) > 1 else 0.0,
                "ci95_low": round(st["ci95_low"], 3),
                "ci95_high": round(st["ci95_high"], 3),
            }
        aggs[case_name] = rec

    df_hu = df[df["case"] == "human"]
    df_ex = df[df["case"] == "exact_map_pm100"]
    paired_vs_human: Dict[str, Any] = {}
    paired_vs_exact: Dict[str, Any] = {}
    for case_name, _, _, _, _, _ in ABLATION_CASES:
        if case_name == "human":
            continue
        g = df[df["case"] == case_name]
        paired_vs_human[case_name] = {}
        paired_vs_exact[case_name] = {}
        for m in ("throughput_veh_h", "travel_time_s", "hard_brakes", "false_alerts"):
            mg = {int(s): float(v) for s, v in zip(g["seed"], g[m])}
            mh = {int(s): float(v) for s, v in zip(df_hu["seed"], df_hu[m])}
            me = {int(s): float(v) for s, v in zip(df_ex["seed"], df_ex[m])}
            dh = paired_diff_ci95(mg, mh)
            de = paired_diff_ci95(mg, me)
            paired_vs_human[case_name][m] = {
                "mean_diff": round(dh["mean_diff"], 3),
                "ci95": round(dh["ci95_half"], 3),
                "significant": bool(dh["ci95_low"] > 0.0 or dh["ci95_high"] < 0.0),
            }
            paired_vs_exact[case_name][m] = {
                "mean_diff": round(de["mean_diff"], 3),
                "ci95": round(de["ci95_half"], 3),
                "significant": bool(de["ci95_low"] > 0.0 or de["ci95_high"] < 0.0),
            }

    summary = {
        "milestone": "5E Part 2",
        "n_seeds": len(seeds),
        "seeds": list(seeds),
        "n_runs": int(len(df)),
        "total_collisions": 0,
        "elapsed_s": round(time.time() - t0, 2),
        "aggregates": aggs,
        "paired_vs_human": paired_vs_human,
        "paired_vs_exact_map": paired_vs_exact,
    }

    df.to_csv(out_dir / "merge_awareness_ablation.csv", index=False)
    (out_dir / "merge_awareness_ablation.json").write_text(json.dumps(summary, indent=2))
    _plot_ablation(summary, out_dir / "merge_awareness_ablation.png")
    print(f"[Part 2] Completed {len(df)} runs in {summary['elapsed_s']:.1f}s (0 collisions).", flush=True)
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Phase 5E Part 2: Merge-awareness ablation")
    parser.add_argument("--workers", type=int, default=0)
    args = parser.parse_args()
    run_all(workers=args.workers)


if __name__ == "__main__":
    main()
