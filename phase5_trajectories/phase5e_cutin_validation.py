"""Milestone 5E Part 1: Test Fixed Resilient Cloud (temporary 10 s alert)
where cut-ins actually happen.

1a. Phase 3 1-lane cut-in ring (cut-ins ON, 5% and 10% AV, 30 paired seeds 42..71,
    tau_cloud = 2 s, default hand-set drivers matching Phase 3 apples-to-apples):
    Compares All-Human, Undefended Cloud Look-Ahead, Old Permanent-Latch Resilient
    Cloud (alert_duration_s=None), and Fixed Temporary-10s Resilient Cloud
    (alert_duration_s=10.0).

1b. Phase 4 3-lane MOBIL ring (5% and 10% AV, 10 paired seeds 42..51,
    tau_cloud = 2 s, default drivers matching Phase 4):
    Compares All-Human, Plain Cloud Look-Ahead, Old Permanent-Latch Resilient Cloud,
    and Fixed Temporary-10s Resilient Cloud. Reports throughput, hard brakes,
    natural cut-ins, alert detections, and weaving-churn seed counts.

Reproduce in one command:
    python phase5_trajectories/phase5e_cutin_validation.py

Outputs (all under results/phase5e/):
    results/phase5e/cutin_validation.json
    results/phase5e/cutin_validation_p3.csv
    results/phase5e/cutin_validation_p4.csv
    results/phase5e/cutin_ring_and_3lane.png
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

from bench_stats import mean_ci95, paired_diff_ci95  # noqa: E402
from phase3_resilient.controllers import ResilientCloudController, ResilientConfig  # noqa: E402
from phase3_resilient.corridor import CorridorConfig, run_corridor  # noqa: E402
from phase4_multilane.run_benchmarks import simulate_run as simulate_p4_run  # noqa: E402

RESULTS_DIR = REPO_ROOT / "results" / "phase5e"
OUT_JSON = RESULTS_DIR / "cutin_validation.json"
OUT_P3_CSV = RESULTS_DIR / "cutin_validation_p3.csv"
OUT_P4_CSV = RESULTS_DIR / "cutin_validation_p4.csv"
OUT_FIG = RESULTS_DIR / "cutin_ring_and_3lane.png"

P3_SEEDS: Tuple[int, ...] = tuple(range(42, 72))  # 30 paired seeds
P4_SEEDS: Tuple[int, ...] = tuple(range(42, 52))  # 10 paired seeds
PENETRATIONS: Tuple[float, ...] = (0.05, 0.10)
TAU_CLOUD_S = 2.0
ALERT_DURATION_S = 10.0

# Weaving-churn flag for Phase 4 3-lane ring:
# Normal Cloud Look-Ahead runs have 0-14 cut-ins and 0-10 hard brakes.
# Permanent-latch churn runs explode to 150-500+ cut-ins and 100-250+ hard brakes.
CHURN_HARD_BRAKE_THRESH = 50.0
CHURN_CUTIN_THRESH = 100.0

P3_CONTROLLERS = (
    "human",
    "cloud_lookahead",
    "resilient_cloud_old",
    "resilient_cloud_fixed",
)
P4_CONTROLLERS = (
    "human",
    "cloud_lookahead",
    "resilient_cloud_old",
    "resilient_cloud_fixed",
)


def _run_p3_job(job: Tuple[str, float, int]) -> Dict[str, Any]:
    label, pen, seed = job
    cfg = CorridorConfig(
        cutins_enabled=True,
        cutin_gap_threshold_m=28.0,
        seed=seed,
        driver_params="default",
    )
    if label == "human":
        ctrl_name = "human"
        av = None
        pen_eff = 0.0
    elif label == "cloud_lookahead":
        ctrl_name = "cloud_lookahead"
        av = None
        pen_eff = pen
    elif label == "resilient_cloud_old":
        ctrl_name = "resilient_cloud"
        av = ResilientCloudController(ResilientConfig(alert_duration_s=None))
        pen_eff = pen
    elif label == "resilient_cloud_fixed":
        ctrl_name = "resilient_cloud"
        av = ResilientCloudController(ResilientConfig(alert_duration_s=ALERT_DURATION_S))
        pen_eff = pen
    else:
        raise ValueError(f"Unknown P3 label {label!r}")

    res = run_corridor(
        cfg,
        controller=ctrl_name,
        penetration_rate=pen_eff,
        tau_cloud_s=TAU_CLOUD_S,
        av_controller=av,
    )
    return {
        "controller": label,
        "penetration_pct": 0.0 if label == "human" else round(pen * 100.0, 1),
        "seed": seed,
        "throughput_vph": float(res.metrics["throughput_vph"]),
        "mean_speed_kmh": float(res.metrics["mean_speed_kmh"]),
        "speed_std_kmh": float(res.metrics["speed_std_kmh"]),
        "hard_brake_events": float(res.metrics["hard_brake_events"]),
        "cutin_events": float(res.metrics["cutin_events"]),
        "cutin_detections": float(getattr(av, "cutin_detections", 0)),
        "min_gap_m": float(res.metrics["min_gap_m"]),
        "collisions": float(res.metrics["collisions"]),
    }


def _run_p4_job(job: Tuple[str, float, int]) -> Dict[str, Any]:
    label, pen, seed = job
    if label == "human":
        ctrl_name = "human"
        r_cfg = None
        pen_eff = 0.0
    elif label == "cloud_lookahead":
        ctrl_name = "cloud_lookahead"
        r_cfg = None
        pen_eff = pen
    elif label == "resilient_cloud_old":
        ctrl_name = "resilient_cloud"
        r_cfg = ResilientConfig(alert_duration_s=None)
        pen_eff = pen
    elif label == "resilient_cloud_fixed":
        ctrl_name = "resilient_cloud"
        r_cfg = ResilientConfig(alert_duration_s=ALERT_DURATION_S)
        pen_eff = pen
    else:
        raise ValueError(f"Unknown P4 label {label!r}")

    row, _ = simulate_p4_run(
        controller=ctrl_name,
        penetration_rate=pen_eff,
        seed=seed,
        driver_params="default",
        resilient_cfg=r_cfg,
    )
    hb = float(row["hard_brake_events"])
    ci = float(row["natural_cutins"])
    return {
        "controller": label,
        "penetration_pct": 0.0 if label == "human" else round(pen * 100.0, 1),
        "seed": seed,
        "throughput_vph": float(row["throughput_vph"]),
        "mean_speed_kmh": float(row["mean_speed_kmh"]),
        "speed_std_kmh": float(row["speed_std_kmh"]),
        "hard_brake_events": hb,
        "natural_cutins": ci,
        "natural_cutins_ahead_of_av": float(row["natural_cutins_ahead_of_av"]),
        "lane_changes": float(row["lane_changes"]),
        "cutin_detections": float(row["cutin_detections"]),
        "min_gap_m": float(row["min_gap_m"]),
        "collisions": float(row["collisions"]),
        "weaving_churn": int((hb >= CHURN_HARD_BRAKE_THRESH) or (ci >= CHURN_CUTIN_THRESH)),
    }


def _summarize_group(df: pd.DataFrame, metrics: Tuple[str, ...]) -> Dict[str, Any]:
    out: Dict[str, Any] = {"n_seeds": int(len(df))}
    for m in metrics:
        st = mean_ci95(df[m].to_numpy(dtype=float))
        out[m] = {
            "mean": round(st["mean"], 3),
            "std": round(st["std"], 3),
            "ci95": round(st["ci95_half"], 3) if len(df) > 1 else 0.0,
            "ci95_low": round(st["ci95_low"], 3),
            "ci95_high": round(st["ci95_high"], 3),
        }
    return out


def _paired(a: pd.DataFrame, b: pd.DataFrame, metrics: Tuple[str, ...]) -> Dict[str, Any]:
    out: Dict[str, Any] = {}
    for m in metrics:
        ma = {int(s): float(v) for s, v in zip(a["seed"], a[m])}
        mb = {int(s): float(v) for s, v in zip(b["seed"], b[m])}
        d = paired_diff_ci95(ma, mb)
        out[m] = {
            "mean_diff": round(d["mean_diff"], 3),
            "ci95": round(d["ci95_half"], 3),
            "ci95_low": round(d["ci95_low"], 3),
            "ci95_high": round(d["ci95_high"], 3),
            "significant": bool(d["ci95_low"] > 0.0 or d["ci95_high"] < 0.0),
        }
    return out


def _plot_figure(summary: Dict[str, Any], out_path: Path) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(12.5, 8.6))
    fig.patch.set_facecolor("white")

    colors = {
        "human": "#6b7280",
        "cloud_lookahead": "#2563eb",
        "resilient_cloud_old": "#dc2626",
        "resilient_cloud_fixed": "#059669",
    }
    labels = {
        "human": "All-Human",
        "cloud_lookahead": "Cloud Look-Ahead",
        "resilient_cloud_old": "Old Resilient (perm.)",
        "resilient_cloud_fixed": "Fixed Resilient (10 s)",
    }
    ctrls = ["human", "cloud_lookahead", "resilient_cloud_old", "resilient_cloud_fixed"]
    pens = ["5.0", "10.0"]
    x = np.arange(len(pens))
    width = 0.19

    # Panel A: Phase 3 Throughput
    ax = axes[0, 0]
    for i, c in enumerate(ctrls):
        means, cis = [], []
        for p in pens:
            key = "human_0.0" if c == "human" else f"{c}_{p}"
            st = summary["phase3_1lane_cutin_ring"]["aggregates"][key]["throughput_vph"]
            means.append(st["mean"])
            cis.append(st["ci95"])
        ax.bar(x + (i - 1.5) * width, means, width, yerr=cis, capsize=3,
               color=colors[c], label=labels[c], edgecolor="black", linewidth=0.5)
    ax.set_title("A. Phase 3 1-Lane Cut-In Ring: Throughput (30 seeds)", fontsize=10.5, fontweight="bold")
    ax.set_ylabel("Throughput (veh/h)")
    ax.set_xticks(x)
    ax.set_xticklabels(["5% AV", "10% AV"])
    ax.grid(axis="y", alpha=0.25)
    ax.legend(fontsize=8, loc="lower right")

    # Panel B: Phase 3 Hard Brakes
    ax = axes[0, 1]
    for i, c in enumerate(ctrls):
        means, cis = [], []
        for p in pens:
            key = "human_0.0" if c == "human" else f"{c}_{p}"
            st = summary["phase3_1lane_cutin_ring"]["aggregates"][key]["hard_brake_events"]
            means.append(st["mean"])
            cis.append(st["ci95"])
        ax.bar(x + (i - 1.5) * width, means, width, yerr=cis, capsize=3,
               color=colors[c], label=labels[c], edgecolor="black", linewidth=0.5)
    ax.set_title("B. Phase 3 1-Lane Cut-In Ring: Hard Brakes (30 seeds)", fontsize=10.5, fontweight="bold")
    ax.set_ylabel("Hard-brake events / run")
    ax.set_xticks(x)
    ax.set_xticklabels(["5% AV", "10% AV"])
    ax.grid(axis="y", alpha=0.25)

    # Panel C: Phase 4 3-Lane Throughput
    ax = axes[1, 0]
    n4 = summary["phase4_3lane_mobil_ring"]["n_seeds"]
    for i, c in enumerate(ctrls):
        means, cis = [], []
        for p in pens:
            key = "human_0.0" if c == "human" else f"{c}_{p}"
            st = summary["phase4_3lane_mobil_ring"]["aggregates"][key]["throughput_vph"]
            means.append(st["mean"])
            cis.append(st["ci95"])
        ax.bar(x + (i - 1.5) * width, means, width, yerr=cis, capsize=3,
               color=colors[c], label=labels[c], edgecolor="black", linewidth=0.5)
    ax.set_title(f"C. Phase 4 3-Lane MOBIL Ring: Throughput ({n4} seeds)", fontsize=10.5, fontweight="bold")
    ax.set_ylabel("Road throughput (veh/h)")
    ax.set_xticks(x)
    ax.set_xticklabels(["5% AV", "10% AV"])
    ax.set_ylim(bottom=6000)
    ax.grid(axis="y", alpha=0.25)

    # Panel D: Phase 4 3-Lane Hard Brakes & Churn Count
    ax = axes[1, 1]
    for i, c in enumerate(ctrls):
        means, cis, churns = [], [], []
        for p in pens:
            key = "human_0.0" if c == "human" else f"{c}_{p}"
            agg = summary["phase4_3lane_mobil_ring"]["aggregates"][key]
            means.append(agg["hard_brake_events"]["mean"])
            cis.append(agg["hard_brake_events"]["ci95"])
            churns.append(agg["weaving_churn_seeds"])
        yerr_lo = [min(m, ci) for m, ci in zip(means, cis)]
        bars = ax.bar(x + (i - 1.5) * width, means, width, yerr=[yerr_lo, cis], capsize=3,
                      color=colors[c], label=labels[c], edgecolor="black", linewidth=0.5)
        for bar, ch, ci in zip(bars, churns, cis):
            if c in ("resilient_cloud_old", "resilient_cloud_fixed"):
                ax.text(
                    bar.get_x() + bar.get_width() / 2.0,
                    bar.get_height() + ci + 3.0,
                    f"{ch}/{n4}\nchurn",
                    ha="center", va="bottom", fontsize=7.5, fontweight="bold",
                )
    ax.set_title(f"D. Phase 4 3-Lane MOBIL Ring: Hard Brakes & Churn ({n4} seeds)", fontsize=10.5, fontweight="bold")
    ax.set_ylabel("Hard-brake events / run")
    ax.set_xticks(x)
    ax.set_xticklabels(["5% AV", "10% AV"])
    ax.set_ylim(0, 118)
    ax.grid(axis="y", alpha=0.25)

    fig.suptitle(
        "Phase 5E Part 1: Fixed Resilient Cloud (10 s Temporary Alert) Under Real Cut-Ins",
        fontsize=12.5, fontweight="bold", y=0.98,
    )
    plt.tight_layout(rect=[0, 0, 1, 0.95])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=180)
    plt.close(fig)


def run_all(
    p3_seeds: Tuple[int, ...] = P3_SEEDS,
    p4_seeds: Tuple[int, ...] = P4_SEEDS,
    workers: int = 0,
    out_dir: Path = RESULTS_DIR,
) -> Dict[str, Any]:
    t0 = time.time()
    out_dir.mkdir(parents=True, exist_ok=True)
    n_workers = workers if workers > 0 else None

    # --- Part 1a: Phase 3 1-lane cut-in ring ---
    p3_jobs: List[Tuple[str, float, int]] = []
    for seed in p3_seeds:
        p3_jobs.append(("human", 0.0, seed))
        for pen in PENETRATIONS:
            for ctrl in P3_CONTROLLERS[1:]:
                p3_jobs.append((ctrl, pen, seed))

    t_p3 = time.time()
    if workers == 1:
        p3_rows = [_run_p3_job(j) for j in p3_jobs]
    else:
        with ProcessPoolExecutor(max_workers=n_workers) as pool:
            p3_rows = list(pool.map(_run_p3_job, p3_jobs))
    df_p3 = pd.DataFrame(p3_rows).sort_values(["controller", "penetration_pct", "seed"]).reset_index(drop=True)
    assert int(df_p3["collisions"].sum()) == 0, "Non-zero collisions in Part 1a!"
    p3_elapsed = time.time() - t_p3
    print(f"[Part 1a] Completed {len(df_p3)} Phase 3 runs in {p3_elapsed:.1f}s (0 collisions).", flush=True)

    # --- Part 1b: Phase 4 3-lane MOBIL ring ---
    p4_jobs: List[Tuple[str, float, int]] = []
    for seed in p4_seeds:
        p4_jobs.append(("human", 0.0, seed))
        for pen in PENETRATIONS:
            for ctrl in P4_CONTROLLERS[1:]:
                p4_jobs.append((ctrl, pen, seed))

    t_p4 = time.time()
    if workers == 1:
        p4_rows = [_run_p4_job(j) for j in p4_jobs]
    else:
        with ProcessPoolExecutor(max_workers=n_workers) as pool:
            p4_rows = list(pool.map(_run_p4_job, p4_jobs))
    df_p4 = pd.DataFrame(p4_rows).sort_values(["controller", "penetration_pct", "seed"]).reset_index(drop=True)
    assert int(df_p4["collisions"].sum()) == 0, "Non-zero collisions in Part 1b!"
    p4_elapsed = time.time() - t_p4
    print(f"[Part 1b] Completed {len(df_p4)} Phase 4 runs in {p4_elapsed:.1f}s (0 collisions).", flush=True)

    # Summarize Part 1a
    p3_metrics = ("throughput_vph", "mean_speed_kmh", "speed_std_kmh", "hard_brake_events", "cutin_events", "cutin_detections", "min_gap_m")
    p3_aggs: Dict[str, Any] = {}
    for (ctrl, pen_pct), g in df_p3.groupby(["controller", "penetration_pct"], sort=False):
        p3_aggs[f"{ctrl}_{pen_pct:.1f}"] = _summarize_group(g, p3_metrics)

    p3_paired: Dict[str, Any] = {}
    df_p3_hu = df_p3[df_p3["controller"] == "human"]
    for pen_pct in (5.0, 10.0):
        df_cl = df_p3[(df_p3["controller"] == "cloud_lookahead") & (df_p3["penetration_pct"] == pen_pct)]
        df_old = df_p3[(df_p3["controller"] == "resilient_cloud_old") & (df_p3["penetration_pct"] == pen_pct)]
        df_fix = df_p3[(df_p3["controller"] == "resilient_cloud_fixed") & (df_p3["penetration_pct"] == pen_pct)]
        p3_paired[f"fixed_vs_cloud_{pen_pct:.1f}"] = _paired(df_fix, df_cl, ("throughput_vph", "hard_brake_events", "cutin_events"))
        p3_paired[f"old_vs_cloud_{pen_pct:.1f}"] = _paired(df_old, df_cl, ("throughput_vph", "hard_brake_events", "cutin_events"))
        p3_paired[f"fixed_vs_old_{pen_pct:.1f}"] = _paired(df_fix, df_old, ("throughput_vph", "hard_brake_events", "cutin_events"))
        p3_paired[f"fixed_vs_human_{pen_pct:.1f}"] = _paired(df_fix, df_p3_hu, ("throughput_vph", "hard_brake_events"))
        hb_cl = float(df_cl["hard_brake_events"].mean())
        hb_fix = float(df_fix["hard_brake_events"].mean())
        hb_old = float(df_old["hard_brake_events"].mean())
        p3_paired[f"hard_brake_pct_reduction_{pen_pct:.1f}"] = {
            "fixed_vs_cloud_pct": round(100.0 * (hb_cl - hb_fix) / max(hb_cl, 1e-9), 2),
            "old_vs_cloud_pct": round(100.0 * (hb_cl - hb_old) / max(hb_cl, 1e-9), 2),
        }

    # Summarize Part 1b
    p4_metrics = ("throughput_vph", "mean_speed_kmh", "speed_std_kmh", "hard_brake_events", "natural_cutins", "natural_cutins_ahead_of_av", "cutin_detections", "min_gap_m")
    p4_aggs: Dict[str, Any] = {}
    for (ctrl, pen_pct), g in df_p4.groupby(["controller", "penetration_pct"], sort=False):
        rec = _summarize_group(g, p4_metrics)
        rec["weaving_churn_seeds"] = int(g["weaving_churn"].sum())
        rec["weaving_churn_seed_ids"] = [int(s) for s in g[g["weaving_churn"] == 1]["seed"].tolist()]
        p4_aggs[f"{ctrl}_{pen_pct:.1f}"] = rec

    p4_paired: Dict[str, Any] = {}
    df_p4_hu = df_p4[df_p4["controller"] == "human"]
    for pen_pct in (5.0, 10.0):
        df_cl = df_p4[(df_p4["controller"] == "cloud_lookahead") & (df_p4["penetration_pct"] == pen_pct)]
        df_old = df_p4[(df_p4["controller"] == "resilient_cloud_old") & (df_p4["penetration_pct"] == pen_pct)]
        df_fix = df_p4[(df_p4["controller"] == "resilient_cloud_fixed") & (df_p4["penetration_pct"] == pen_pct)]
        p4_paired[f"fixed_vs_cloud_{pen_pct:.1f}"] = _paired(df_fix, df_cl, ("throughput_vph", "hard_brake_events", "natural_cutins"))
        p4_paired[f"old_vs_cloud_{pen_pct:.1f}"] = _paired(df_old, df_cl, ("throughput_vph", "hard_brake_events", "natural_cutins"))
        p4_paired[f"fixed_vs_old_{pen_pct:.1f}"] = _paired(df_fix, df_old, ("throughput_vph", "hard_brake_events", "natural_cutins"))
        p4_paired[f"fixed_vs_human_{pen_pct:.1f}"] = _paired(df_fix, df_p4_hu, ("throughput_vph", "hard_brake_events", "natural_cutins"))

    # Total churn counts across 5% + 10% AV runs (both full N seeds and original 5-seed subset 42..46)
    old_churn_total = int(df_p4[df_p4["controller"] == "resilient_cloud_old"]["weaving_churn"].sum())
    fix_churn_total = int(df_p4[df_p4["controller"] == "resilient_cloud_fixed"]["weaving_churn"].sum())
    cl_churn_total = int(df_p4[df_p4["controller"] == "cloud_lookahead"]["weaving_churn"].sum())
    sub5 = df_p4[df_p4["seed"].isin([42, 43, 44, 45, 46])]
    old_churn_sub5 = int(sub5[sub5["controller"] == "resilient_cloud_old"]["weaving_churn"].sum())
    fix_churn_sub5 = int(sub5[sub5["controller"] == "resilient_cloud_fixed"]["weaving_churn"].sum())

    summary: Dict[str, Any] = {
        "milestone": "5E Part 1",
        "alert_duration_s": ALERT_DURATION_S,
        "tau_cloud_s": TAU_CLOUD_S,
        "total_collisions": 0,
        "elapsed_s": round(time.time() - t0, 2),
        "phase3_1lane_cutin_ring": {
            "n_seeds": len(p3_seeds),
            "seeds": list(p3_seeds),
            "n_runs": int(len(df_p3)),
            "aggregates": p3_aggs,
            "paired_diffs": p3_paired,
        },
        "phase4_3lane_mobil_ring": {
            "n_seeds": len(p4_seeds),
            "seeds": list(p4_seeds),
            "n_runs": int(len(df_p4)),
            "churn_definition": f"hard_brake_events >= {CHURN_HARD_BRAKE_THRESH} or natural_cutins >= {CHURN_CUTIN_THRESH}",
            "churn_totals_across_5_and_10_pct": {
                "n_av_runs_per_controller": int(2 * len(p4_seeds)),
                "cloud_lookahead": cl_churn_total,
                "resilient_cloud_old": old_churn_total,
                "resilient_cloud_fixed": fix_churn_total,
                "original_5seed_subset_42_46_old": old_churn_sub5,
                "original_5seed_subset_42_46_fixed": fix_churn_sub5,
            },
            "aggregates": p4_aggs,
            "paired_diffs": p4_paired,
        },
    }

    df_p3.to_csv(out_dir / "cutin_validation_p3.csv", index=False)
    df_p4.to_csv(out_dir / "cutin_validation_p4.csv", index=False)
    (out_dir / "cutin_validation.json").write_text(json.dumps(summary, indent=2))
    _plot_figure(summary, out_dir / "cutin_ring_and_3lane.png")
    print(f"Saved Part 1 results to {out_dir}", flush=True)
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Phase 5E Part 1: Cut-in validation of Fixed Resilient Cloud")
    parser.add_argument("--workers", type=int, default=0)
    args = parser.parse_args()
    run_all(workers=args.workers)


if __name__ == "__main__":
    main()
