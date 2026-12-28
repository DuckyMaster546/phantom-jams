"""Milestone 5F-lite Part 2: Phase 4 3-lane MOBIL ring rerun with 30 paired seeds.

Reruns All-Human, Plain Cloud Look-Ahead (5% and 10% AV), and Fixed Resilient
Cloud (10 s temporary alert, 5% and 10% AV) on the Phase 4 3-lane MOBIL ring
across all 30 standard paired seeds (42..71) so the multi-lane results have the
same 30-seed statistical power as the open-road and Phase 3 benchmarks.

Reproduce in one command:
    python phase5_trajectories/phase5f_phase4_30seed.py

Outputs (all under results/phase5f/):
    results/phase5f/phase4_30seed.json
    results/phase5f/phase4_30seed.csv
    results/phase5f/phase4_30seed.png
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Any, Dict, List, Tuple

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
from phase3_resilient.controllers import ResilientConfig  # noqa: E402
from phase4_multilane.run_benchmarks import simulate_run as simulate_p4_run  # noqa: E402

RESULTS_DIR = REPO_ROOT / "results" / "phase5f"
OUT_JSON = RESULTS_DIR / "phase4_30seed.json"
OUT_CSV = RESULTS_DIR / "phase4_30seed.csv"
OUT_FIG = RESULTS_DIR / "phase4_30seed.png"

SEEDS: Tuple[int, ...] = tuple(range(42, 72))  # 30 paired seeds
ALERT_DURATION_S = 10.0
CHURN_HARD_BRAKE_THRESH = 25.0
CHURN_CUTIN_THRESH = 30.0

CONDITIONS: Tuple[Tuple[str, float], ...] = (
    ("human", 0.0),
    ("cloud_lookahead", 0.05),
    ("cloud_lookahead", 0.10),
    ("resilient_cloud_fixed", 0.05),
    ("resilient_cloud_fixed", 0.10),
)

METRICS: Tuple[str, ...] = (
    "throughput_vph",
    "mean_speed_kmh",
    "speed_std_kmh",
    "hard_brake_events",
    "natural_cutins",
    "natural_cutins_ahead_of_av",
    "lane_changes",
    "cutin_detections",
    "min_gap_m",
    "collisions",
)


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
        "condition_key": f"{label}_{int(round(pen_eff * 100))}pct",
        "controller": label,
        "penetration_pct": round(pen_eff * 100.0, 1),
        "seed": int(seed),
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


def _summarize(df: pd.DataFrame) -> Dict[str, Any]:
    out: Dict[str, Any] = {
        "n_seeds": int(len(df)),
        "churn_seeds": int(df["weaving_churn"].sum()),
        "churn_seed_ids": [int(s) for s in df.loc[df["weaving_churn"] == 1, "seed"].tolist()],
    }
    for m in METRICS:
        st = mean_ci95(df[m].to_numpy(dtype=float))
        out[m] = {
            "mean": round(st["mean"], 3),
            "std": round(st["std"], 3),
            "ci95": round(st["ci95_half"], 3) if len(df) > 1 else 0.0,
            "ci95_low": round(st["ci95_low"], 3),
            "ci95_high": round(st["ci95_high"], 3),
        }
    return out


def _paired(a: pd.DataFrame, b: pd.DataFrame) -> Dict[str, Any]:
    out: Dict[str, Any] = {}
    for m in ("throughput_vph", "hard_brake_events", "natural_cutins", "speed_std_kmh"):
        ma = {int(s): float(v) for s, v in zip(a["seed"], a[m])}
        mb = {int(s): float(v) for s, v in zip(b["seed"], b[m])}
        d = paired_diff_ci95(ma, mb)
        out[m] = {
            "mean_diff": round(d["mean_diff"], 3),
            "ci95": round(d["ci95_half"], 3),
            "ci95_low": round(d["ci95_low"], 3),
            "ci95_high": round(d["ci95_high"], 3),
        }
    return out


def _make_figure(summary: Dict[str, Any], out_path: Path) -> None:
    fig, axes = plt.subplots(1, 2, figsize=(11.8, 4.6), dpi=180)

    # Panel A: Throughput (veh/h)
    ax = axes[0]
    items = [
        ("All-Human\n0% AV", "human_0pct", "#7f7f7f"),
        ("Cloud\n5% AV", "cloud_lookahead_5pct", "#1f77b4"),
        ("Fixed Res.\n5% AV", "resilient_cloud_fixed_5pct", "#ff7f0e"),
        ("Cloud\n10% AV", "cloud_lookahead_10pct", "#1f77b4"),
        ("Fixed Res.\n10% AV", "resilient_cloud_fixed_10pct", "#d62728"),
    ]
    vals = [summary[k]["throughput_vph"]["mean"] for _, k, _ in items]
    errs = [summary[k]["throughput_vph"]["ci95"] for _, k, _ in items]
    cols = [c for _, _, c in items]
    ax.bar(range(len(items)), vals, yerr=errs, capsize=5, color=cols, alpha=0.88, edgecolor="#222222")
    for idx, (_, k, _) in enumerate(items):
        ax.text(idx, vals[idx] + errs[idx] + 25.0, f"{vals[idx]:.0f}", ha="center", va="bottom", fontsize=8.5)
    ax.set_xticks(range(len(items)))
    ax.set_xticklabels([lbl for lbl, _, _ in items], fontsize=8.5)
    ax.set_ylabel("3-Lane Throughput (veh/h)")
    ax.set_title("A. Phase 4 3-Lane Throughput (30 Paired Seeds)")
    ax.set_ylim(min(vals) - 450, max(vals) + 250)
    ax.grid(True, axis="y", alpha=0.25)

    # Panel B: Hard brakes + churn counts
    ax2 = axes[1]
    hb_vals = [summary[k]["hard_brake_events"]["mean"] for _, k, _ in items]
    hb_errs = [summary[k]["hard_brake_events"]["ci95"] for _, k, _ in items]
    churns = [summary[k]["churn_seeds"] for _, k, _ in items]
    ax2.bar(range(len(items)), hb_vals, yerr=hb_errs, capsize=5, color=cols, alpha=0.88, edgecolor="#222222")
    for idx in range(len(items)):
        ax2.text(
            idx,
            hb_vals[idx] + hb_errs[idx] + 1.2,
            f"{hb_vals[idx]:.1f}\n({churns[idx]}/30 churn)",
            ha="center",
            va="bottom",
            fontsize=8.0,
        )
    ax2.set_xticks(range(len(items)))
    ax2.set_xticklabels([lbl for lbl, _, _ in items], fontsize=8.5)
    ax2.set_ylabel("Hard-Brake Events per Run")
    ax2.set_title("B. Hard Brakes & Weaving-Churn Seeds (out of 30)")
    ax2.set_ylim(0, max(hb_vals[i] + hb_errs[i] for i in range(len(items))) * 1.32 + 5.0)
    ax2.grid(True, axis="y", alpha=0.25)

    fig.suptitle(
        "Phase 5F: Phase 4 3-Lane MOBIL Ring (30 Paired Seeds 42..71, tau_cloud = 2 s)",
        fontsize=11,
        fontweight="bold",
    )
    fig.tight_layout()
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Phase 5F-lite 30-seed Phase 4 3-lane rerun")
    parser.add_argument("--workers", type=int, default=min(8, os.cpu_count() or 4))
    args = parser.parse_args()

    t0 = time.time()
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    jobs = [(label, pen, s) for label, pen in CONDITIONS for s in SEEDS]
    print(f"Running {len(jobs)} Phase 4 3-lane simulations on {args.workers} workers...", flush=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(_run_p4_job, jobs))

    df = pd.DataFrame(rows)
    df.to_csv(OUT_CSV, index=False)

    total_collisions = int(df["collisions"].sum())
    summary: Dict[str, Any] = {}
    for label, pen in CONDITIONS:
        k = f"{label}_{int(round(pen * 100))}pct"
        summary[k] = _summarize(df[df["condition_key"] == k])

    df_human = df[df["condition_key"] == "human_0pct"]
    paired_vs_human: Dict[str, Any] = {}
    paired_res_vs_cloud: Dict[str, Any] = {}
    for pen_pct in (5, 10):
        ck = f"cloud_lookahead_{pen_pct}pct"
        rk = f"resilient_cloud_fixed_{pen_pct}pct"
        paired_vs_human[ck] = _paired(df[df["condition_key"] == ck], df_human)
        paired_vs_human[rk] = _paired(df[df["condition_key"] == rk], df_human)
        paired_res_vs_cloud[f"{pen_pct}pct"] = _paired(
            df[df["condition_key"] == rk], df[df["condition_key"] == ck]
        )

    payload = {
        "config": {
            "n_seeds": len(SEEDS),
            "seeds": list(SEEDS),
            "alert_duration_s": ALERT_DURATION_S,
            "churn_hard_brake_thresh": CHURN_HARD_BRAKE_THRESH,
            "churn_cutin_thresh": CHURN_CUTIN_THRESH,
            "driver_params": "default",
        },
        "total_collisions": total_collisions,
        "summary": summary,
        "paired_vs_human": paired_vs_human,
        "paired_resilient_vs_cloud": paired_res_vs_cloud,
    }
    OUT_JSON.write_text(json.dumps(payload, indent=2) + "\n")
    _make_figure(summary, OUT_FIG)

    elapsed = time.time() - t0
    print(f"Done in {elapsed:.1f}s | total_collisions={total_collisions}", flush=True)
    for k, st in summary.items():
        tp = st["throughput_vph"]
        hb = st["hard_brake_events"]
        ci = st["natural_cutins"]
        print(
            f"  {k:28s}: tp={tp['mean']:.1f} +/- {tp['ci95']:.1f}"
            f" | hb={hb['mean']:.1f} +/- {hb['ci95']:.1f}"
            f" | cutins={ci['mean']:.1f} +/- {ci['ci95']:.1f}"
            f" | churn={st['churn_seeds']}/30 ({st['churn_seed_ids']})"
        )


if __name__ == "__main__":
    main()
