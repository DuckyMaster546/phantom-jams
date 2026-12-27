"""Phase 3 benchmark runner: cut-in resilience of the adaptive cloud controller.

Experiments (5 seeds: 42-46, tau_cloud = 2 s unless swept):

* Main matrix: cut-ins OFF and ON x 5% and 10% AV, across human,
  follower_stopper, cloud_lookahead, gap_ceiling_cloud (static 24 m
  gap-ceiling ablation), and resilient_cloud (adaptive cut-in-aware cloud).
* Cut-in gap threshold sweep at 5% AV, cut-ins ON: 20 m, 28 m, 36 m
  (cloud_lookahead vs resilient_cloud).
* Cloud latency sweep at 5% AV, cut-ins ON: tau = 0, 2, 5, 10 s
  (cloud_lookahead vs resilient_cloud).

Writes per-run rows to phase3_resilient/results/phase3_benchmarks.csv and
5-seed mean/std aggregates to phase3_resilient/results/phase3_summary.json.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import os
from pathlib import Path
import sys
import time
from typing import Dict, List, Tuple

import pandas as pd

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase2_sim.highway_env import CorridorConfig
from phase3_resilient.controllers import make_controller
from phase3_resilient.corridor import run_corridor

RESULTS_DIR = Path(__file__).resolve().parent / "results"
SEEDS = (42, 43, 44, 45, 46)
MAIN_CONTROLLERS = ("human", "follower_stopper", "cloud_lookahead", "gap_ceiling_cloud", "resilient_cloud")
SWEEP_CONTROLLERS = ("cloud_lookahead", "resilient_cloud")
PENETRATIONS = (0.05, 0.10)
THRESHOLDS_M = (20.0, 28.0, 36.0)
LATENCIES_S = (0.0, 2.0, 5.0, 10.0)

METRIC_COLS = [
    "mean_speed_kmh",
    "speed_std_kmh",
    "throughput_vph",
    "hard_brake_events",
    "min_gap_m",
    "collisions",
    "cutin_events",
    "cutin_detections",
]

# (experiment, controller, penetration, cutins, tau, threshold, seed)
Job = Tuple[str, str, float, bool, float, float, int]


def build_jobs(seeds: Tuple[int, ...]) -> List[Job]:
    jobs: List[Job] = []
    for cutins in (False, True):
        for seed in seeds:  # human baseline has no AVs, so it is run once per cut-in setting
            jobs.append(("main", "human", 0.0, cutins, 2.0, 28.0, seed))
        for pen in PENETRATIONS:
            for ctrl in MAIN_CONTROLLERS[1:]:
                for seed in seeds:
                    jobs.append(("main", ctrl, pen, cutins, 2.0, 28.0, seed))
    for thr in THRESHOLDS_M:
        for ctrl in SWEEP_CONTROLLERS:
            for seed in seeds:
                jobs.append(("threshold_sweep", ctrl, 0.05, True, 2.0, thr, seed))
    for tau in LATENCIES_S:
        for ctrl in SWEEP_CONTROLLERS:
            for seed in seeds:
                jobs.append(("latency_sweep", ctrl, 0.05, True, tau, 28.0, seed))
    return jobs


def run_job(job: Job) -> Dict[str, object]:
    experiment, ctrl, pen, cutins, tau, thr, seed = job
    cfg = CorridorConfig(cutins_enabled=cutins, cutin_gap_threshold_m=thr, seed=seed)
    av = make_controller(ctrl)
    pen_eff = 0.0 if ctrl == "human" else pen
    res = run_corridor(cfg, controller=ctrl, penetration_rate=pen_eff, tau_cloud_s=tau, av_controller=av)
    row: Dict[str, object] = {
        "experiment": experiment,
        "controller": ctrl,
        "penetration_pct": 0.0 if ctrl == "human" else round(pen * 100.0, 1),
        "cutins_enabled": cutins,
        "tau_cloud_s": tau,
        "cutin_gap_threshold_m": thr,
        "seed": seed,
    }
    row.update({k: res.metrics[k] for k in METRIC_COLS if k in res.metrics})
    row["cutin_detections"] = float(getattr(av, "cutin_detections", 0))
    row["first_alert_t_s"] = getattr(av, "first_alert_t", None)
    return row


def aggregate(df: pd.DataFrame, group_cols: List[str]) -> List[Dict[str, object]]:
    rows = []
    for keys, g in df.groupby(group_cols, sort=False):
        keys = keys if isinstance(keys, tuple) else (keys,)
        rec: Dict[str, object] = dict(zip(group_cols, keys))
        rec["n_seeds"] = int(len(g))
        for col in METRIC_COLS:
            rec[f"{col}_mean"] = round(float(g[col].mean()), 3)
            rec[f"{col}_std"] = round(float(g[col].std(ddof=1)) if len(g) > 1 else 0.0, 3)
        rows.append(rec)
    return rows


def run_benchmarks(out_dir: Path = RESULTS_DIR, seeds: Tuple[int, ...] = SEEDS, workers: int = 0) -> Dict[str, object]:
    t0 = time.time()
    jobs = build_jobs(seeds)
    n_workers = workers if workers > 0 else max(1, min(os.cpu_count() or 1, 8))
    if n_workers > 1:
        with ProcessPoolExecutor(max_workers=n_workers) as pool:
            rows = list(pool.map(run_job, jobs))
    else:
        rows = [run_job(j) for j in jobs]
    df = pd.DataFrame(rows)

    out_dir.mkdir(parents=True, exist_ok=True)
    df.to_csv(out_dir / "phase3_benchmarks.csv", index=False)

    summary = {
        "seeds": list(seeds),
        "n_runs": int(len(df)),
        "total_collisions": int(df["collisions"].sum()),
        "main": aggregate(df[df["experiment"] == "main"], ["cutins_enabled", "penetration_pct", "controller"]),
        "threshold_sweep": aggregate(
            df[df["experiment"] == "threshold_sweep"], ["cutin_gap_threshold_m", "controller"]
        ),
        "latency_sweep": aggregate(df[df["experiment"] == "latency_sweep"], ["tau_cloud_s", "controller"]),
    }
    with open(out_dir / "phase3_summary.json", "w") as f:
        json.dump(summary, f, indent=2, default=lambda o: o.item() if hasattr(o, "item") else str(o))

    print(f"Phase 3 benchmarks: {len(df)} runs in {time.time() - t0:.1f}s ({n_workers} workers), "
          f"total collisions = {summary['total_collisions']}")
    print(f"Saved {out_dir / 'phase3_benchmarks.csv'} and {out_dir / 'phase3_summary.json'}")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Run Phase 3 cut-in resilience benchmarks.")
    parser.add_argument("--out", type=Path, default=RESULTS_DIR, help="Output directory for CSV and JSON.")
    parser.add_argument("--workers", type=int, default=0, help="Parallel worker processes (0 = auto).")
    args = parser.parse_args()
    run_benchmarks(out_dir=args.out, workers=args.workers)


if __name__ == "__main__":
    main()
