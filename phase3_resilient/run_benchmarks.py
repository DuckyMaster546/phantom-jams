"""Phase 3 benchmark runner: cut-in resilience of the adaptive cloud controller.

Experiments (30 paired seeds: 42-71, tau_cloud = 2 s unless swept). Every
controller sees the same seeds, so controller comparisons are paired by seed:

* Main matrix: cut-ins OFF and ON x 5% and 10% AV, across human,
  follower_stopper, cloud_lookahead, gap_ceiling_cloud (static 24 m
  gap-ceiling ablation), and resilient_cloud (adaptive cut-in-aware cloud).
* Cut-in gap threshold sweep at 5% AV, cut-ins ON: 20 m, 28 m, 36 m
  (cloud_lookahead vs resilient_cloud).
* Cloud latency sweep at 5% AV, cut-ins ON: tau = 0, 2, 5, 10 s
  (cloud_lookahead vs resilient_cloud).

Writes per-run rows to phase3_resilient/results/phase3_benchmarks.csv and
30-seed mean/std/95% CI aggregates plus paired differences (Resilient Cloud
minus Cloud Look-Ahead, and minus the human baseline) to
phase3_resilient/results/phase3_summary.json.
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

from bench_stats import mean_ci95, paired_diff_ci95
from phase2_sim.highway_env import DRIVER_PARAM_MODES, CorridorConfig
from phase3_resilient.controllers import make_controller
from phase3_resilient.corridor import run_corridor

RESULTS_DIR = Path(__file__).resolve().parent / "results"
SEEDS = tuple(range(42, 72))  # 30 paired seeds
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
PAIRED_METRICS = ("throughput_vph", "mean_speed_kmh", "speed_std_kmh", "hard_brake_events", "cutin_events")

# (experiment, controller, penetration, cutins, tau, threshold, seed, driver_params)
Job = Tuple[str, str, float, bool, float, float, int, str]


def build_jobs(seeds: Tuple[int, ...], driver_params: str = "default") -> List[Job]:
    jobs: List[Job] = []
    for cutins in (False, True):
        for seed in seeds:  # human baseline has no AVs, so it is run once per cut-in setting
            jobs.append(("main", "human", 0.0, cutins, 2.0, 28.0, seed, driver_params))
        for pen in PENETRATIONS:
            for ctrl in MAIN_CONTROLLERS[1:]:
                for seed in seeds:
                    jobs.append(("main", ctrl, pen, cutins, 2.0, 28.0, seed, driver_params))
    for thr in THRESHOLDS_M:
        for ctrl in SWEEP_CONTROLLERS:
            for seed in seeds:
                jobs.append(("threshold_sweep", ctrl, 0.05, True, 2.0, thr, seed, driver_params))
    for tau in LATENCIES_S:
        for ctrl in SWEEP_CONTROLLERS:
            for seed in seeds:
                jobs.append(("latency_sweep", ctrl, 0.05, True, tau, 28.0, seed, driver_params))
    return jobs


def run_job(job: Job) -> Dict[str, object]:
    experiment, ctrl, pen, cutins, tau, thr, seed, driver_params = job
    cfg = CorridorConfig(
        cutins_enabled=cutins,
        cutin_gap_threshold_m=thr,
        seed=seed,
        driver_params=driver_params,
    )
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
    """Per-group mean, std, and two-sided 95% Student-t CI for each metric."""
    rows = []
    for keys, g in df.groupby(group_cols, sort=False):
        keys = keys if isinstance(keys, tuple) else (keys,)
        rec: Dict[str, object] = dict(zip(group_cols, keys))
        rec["n_seeds"] = int(len(g))
        for col in METRIC_COLS:
            st = mean_ci95(g[col].to_numpy())
            rec[f"{col}_mean"] = round(st["mean"], 3)
            rec[f"{col}_std"] = round(st["std"], 3)
            rec[f"{col}_ci95"] = round(st["ci95_half"], 3) if len(g) > 1 else None
            rec[f"{col}_ci95_low"] = round(st["ci95_low"], 3) if len(g) > 1 else None
            rec[f"{col}_ci95_high"] = round(st["ci95_high"], 3) if len(g) > 1 else None
        rows.append(rec)
    return rows


def _by_seed(df: pd.DataFrame, metric: str) -> Dict[int, float]:
    return {int(s_): float(v) for s_, v in zip(df["seed"], df[metric])}


def _paired_record(label: Dict[str, object], a: pd.DataFrame, b: pd.DataFrame, reference: str) -> List[Dict[str, object]]:
    out = []
    for metric in PAIRED_METRICS:
        d = paired_diff_ci95(_by_seed(a, metric), _by_seed(b, metric))
        rec = dict(label)
        rec["reference"] = reference
        rec["metric"] = metric
        for k, v in d.items():
            rec[k] = round(v, 3) if isinstance(v, float) else v
        out.append(rec)
    return out


def paired_comparisons(df: pd.DataFrame) -> List[Dict[str, object]]:
    """Paired same-seed differences for Resilient Cloud vs Cloud Look-Ahead and vs the human baseline.

    Also reports Cloud Look-Ahead vs the human baseline, so the broken controller
    can be compared with all-human traffic on the same seeds.
    """
    rows: List[Dict[str, object]] = []
    main = df[df["experiment"] == "main"]
    for cutins in (False, True):
        human = main[(main["controller"] == "human") & (main["cutins_enabled"] == cutins)]
        for pen in (5.0, 10.0):
            sel = lambda c: main[(main["controller"] == c) & (main["cutins_enabled"] == cutins)  # noqa: E731
                                 & (main["penetration_pct"] == pen)]
            res, cloud = sel("resilient_cloud"), sel("cloud_lookahead")
            base = {"experiment": "main", "cutins_enabled": cutins, "penetration_pct": pen}
            rows += _paired_record({**base, "controller": "resilient_cloud"}, res, cloud, "cloud_lookahead")
            rows += _paired_record({**base, "controller": "resilient_cloud"}, res, human, "human")
            rows += _paired_record({**base, "controller": "cloud_lookahead"}, cloud, human, "human")
    for exp, xcol, values in (("threshold_sweep", "cutin_gap_threshold_m", THRESHOLDS_M),
                              ("latency_sweep", "tau_cloud_s", LATENCIES_S)):
        sub = df[df["experiment"] == exp]
        human = main[(main["controller"] == "human") & (main["cutins_enabled"] == True)]  # noqa: E712
        for xv in values:
            res = sub[(sub["controller"] == "resilient_cloud") & (sub[xcol] == xv)]
            cloud = sub[(sub["controller"] == "cloud_lookahead") & (sub[xcol] == xv)]
            base = {"experiment": exp, xcol: xv, "penetration_pct": 5.0, "cutins_enabled": True}
            rows += _paired_record({**base, "controller": "resilient_cloud"}, res, cloud, "cloud_lookahead")
            rows += _paired_record({**base, "controller": "resilient_cloud"}, res, human, "human")
    return rows


def run_benchmarks(
    out_dir: Path = RESULTS_DIR,
    seeds: Tuple[int, ...] = SEEDS,
    workers: int = 0,
    driver_params: str = "default",
) -> Dict[str, object]:
    t0 = time.time()
    jobs = build_jobs(seeds, driver_params=driver_params)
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
        "ci_method": "two-sided 95% Student-t interval (n-1 degrees of freedom)",
        "paired": paired_comparisons(df),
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
    parser.add_argument("--seeds", type=int, default=len(SEEDS),
                        help="Number of paired seeds, starting at 42 (default 30).")
    parser.add_argument(
        "--driver-params",
        choices=DRIVER_PARAM_MODES,
        default="default",
        help="Human IDM parameter set: 'default' (hand-picked) or 'calibrated' (NGSIM US-101).",
    )
    args = parser.parse_args()
    run_benchmarks(
        out_dir=args.out,
        seeds=tuple(range(42, 42 + args.seeds)),
        workers=args.workers,
        driver_params=args.driver_params,
    )


if __name__ == "__main__":
    main()
