"""Phase 3 adversarial benchmark: spoofed slowdown alerts vs a k-of-n consensus defense.

Experiments (30 paired seeds: 42-71, tau_cloud = 2 s). Every setup sees the same
seeds, so comparisons are paired by seed. Cut-ins are off unless noted, which is
the setting where Cloud Look-Ahead and Resilient Cloud damp the jams.

* spoof: 0-5 cars send a fake "stopped" speed (0 m/s) to the cloud the whole
  time, at 5% and 10% AV, for Cloud Look-Ahead and Resilient Cloud, with three
  ways of combining the reports in each look-ahead window: mean (undefended),
  median, and consensus (the defense, k = 3).
* brake_check: same, but each lying car also brake-checks for real.
* glitch: same as spoof, but the fake reports come in bursts (10 s on, 20 s off).
* cutins: spoof attack with the Phase 3 cut-in model on, at 5% AV.
* k_sweep: consensus threshold k = 2, 3 and 4 with 0-5 attackers, Cloud Look-Ahead, 5% AV
  (k = 3 is the default and repeats the spoof experiment rows).

Writes per-run rows to phase3_adversarial/results/adversarial_benchmarks.csv and
30-seed mean/std/95% CI aggregates plus paired differences to
phase3_adversarial/results/adversarial_summary.json.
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

from bench_stats import mean_ci95, paired_diff_ci95  # noqa: E402
from phase2_sim.highway_env import DRIVER_PARAM_MODES, CorridorConfig  # noqa: E402
from phase3_adversarial.corridor import AttackConfig, DefenseConfig, run_adversarial_corridor  # noqa: E402
from phase3_resilient.controllers import make_controller  # noqa: E402

RESULTS_DIR = Path(__file__).resolve().parent / "results"
SEEDS = tuple(range(42, 72))  # 30 paired seeds
CONTROLLERS = ("cloud_lookahead", "resilient_cloud")
AGGREGATIONS = ("mean", "median", "consensus")
ATTACKERS = (0, 1, 2, 3, 4, 5)
PENETRATIONS = (0.05, 0.10)
K_VALUES = (2, 3, 4)  # k = 3 is the default; repeated here so the sweep table is complete
DEFAULT_K = 3

METRIC_COLS = [
    "mean_speed_kmh",
    "speed_std_kmh",
    "throughput_vph",
    "hard_brake_events",
    "min_gap_m",
    "collisions",
    "cutin_events",
    "mean_advisory_kmh",
    "rejection_window_share",
]
PAIRED_METRICS = ("throughput_vph", "mean_speed_kmh", "speed_std_kmh", "hard_brake_events")

# (experiment, controller, penetration, cutins, attack_mode, brake_check, n_attackers, aggregation, k, seed, driver_params)
Job = Tuple[str, str, float, bool, str, bool, int, str, int, int, str]


def build_jobs(seeds: Tuple[int, ...], driver_params: str = "default") -> List[Job]:
    jobs: List[Job] = []
    for exp, mode, brake, cutins, pens, ctrls in (
        ("spoof", "constant", False, False, PENETRATIONS, CONTROLLERS),
        ("brake_check", "constant", True, False, PENETRATIONS, CONTROLLERS),
        ("glitch", "glitch", False, False, (0.05,), CONTROLLERS),
        ("cutins", "constant", False, True, (0.05,), CONTROLLERS),
    ):
        for pen in pens:
            for ctrl in ctrls:
                for agg in AGGREGATIONS:
                    for na in ATTACKERS:
                        for seed in seeds:
                            jobs.append((exp, ctrl, pen, cutins, mode, brake, na, agg, DEFAULT_K, seed, driver_params))
    for k in K_VALUES:
        for na in ATTACKERS:
            for seed in seeds:
                jobs.append(("k_sweep", "cloud_lookahead", 0.05, False, "constant", False, na, "consensus", k, seed, driver_params))
    return jobs


def run_job(job: Job) -> Dict[str, object]:
    exp, ctrl, pen, cutins, mode, brake, na, agg, k, seed, driver_params = job
    cfg = CorridorConfig(cutins_enabled=cutins, seed=seed, driver_params=driver_params)
    attack = AttackConfig(n_attackers=na, mode=mode, brake_check=brake)
    res = run_adversarial_corridor(
        cfg, controller=ctrl, penetration_rate=pen, tau_cloud_s=2.0, attack=attack,
        aggregation=agg, defense=DefenseConfig(consensus_k=k), av_controller=make_controller(ctrl),
    )
    row: Dict[str, object] = {
        "experiment": exp,
        "controller": ctrl,
        "penetration_pct": round(pen * 100.0, 1),
        "cutins_enabled": cutins,
        "attack_mode": mode if na > 0 else "none",
        "brake_check": brake and na > 0,
        "n_attackers": na,
        "aggregation": agg,
        "consensus_k": k if agg == "consensus" else 0,
        "seed": seed,
    }
    row.update({c: res.metrics[c] for c in METRIC_COLS})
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
    return {int(s): float(v) for s, v in zip(df["seed"], df[metric])}


def _paired(label: Dict[str, object], a: pd.DataFrame, b: pd.DataFrame, comparison: str) -> List[Dict[str, object]]:
    out = []
    for metric in PAIRED_METRICS:
        d = paired_diff_ci95(_by_seed(a, metric), _by_seed(b, metric))
        rec = dict(label)
        rec["comparison"] = comparison
        rec["metric"] = metric
        for kk, v in d.items():
            rec[kk] = round(v, 3) if isinstance(v, float) else v
        out.append(rec)
    return out


GROUP = ["experiment", "controller", "penetration_pct", "aggregation", "consensus_k"]


def paired_comparisons(df: pd.DataFrame) -> List[Dict[str, object]]:
    """Paired same-seed differences.

    * defended_minus_undefended: consensus (or median) minus mean, same attacker count.
    * attack_minus_no_attack: same setup with n attackers minus with 0 attackers.
    * defended_attack_minus_undefended_no_attack: defended run under attack minus the
      undefended run with no attack (how much of the no-attack benefit is kept).
    """
    rows: List[Dict[str, object]] = []
    for keys, g in df.groupby(GROUP, sort=False):
        label = dict(zip(GROUP, keys))
        agg = label["aggregation"]
        undef = df[(df["experiment"] == label["experiment"]) & (df["controller"] == label["controller"])
                   & (df["penetration_pct"] == label["penetration_pct"]) & (df["aggregation"] == "mean")]
        for na in ATTACKERS:
            cur = g[g["n_attackers"] == na]
            base0 = g[g["n_attackers"] == 0]
            if na > 0:
                rows += _paired({**label, "n_attackers": na}, cur, base0, "attack_minus_no_attack")
            if agg != "mean":
                rows += _paired({**label, "n_attackers": na}, cur, undef[undef["n_attackers"] == na],
                                "defended_minus_undefended")
                if na > 0:
                    rows += _paired({**label, "n_attackers": na}, cur, undef[undef["n_attackers"] == 0],
                                    "defended_attack_minus_undefended_no_attack")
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
            rows = list(pool.map(run_job, jobs, chunksize=4))
    else:
        rows = [run_job(j) for j in jobs]
    df = pd.DataFrame(rows)

    out_dir.mkdir(parents=True, exist_ok=True)
    df.to_csv(out_dir / "adversarial_benchmarks.csv", index=False)

    summary: Dict[str, object] = {
        "seeds": list(seeds),
        "n_runs": int(len(df)),
        "total_collisions": int(df["collisions"].sum()),
        "ci_method": "two-sided 95% Student-t interval (n-1 degrees of freedom)",
        "defense": {"name": "k-of-n consensus", "default_k": DEFAULT_K,
                    "tolerance_mps": DefenseConfig().consensus_tol_mps},
        "attack": {"spoof_speed_mps": AttackConfig().spoof_speed_mps,
                   "glitch_on_s": AttackConfig().glitch_on_s, "glitch_off_s": AttackConfig().glitch_off_s,
                   "brake_decel_mps2": AttackConfig().brake_decel,
                   "brake_duration_s": AttackConfig().brake_duration_s,
                   "brake_period_s": AttackConfig().brake_period_s},
    }
    for exp in ("spoof", "brake_check", "glitch", "cutins", "k_sweep"):
        summary[exp] = aggregate(df[df["experiment"] == exp],
                                 ["controller", "penetration_pct", "aggregation", "consensus_k", "n_attackers"])
    summary["paired"] = paired_comparisons(df)
    summary["runtime_s"] = round(time.time() - t0, 1)
    with open(out_dir / "adversarial_summary.json", "w") as f:
        json.dump(summary, f, indent=2, default=lambda o: o.item() if hasattr(o, "item") else str(o))

    print(f"Adversarial benchmarks: {len(df)} runs in {time.time() - t0:.1f}s ({n_workers} workers), "
          f"total collisions = {summary['total_collisions']}")
    print(f"Saved {out_dir / 'adversarial_benchmarks.csv'} and {out_dir / 'adversarial_summary.json'}")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Run the adversarial fake-alert stress test.")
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
