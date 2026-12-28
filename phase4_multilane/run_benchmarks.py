"""Phase 4 multi-lane benchmark: natural MOBIL lane changes.

Compares human driving, Cloud Look-Ahead, and Resilient Cloud at 5% and 10%
autonomous cars, on 5 paired seeds (42-46). Lane changes are MOBIL decisions
between adjacent lanes. Cars keep their position along the road; nothing is
teleported into a gap.

The corridor is the Phase 4 core: 3 lanes, 2.0 km ring, 210 cars
(35 cars/km/lane). The default core size of 90 cars stays near free flow, so
this benchmark uses a denser setting where speeds drop and lane changes matter.
The on-ramp is off.

Measurement window: duration 300 s, warmup 80 s. Metrics after warmup:
- throughput_vph = (n_cars / road_length_m) * mean_speed_mps * 3600
- hard_brake_events: a car's realized acceleration crosses below -2.0 m/s^2
- natural_cutins: a main-lane MOBIL change that puts the car in front of an
  existing follower on the target lane
- natural_cutins_ahead_of_av: those cut-ins whose new follower is an AV
- natural_cutin_rate_per_h: natural_cutins / measured hours

Writes:
- phase4_multilane/results/phase4_benchmarks.csv
- phase4_multilane/results/phase4_summary.json
- phase4_multilane/results/phase4_spacetime_seed42.npz
- phase4_multilane/results/phase4_spacetime_seed46.npz
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
import pandas as pd

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from bench_stats import mean_ci95, paired_diff_ci95
from phase2_sim.highway_env import DRIVER_PARAM_MODES
from phase3_resilient.controllers import ResilientConfig
from phase4_multilane.controllers import MULTILANE_CONTROLLERS, MultiLaneAVHook, assign_avs
from phase4_multilane.corridor import MultiLaneConfig, MultiLaneSim

RESULTS_DIR = Path(__file__).resolve().parent / "results"
SEEDS = (42, 43, 44, 45, 46)
PENETRATIONS = (0.05, 0.10)
AV_CONTROLLERS = ("cloud_lookahead", "resilient_cloud")

N_LANES = 3
N_CARS = 210
ROAD_LENGTH_M = 2000.0
DURATION_S = 300.0
WARMUP_S = 80.0
HARD_BRAKE_THRESHOLD = -2.0
TAU_CLOUD_S = 2.0
# Seed 42 is a typical run. Seed 46 is the run where Resilient Cloud at 10% AV
# has its worst lane-change churn, so both are saved for the spacetime figure.
SPACETIME_SEEDS = (42, 46)
SPACETIME_PANELS = (("human", 0.0), ("cloud_lookahead", 0.10), ("resilient_cloud", 0.10))
RECORD_STRIDE = 10

METRIC_COLS = [
    "mean_speed_kmh",
    "speed_std_kmh",
    "throughput_vph",
    "hard_brake_events",
    "natural_cutins",
    "natural_cutins_ahead_of_av",
    "natural_cutin_rate_per_h",
    "lane_changes",
    "min_gap_m",
    "collisions",
    "cutin_detections",
]
PAIRED_METRICS = (
    "throughput_vph",
    "hard_brake_events",
    "natural_cutins",
    "natural_cutin_rate_per_h",
    "mean_speed_kmh",
)

Job = Tuple[str, float, int]


def benchmark_config(
    seed: int,
    duration_s: float = DURATION_S,
    driver_params: str = "default",
) -> MultiLaneConfig:
    return MultiLaneConfig(
        n_lanes=N_LANES,
        n_cars=N_CARS,
        road_length_m=ROAD_LENGTH_M,
        duration_s=duration_s,
        seed=seed,
        onramp_enabled=False,
        driver_params=driver_params,
    )


def build_jobs(seeds: Tuple[int, ...] = SEEDS) -> List[Job]:
    jobs: List[Job] = []
    for seed in seeds:
        jobs.append(("human", 0.0, seed))
        for pen in PENETRATIONS:
            for ctrl in AV_CONTROLLERS:
                jobs.append((ctrl, pen, seed))
    return jobs


def _new_follower(sim: MultiLaneSim, car: int, lane: int) -> Optional[int]:
    _leader, follower, _gf, _gr = sim.leader_follower(car, lane)
    if follower is None or follower == car:
        return None
    return int(follower)


def simulate_run(
    controller: str,
    penetration_rate: float,
    seed: int,
    duration_s: float = DURATION_S,
    warmup_s: float = WARMUP_S,
    record: bool = False,
    driver_params: str = "default",
    resilient_cfg: Optional[ResilientConfig] = None,
) -> Tuple[Dict[str, object], Optional[Dict[str, np.ndarray]]]:
    """Step the multi-lane simulator and measure the post-warmup window."""
    if controller not in MULTILANE_CONTROLLERS:
        raise ValueError(f"Unknown controller {controller!r}")
    cfg = benchmark_config(seed, duration_s=duration_s, driver_params=driver_params)
    hook = (
        None
        if controller == "human"
        else MultiLaneAVHook(controller, tau_cloud_s=TAU_CLOUD_S, resilient_cfg=resilient_cfg)
    )
    sim = MultiLaneSim(cfg, controller=controller, accel_hook=hook)
    pen_eff = 0.0 if controller == "human" else penetration_rate
    assign_avs(sim, controller, pen_eff)

    n_steps = int(round(cfg.duration_s / cfg.dt))
    warmup_steps = int(round(warmup_s / cfg.dt))
    was_hard = np.zeros(cfg.n_cars, dtype=bool)
    hard_brakes = 0
    speed_sum = 0.0
    speed_sq_sum = 0.0
    meas_steps = 0
    natural_cutins = 0
    cutins_ahead_of_av = 0
    lane_changes_measured = 0
    log_seen = 0
    min_gap = float("inf")

    t_hist: List[float] = []
    x_hist: List[np.ndarray] = []
    v_hist: List[np.ndarray] = []
    lane_hist: List[np.ndarray] = []

    for step in range(n_steps):
        v_before = sim.v.copy()
        sim.step()
        realized_a = (sim.v - v_before) / cfg.dt

        new_events = sim.lane_change_log[log_seen:]
        log_seen = len(sim.lane_change_log)
        measured = step >= warmup_steps
        if measured:
            meas_steps += 1
            mean_v = float(np.mean(sim.v))
            speed_sum += mean_v
            speed_sq_sum += float(np.mean(sim.v * sim.v))
            is_hb = realized_a < HARD_BRAKE_THRESHOLD
            hard_brakes += int(np.sum(is_hb & (~was_hard)))
            was_hard = is_hb
            min_gap = min(min_gap, float(sim.min_gap_m))
            for _t, car_id, old_lane, new_lane in new_events:
                lane_changes_measured += 1
                if old_lane >= cfg.n_lanes or new_lane >= cfg.n_lanes:
                    continue
                follower = _new_follower(sim, int(car_id), int(new_lane))
                if follower is None:
                    continue
                natural_cutins += 1
                if bool(sim.is_av[follower]):
                    cutins_ahead_of_av += 1
        else:
            was_hard = realized_a < HARD_BRAKE_THRESHOLD

        if record and step % RECORD_STRIDE == 0:
            t_hist.append(float(sim.t))
            x_hist.append(sim.x.copy())
            v_hist.append(sim.v.copy())
            lane_hist.append(sim.lane.copy())

    mean_v_mps = speed_sum / max(meas_steps, 1)
    var = max(0.0, speed_sq_sum / max(meas_steps, 1) - mean_v_mps * mean_v_mps)
    density = cfg.n_cars / cfg.road_length_m
    throughput = float(density * mean_v_mps * 3600.0)
    measured_hours = (meas_steps * cfg.dt) / 3600.0
    cutin_rate = float(natural_cutins / measured_hours) if measured_hours > 0 else float("nan")

    detections = 0.0
    if hook is not None and hook.resilient is not None:
        detections = float(hook.resilient.cutin_detections)

    row: Dict[str, object] = {
        "controller": controller,
        "penetration_pct": 0.0 if controller == "human" else round(pen_eff * 100.0, 1),
        "seed": int(seed),
        "n_lanes": int(cfg.n_lanes),
        "n_cars": int(cfg.n_cars),
        "n_av": int(np.sum(sim.is_av)),
        "duration_s": float(cfg.duration_s),
        "warmup_s": float(warmup_s),
        "mean_speed_kmh": float(mean_v_mps * 3.6),
        "speed_std_kmh": float(np.sqrt(var) * 3.6),
        "throughput_vph": throughput,
        "hard_brake_events": float(hard_brakes),
        "natural_cutins": float(natural_cutins),
        "natural_cutins_ahead_of_av": float(cutins_ahead_of_av),
        "natural_cutin_rate_per_h": cutin_rate,
        "lane_changes": float(lane_changes_measured),
        "lane_changes_total": float(sim.lane_changes),
        "min_gap_m": float(min_gap if np.isfinite(min_gap) else sim.min_gap_m),
        "collisions": float(sim.collisions),
        "cutin_detections": detections,
    }
    traj = None
    if record:
        traj = {
            "t": np.asarray(t_hist),
            "x": np.asarray(x_hist),
            "v": np.asarray(v_hist),
            "lane": np.asarray(lane_hist),
            "is_av": sim.is_av.copy(),
            "ids": sim.ids.copy(),
        }
    return row, traj


def _wants_record(job: Job) -> bool:
    controller, pen, seed = job
    return seed in SPACETIME_SEEDS and (controller, pen) in SPACETIME_PANELS


def _run_job(job: Job, driver_params: str = "default") -> Tuple[Dict[str, object], Optional[Dict[str, np.ndarray]]]:
    controller, pen, seed = job
    return simulate_run(controller, pen, seed, record=_wants_record(job), driver_params=driver_params)


def aggregate(df: pd.DataFrame) -> List[Dict[str, object]]:
    rows: List[Dict[str, object]] = []
    for (ctrl, pen), g in df.groupby(["controller", "penetration_pct"], sort=False):
        rec: Dict[str, object] = {
            "controller": ctrl,
            "penetration_pct": float(pen),
            "n_seeds": int(len(g)),
        }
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


def paired_comparisons(df: pd.DataFrame) -> List[Dict[str, object]]:
    rows: List[Dict[str, object]] = []
    human = df[df["controller"] == "human"]
    for pen in (5.0, 10.0):
        cloud = df[(df["controller"] == "cloud_lookahead") & (df["penetration_pct"] == pen)]
        res = df[(df["controller"] == "resilient_cloud") & (df["penetration_pct"] == pen)]
        pairs = (
            ("resilient_cloud", res, "cloud_lookahead", cloud),
            ("resilient_cloud", res, "human", human),
            ("cloud_lookahead", cloud, "human", human),
        )
        for ctrl, a, ref_name, b in pairs:
            for metric in PAIRED_METRICS:
                d = paired_diff_ci95(_by_seed(a, metric), _by_seed(b, metric))
                rec: Dict[str, object] = {
                    "controller": ctrl,
                    "reference": ref_name,
                    "penetration_pct": pen,
                    "metric": metric,
                }
                for k, v in d.items():
                    rec[k] = round(v, 3) if isinstance(v, float) else v
                rows.append(rec)
    return rows


def phase3_reference() -> Dict[str, object]:
    """Load the published Phase 3 1D cut-in-on means, if the file is present."""
    path = REPO_ROOT / "phase3_resilient" / "results" / "phase3_summary.json"
    if not path.exists():
        return {}
    data = json.loads(path.read_text())
    groups = data.get("aggregates") or data.get("main") or data.get("summary") or []
    if isinstance(data, dict) and not groups:
        for key, val in data.items():
            if isinstance(val, list) and val and isinstance(val[0], dict) and "throughput_vph_mean" in val[0]:
                groups = val
                break
    picked = []
    for g in groups:
        if not isinstance(g, dict):
            continue
        if g.get("experiment", "main") != "main":
            continue
        if g.get("cutins_enabled") is not True:
            continue
        if g.get("controller") not in ("human", "cloud_lookahead", "resilient_cloud"):
            continue
        picked.append({
            "controller": g.get("controller"),
            "penetration_pct": g.get("penetration_pct"),
            "n_seeds": g.get("n_seeds"),
            "throughput_vph_mean": g.get("throughput_vph_mean"),
            "hard_brake_events_mean": g.get("hard_brake_events_mean"),
            "cutin_events_mean": g.get("cutin_events_mean"),
        })
    return {
        "source": "phase3_resilient/results/phase3_summary.json",
        "note": "Phase 3 numbers are the 1D loop with teleported cut-ins, cut-ins ON, 30 paired seeds. They are not the same experiment as this multi-lane MOBIL benchmark.",
        "cutins_on": picked,
    }


def run_benchmarks(
    out_dir: Path = RESULTS_DIR,
    seeds: Tuple[int, ...] = SEEDS,
    workers: int = 0,
    driver_params: str = "default",
) -> Dict[str, object]:
    t0 = time.time()
    out_dir.mkdir(parents=True, exist_ok=True)
    jobs = build_jobs(seeds)
    worker_fn = partial(_run_job, driver_params=driver_params)
    if workers == 1 or len(jobs) == 1:
        outputs = [worker_fn(job) for job in jobs]
    else:
        n_workers = workers if workers > 0 else None
        with ProcessPoolExecutor(max_workers=n_workers) as pool:
            outputs = list(pool.map(worker_fn, jobs))
    rows = [row for row, _traj in outputs]
    df = pd.DataFrame(rows)
    df = df.sort_values(["controller", "penetration_pct", "seed"]).reset_index(drop=True)
    csv_path = out_dir / "phase4_benchmarks.csv"
    df.to_csv(csv_path, index=False)

    # Spacetime trajectories come from the same benchmark runs (no reruns).
    for seed in SPACETIME_SEEDS:
        spacetime: Dict[str, np.ndarray] = {}
        for job, (_row, traj) in zip(jobs, outputs):
            controller, pen, job_seed = job
            if job_seed != seed or traj is None:
                continue
            prefix = controller if controller == "human" else f"{controller}_10"
            for key, arr in traj.items():
                if key in ("x", "v"):
                    arr = arr.astype(np.float32)
                elif key == "lane":
                    arr = arr.astype(np.int8)
                spacetime[f"{prefix}__{key}"] = arr
        if spacetime:
            np.savez_compressed(out_dir / f"phase4_spacetime_seed{seed}.npz", **spacetime)

    summary = {
        "phase": 4,
        "description": "Multi-lane MOBIL benchmark of human, cloud_lookahead, and resilient_cloud.",
        "seeds": list(seeds),
        "n_seeds": len(seeds),
        "n_runs": int(len(df)),
        "scenario": {
            "n_lanes": N_LANES,
            "n_cars": N_CARS,
            "road_length_m": ROAD_LENGTH_M,
            "density_veh_per_km_per_lane": round(N_CARS / N_LANES / (ROAD_LENGTH_M / 1000.0), 3),
            "duration_s": DURATION_S,
            "warmup_s": WARMUP_S,
            "tau_cloud_s": TAU_CLOUD_S,
            "onramp_enabled": False,
            "lane_changes": "natural MOBIL between adjacent main lanes",
            "hard_brake_threshold_mps2": HARD_BRAKE_THRESHOLD,
        },
        "metric_notes": {
            "throughput_vph": "Road throughput = (n_cars / road_length_m) * mean speed. On this closed ring it is proportional to mean speed.",
            "hard_brake_events": "Count of cars whose realized acceleration crosses below -2.0 m/s^2 during the measurement window.",
            "natural_cutins": "MOBIL lane changes between main lanes, after warmup, that place the changing car in front of an existing follower.",
            "natural_cutin_rate_per_h": "natural_cutins divided by measured hours.",
            "statistics": "Means use 5 paired seeds and two-sided 95% Student-t intervals. Five seeds is a small sample.",
        },
        "aggregates": aggregate(df),
        "paired_differences": paired_comparisons(df),
        "phase3_1d_reference": phase3_reference(),
        "elapsed_s": round(time.time() - t0, 2),
        "collisions_total": int(df["collisions"].sum()),
    }
    json_path = out_dir / "phase4_summary.json"
    json_path.write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Run the Phase 4 multi-lane MOBIL benchmark.")
    parser.add_argument("--out", type=Path, default=RESULTS_DIR)
    parser.add_argument("--workers", type=int, default=0)
    parser.add_argument("--seeds", type=int, nargs="*", default=None)
    parser.add_argument(
        "--driver-params",
        choices=DRIVER_PARAM_MODES,
        default="default",
        help="Human IDM parameter set: 'default' (hand-picked) or 'calibrated' (NGSIM US-101).",
    )
    args = parser.parse_args()
    seeds = tuple(args.seeds) if args.seeds else SEEDS
    summary = run_benchmarks(args.out, seeds=seeds, workers=args.workers, driver_params=args.driver_params)
    print(json.dumps({
        "n_runs": summary["n_runs"],
        "elapsed_s": summary["elapsed_s"],
        "collisions_total": summary["collisions_total"],
        "aggregates": [
            {
                "controller": a["controller"],
                "penetration_pct": a["penetration_pct"],
                "throughput_vph_mean": a["throughput_vph_mean"],
                "hard_brake_events_mean": a["hard_brake_events_mean"],
                "natural_cutins_mean": a["natural_cutins_mean"],
                "natural_cutin_rate_per_h_mean": a["natural_cutin_rate_per_h_mean"],
            }
            for a in summary["aggregates"]
        ],
    }, indent=2))


if __name__ == "__main__":
    main()
