"""Part A2: Rerun bottleneck wave speeds with the unbiased v2 estimator.

Reruns the exact same seeds (42..71) and settings for:
  - 1-lane on-ramp bottleneck (High merge 480 veh/h, Medium merge 300 veh/h)
  - 2-lane MOBIL on-ramp bottleneck (1,650 veh/h/lane + 480 veh/h ramp)
and compares old measure_waves vs new estimate_wave_speed_integer_lag on the
exact same uninterpolated speed grids (plus old interpolated reference).

Saves to ``results/phase6_i24/a2_wave_speed_reruns.json``.
"""

from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
import json
import os
from pathlib import Path
import sys
from typing import Any

import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase2_sim.highway_env import load_calibrated_driver_bank
from phase5_trajectories.bottleneck_us101_sanity import MATCHED_WINDOW_M
from phase5_trajectories.open_road_bottleneck import BottleneckConfig, SEEDS, simulate_bottleneck
from phase5_trajectories.open_road_bottleneck_2lane import Bottleneck2LaneConfig, simulate_bottleneck_2lane
from phase5_trajectories.wave_validation import (
    DEFAULT_DT_S,
    DEFAULT_DX_M,
    bin_trajectories_to_grid,
    measure_waves,
    summarize_ci,
)
from phase6_i24.recheck_us101 import _raw_uninterp_grid
from phase6_i24.wave_estimator import estimate_wave_speed_integer_lag

OUT_JSON = REPO_ROOT / "results" / "phase6_i24" / "a2_wave_speed_reruns.json"


def _init_worker() -> None:
    load_calibrated_driver_bank()


def _eval_window(t_s, x_m, v_mps, x_min, x_max, t_min, t_max, min_d, max_d, seed):
    raw_g, obs = _raw_uninterp_grid(t_s, x_m, v_mps, DEFAULT_DT_S, DEFAULT_DX_M, t_min, t_max, x_min, x_max)
    cov = float(obs.mean())
    interp_g, icov = bin_trajectories_to_grid(t_s, x_m, v_mps, DEFAULT_DT_S, DEFAULT_DX_M, x_min, x_max, t_min, t_max)
    wm_interp = measure_waves(interp_g, DEFAULT_DT_S, DEFAULT_DX_M, periodic=False, grid_coverage=icov)
    ne = estimate_wave_speed_integer_lag(
        raw_g, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M,
        min_dist_m=min_d, max_dist_m=max_d,
        block_s=120.0, n_boot=50, seed=seed, observed_mask=obs,
    )
    return {
        "old_interp_kmh": wm_interp.wave_speed_kmh,
        "old_interp_detected": wm_interp.wave_detected,
        "new_kmh": ne.wave_speed_kmh,
        "new_raw_kmh": ne.raw_wave_speed_kmh,
        "new_detected": ne.wave_detected,
        "new_r": round(ne.mean_corr_peak, 4) if np.isfinite(ne.mean_corr_peak) else None,
        "new_r2": round(ne.fit_r2, 4) if np.isfinite(ne.fit_r2) else None,
        "coverage": round(cov, 4),
    }


def _run_job(job: tuple[str, int]) -> dict[str, Any]:
    kind, seed = job
    if kind == "1lane_high":
        cfg = BottleneckConfig(ramp_inflow_veh_h=480.0)
        res = simulate_bottleneck(cfg, seed, condition="human", penetration=0.0, controller="human", merge_rate_label="high", record_upstream_grid=True)
        merge_x, w_s, t_s_end = cfg.merge_x_m, cfg.warmup_s, cfg.total_s
    elif kind == "1lane_medium":
        cfg = BottleneckConfig(ramp_inflow_veh_h=300.0)
        res = simulate_bottleneck(cfg, seed, condition="human", penetration=0.0, controller="human", merge_rate_label="medium", record_upstream_grid=True)
        merge_x, w_s, t_s_end = cfg.merge_x_m, cfg.warmup_s, cfg.total_s
    elif kind == "2lane_high":
        cfg2 = Bottleneck2LaneConfig(mainline_inflow_per_lane_veh_h=1650.0, ramp_inflow_veh_h=480.0)
        res = simulate_bottleneck_2lane(cfg2, seed, condition="human", penetration=0.0, controller="human", record_upstream_grid=True)
        merge_x, w_s, t_s_end = cfg2.merge_x_m, cfg2.warmup_s, cfg2.total_s
    else:
        raise ValueError(kind)

    assert res.upstream_samples is not None
    ts, xm, vm = res.upstream_samples
    full = _eval_window(ts, xm, vm, 0.0, merge_x, w_s, t_s_end, 300.0, 1200.0, seed)
    match = _eval_window(ts, xm, vm, merge_x - MATCHED_WINDOW_M, merge_x, w_s, t_s_end, 100.0, 400.0, seed + 1000)
    return {"kind": kind, "seed": int(seed), "full_3km": full, "match_560m": match}


def main() -> int:
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    n_workers = min(8, max(1, (os.cpu_count() or 2) - 1))
    summary: dict[str, Any] = {}
    with ProcessPoolExecutor(max_workers=n_workers, initializer=_init_worker) as pool:
        for kind in ("1lane_high", "1lane_medium", "2lane_high"):
            print(f"[A2] Running {kind} (30 seeds)...", flush=True)
            recs = list(pool.map(_run_job, [(kind, int(s)) for s in SEEDS]))
            summary[kind] = {
                "full_3km": {
                    "old_interp": summarize_ci(r["full_3km"]["old_interp_kmh"] for r in recs),
                    "new_v2_300_1200m": summarize_ci(r["full_3km"]["new_kmh"] for r in recs),
                },
                "match_560m": {
                    "old_interp": summarize_ci(r["match_560m"]["old_interp_kmh"] for r in recs),
                    "new_v2_100_400m": summarize_ci(r["match_560m"]["new_kmh"] for r in recs),
                },
                "records": recs,
            }
            for win, nkey in (("full_3km", "new_v2_300_1200m"), ("match_560m", "new_v2_100_400m")):
                so = summary[kind][win]["old_interp"]
                sn = summary[kind][win][nkey]
                print(
                    f"  {win:10s}: old={so['mean']} +/- {so['ci95_half']} (n={so['n']}) | "
                    f"new={sn['mean']} +/- {sn['ci95_half']} (n={sn['n']})",
                    flush=True,
                )

    us101 = json.loads((REPO_ROOT / "results" / "phase6_i24" / "us101_wave_recheck.json").read_text())
    payload = {
        "seeds": [int(SEEDS[0]), int(SEEDS[-1]), len(SEEDS)],
        "us101_all_15_new_v2": us101["real_us101"]["overall"]["new_same_grid_100_400m"],
        "us101_period3_new_v2": us101["real_us101"]["by_period"]["period_3"]["new_same_grid_100_400m"],
        "bottlenecks": summary,
    }
    OUT_JSON.write_text(json.dumps(payload, indent=2) + "\n")
    print(f"[A2] Wrote {OUT_JSON}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
