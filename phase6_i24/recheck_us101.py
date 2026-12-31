"""Recheck US-101 real (15 lane-periods) and simulated (30 cal + 30 def) wave speeds.

Compares ``phase5_trajectories.wave_validation.measure_waves`` and
``phase6_i24.wave_estimator.estimate_wave_speed_integer_lag`` on the **exact
same** grids (uninterpolated raw speed grids for both, plus reporting the old
method on ``bin_trajectories_to_grid`` as a reference matching
``results/phase5/wave_validation.csv``).

Reads ``data/raw/ngsim_us101.csv`` in chunks with only the required columns so
peak memory stays modest. Does not modify any README, paper, or old results.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import os
from pathlib import Path
import sys
from typing import Any

import numpy as np
import pandas as pd

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase2_sim.highway_env import CorridorConfig, run_simulation
from phase5_trajectories.loader import (
    DEFAULT_RAW,
    DT_S as TRAJ_DT_S,
    FT_TO_M,
    MAINLINE_LANES,
    SMOOTHING_T_S,
    central_derivatives,
)
from phase5_trajectories.wave_validation import (
    DEFAULT_DT_S,
    DEFAULT_DX_M,
    SIM_DURATION_S,
    SIM_ROAD_LENGTH_M,
    SIM_SEEDS,
    SIM_WARMUP_S,
    US101_PERIOD_NAMES,
    US101_T_MARGIN_S,
    US101_X_MAX_M,
    US101_X_MIN_M,
    bin_trajectories_to_grid,
    measure_waves,
    summarize_ci,
)
from phase6_i24.loader import fast_sema_smooth
from phase6_i24.wave_estimator import estimate_wave_speed_integer_lag

RESULTS_DIR = REPO_ROOT / "results" / "phase6_i24"
SIM_OUT = RESULTS_DIR / "_tmp_us101_sim_v2.json"
FINAL_OUT = RESULTS_DIR / "us101_wave_recheck.json"

US101_MIN_DIST_M = 100.0
US101_MAX_DIST_M = 400.0
NGSIM_USECOLS = ["vehicle_id", "frame_id", "global_time", "local_y", "lane_id"]


def _raw_uninterp_grid(
    t_s: np.ndarray,
    x_m: np.ndarray,
    v_mps: np.ndarray,
    dt_s: float,
    dx_m: float,
    t_min: float,
    t_max: float,
    x_min: float,
    x_max: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Bin observations without any interpolation; returns (speed_mps, obs_mask)."""
    nt = int(np.floor((t_max - t_min) / dt_s))
    nx = int(np.floor((x_max - x_min) / dx_m))
    ti = np.floor((t_s - t_min) / dt_s).astype(int)
    xi = np.floor((x_m - x_min) / dx_m).astype(int)
    m = (ti >= 0) & (ti < nt) & (xi >= 0) & (xi < nx) & np.isfinite(v_mps)
    flat = ti[m] * nx + xi[m]
    sums = np.bincount(flat, weights=v_mps[m], minlength=nt * nx).reshape(nt, nx)
    cnts = np.bincount(flat, minlength=nt * nx).reshape(nt, nx)
    obs = cnts > 0
    grid = np.full((nt, nx), np.nan, dtype=np.float64)
    grid[obs] = sums[obs] / cnts[obs]
    return grid, obs


def _load_us101_chunked(raw_path: Path, chunksize: int = 500_000) -> pd.DataFrame:
    """Read only needed NGSIM US-101 columns in chunks, drop exact dupes, add smoothed kinematics."""
    parts = []
    for chunk in pd.read_csv(raw_path, usecols=NGSIM_USECOLS, chunksize=chunksize):
        chunk = chunk.drop_duplicates()
        parts.append(chunk)
    df = pd.concat(parts, ignore_index=True).drop_duplicates().copy()
    clock = df["global_time"] - 100 * df["frame_id"]
    origins = sorted(clock.unique())
    period_of = {o: i + 1 for i, o in enumerate(origins)}
    df["period"] = clock.map(period_of).astype(np.int8)
    df = df.sort_values(["period", "vehicle_id", "global_time"]).reset_index(drop=True)
    df["y_m"] = df["local_y"] * FT_TO_M
    t0 = df.groupby("period")["global_time"].transform("min")
    df["t_s"] = (df["global_time"] - t0) / 1000.0

    n = len(df)
    y_sm = np.full(n, np.nan, dtype=np.float64)
    v_sm = np.full(n, np.nan, dtype=np.float64)
    y_all = df["y_m"].to_numpy()
    for _, idx in df.groupby(["period", "vehicle_id"], sort=False).indices.items():
        y = y_all[idx]
        ys = fast_sema_smooth(y, T=SMOOTHING_T_S, dt=TRAJ_DT_S)
        vs, _ = central_derivatives(ys, dt=TRAJ_DT_S)
        y_sm[idx] = ys
        v_sm[idx] = vs
    df["y_smooth_m"] = y_sm
    df["v_smooth_mps"] = v_sm
    return df[["period", "lane_id", "t_s", "y_smooth_m", "v_smooth_mps"]]


def _run_one_sim(args: tuple[int, int, str]) -> dict[str, Any]:
    seed, n_cars, mode = args
    cfg = CorridorConfig(
        n_cars=n_cars,
        road_length_m=SIM_ROAD_LENGTH_M,
        duration_s=SIM_DURATION_S,
        warmup_s=SIM_WARMUP_S,
        seed=seed,
        driver_params=mode,
    )
    res = run_simulation(cfg, controller="human", penetration_rate=0.0, record_trajectories=True, record_stride=1)
    mask = res.t_hist >= SIM_WARMUP_S
    t_flat = np.repeat(res.t_hist[mask], n_cars)
    x_flat = res.x_hist[mask].ravel()
    v_flat = res.v_hist[mask].ravel()

    # Exact same uninterpolated grid passed to BOTH old and new estimators!
    raw_grid, obs = _raw_uninterp_grid(
        t_flat, x_flat, v_flat,
        dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M,
        t_min=SIM_WARMUP_S, t_max=SIM_DURATION_S,
        x_min=0.0, x_max=SIM_ROAD_LENGTH_M,
    )
    cov = float(obs.mean())
    wm_same = measure_waves(raw_grid, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M, periodic=True, grid_coverage=cov)
    ne = estimate_wave_speed_integer_lag(
        raw_grid, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M,
        min_dist_m=US101_MIN_DIST_M, max_dist_m=US101_MAX_DIST_M,
        block_s=300.0, n_boot=50, seed=seed, observed_mask=obs,
    )
    # Also compute old measure_waves on bin_trajectories_to_grid (original pipeline reference)
    interp_grid, icov = bin_trajectories_to_grid(
        t_flat, x_flat, v_flat,
        dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M,
        x_min=0.0, x_max=SIM_ROAD_LENGTH_M,
        t_min=SIM_WARMUP_S, t_max=SIM_DURATION_S,
    )
    wm_interp = measure_waves(interp_grid, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M, periodic=True, grid_coverage=icov)
    return {
        "seed": int(seed),
        "mode": mode,
        "coverage": round(cov, 4),
        "old_same_grid_kmh": wm_same.wave_speed_kmh,
        "old_same_grid_r": round(wm_same.wave_corr_peak, 4),
        "old_interp_ref_kmh": wm_interp.wave_speed_kmh,
        "new_kmh": ne.wave_speed_kmh,
        "new_raw_kmh": ne.raw_wave_speed_kmh,
        "new_ci95_low": round(ne.ci95_low_kmh, 3) if np.isfinite(ne.ci95_low_kmh) else None,
        "new_ci95_high": round(ne.ci95_high_kmh, 3) if np.isfinite(ne.ci95_high_kmh) else None,
        "new_r": round(ne.mean_corr_peak, 4) if np.isfinite(ne.mean_corr_peak) else None,
        "new_r2": round(ne.fit_r2, 4) if np.isfinite(ne.fit_r2) else None,
        "new_n_used": ne.n_distances_used,
    }


def run_sims() -> dict[str, Any]:
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    n_workers = min(8, max(1, (os.cpu_count() or 2) - 1))
    out: dict[str, Any] = {}
    with ProcessPoolExecutor(max_workers=n_workers) as pool:
        for mode in ("calibrated", "default"):
            print(f"[recheck_us101] Running 30 seeds for sim_{mode}_50 (same uninterp grid for old & new)...", flush=True)
            tasks = [(int(s), 100, mode) for s in SIM_SEEDS]
            recs = list(pool.map(_run_one_sim, tasks))
            out[f"sim_{mode}_50"] = {
                "old_same_grid": summarize_ci(r["old_same_grid_kmh"] for r in recs),
                "old_interp_ref": summarize_ci(r["old_interp_ref_kmh"] for r in recs),
                "new_same_grid_100_400m": summarize_ci(r["new_kmh"] for r in recs),
                "mean_r": summarize_ci(r["new_r"] for r in recs),
                "mean_r2": summarize_ci(r["new_r2"] for r in recs),
                "mean_coverage": summarize_ci(r["coverage"] for r in recs),
                "records": recs,
            }
            s_old = out[f"sim_{mode}_50"]["old_same_grid"]
            s_ref = out[f"sim_{mode}_50"]["old_interp_ref"]
            s_new = out[f"sim_{mode}_50"]["new_same_grid_100_400m"]
            print(
                f"  old(same)={s_old['mean']:.2f}+/-{s_old['ci95_half']:.2f} | "
                f"old(interp)={s_ref['mean']:.2f}+/-{s_ref['ci95_half']:.2f} | "
                f"new={s_new['mean']:.2f}+/-{s_new['ci95_half']:.2f} km/h",
                flush=True,
            )
    SIM_OUT.write_text(json.dumps(out, indent=2) + "\n")
    return out


def run_real(raw_path: Path = DEFAULT_RAW) -> dict[str, Any]:
    print(f"[recheck_us101] Loading NGSIM US-101 in chunks (only needed columns)...", flush=True)
    df = _load_us101_chunked(raw_path)
    lane_period_recs: list[dict[str, Any]] = []
    for period in sorted(df["period"].unique()):
        mp = df[(df["period"] == period) & (df["lane_id"].isin(MAINLINE_LANES))]
        t0 = float(mp["t_s"].min()) + US101_T_MARGIN_S
        t1 = float(mp["t_s"].max()) - US101_T_MARGIN_S
        for lane in MAINLINE_LANES:
            ml = mp[mp["lane_id"] == lane]
            t_arr = ml["t_s"].to_numpy()
            x_arr = ml["y_smooth_m"].to_numpy()
            v_arr = ml["v_smooth_mps"].to_numpy()

            # Exact same uninterpolated grid passed to BOTH old and new estimators!
            raw_grid, obs = _raw_uninterp_grid(
                t_arr, x_arr, v_arr,
                dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M,
                t_min=t0, t_max=t1, x_min=US101_X_MIN_M, x_max=US101_X_MAX_M,
            )
            cov = float(obs.mean())
            wm_same = measure_waves(raw_grid, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M, periodic=False, grid_coverage=cov)
            ne = estimate_wave_speed_integer_lag(
                raw_grid, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M,
                min_dist_m=US101_MIN_DIST_M, max_dist_m=US101_MAX_DIST_M,
                block_s=150.0, n_boot=200, seed=100 * int(period) + int(lane),
                observed_mask=obs,
            )
            # Also reference old measure_waves on bin_trajectories_to_grid (original pipeline)
            interp_grid, icov = bin_trajectories_to_grid(
                t_arr, x_arr, v_arr,
                dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M,
                x_min=US101_X_MIN_M, x_max=US101_X_MAX_M,
                t_min=t0, t_max=t1,
            )
            wm_interp = measure_waves(interp_grid, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M, periodic=False, grid_coverage=icov)
            lane_period_recs.append({
                "period": int(period),
                "period_label": US101_PERIOD_NAMES.get(int(period), f"Period {period}"),
                "lane": int(lane),
                "coverage": round(cov, 4),
                "old_same_grid_kmh": wm_same.wave_speed_kmh,
                "old_same_grid_raw_kmh": wm_same.raw_wave_speed_kmh,
                "old_same_grid_r": round(wm_same.wave_corr_peak, 4),
                "old_interp_ref_kmh": wm_interp.wave_speed_kmh,
                "new_detected": ne.wave_detected,
                "new_kmh": ne.wave_speed_kmh,
                "new_raw_kmh": ne.raw_wave_speed_kmh,
                "new_ci95_low": round(ne.ci95_low_kmh, 3) if np.isfinite(ne.ci95_low_kmh) else None,
                "new_ci95_high": round(ne.ci95_high_kmh, 3) if np.isfinite(ne.ci95_high_kmh) else None,
                "new_ci95_half": round(ne.ci95_half_kmh, 3) if np.isfinite(ne.ci95_half_kmh) else None,
                "new_r": round(ne.mean_corr_peak, 4) if np.isfinite(ne.mean_corr_peak) else None,
                "new_r2": round(ne.fit_r2, 4) if np.isfinite(ne.fit_r2) else None,
                "new_n_used": ne.n_distances_used,
                "new_n_total": ne.n_distances_total,
            })

    by_period = {}
    for p in (1, 2, 3):
        pr = [r for r in lane_period_recs if r["period"] == p]
        by_period[f"period_{p}"] = {
            "label": US101_PERIOD_NAMES[p],
            "old_same_grid": summarize_ci(r["old_same_grid_kmh"] for r in pr),
            "old_interp_ref": summarize_ci(r["old_interp_ref_kmh"] for r in pr),
            "new_same_grid_100_400m": summarize_ci(r["new_kmh"] for r in pr),
        }
    return {
        "overall": {
            "old_same_grid": summarize_ci(r["old_same_grid_kmh"] for r in lane_period_recs),
            "old_interp_ref": summarize_ci(r["old_interp_ref_kmh"] for r in lane_period_recs),
            "new_same_grid_100_400m": summarize_ci(r["new_kmh"] for r in lane_period_recs),
        },
        "by_period": by_period,
        "lane_period_records": lane_period_recs,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--sim-only", action="store_true")
    parser.add_argument("--reuse-sim", action="store_true")
    parser.add_argument("--raw-path", type=Path, default=DEFAULT_RAW)
    args = parser.parse_args(argv)

    if args.sim_only:
        run_sims()
        return 0

    sims = json.loads(SIM_OUT.read_text()) if (args.reuse_sim and SIM_OUT.exists()) else run_sims()
    real = run_real(args.raw_path)

    def _pct_diff(sim_m, real_m):
        return round(100.0 * abs(sim_m - real_m) / abs(real_m), 2) if (sim_m is not None and real_m) else None

    p3 = real["by_period"]["period_3"]
    cal = sims["sim_calibrated_50"]
    dfm = sims["sim_default_50"]

    summary = {
        "old_same_grid": {
            "real_p3": p3["old_same_grid"],
            "sim_cal_50": cal["old_same_grid"],
            "sim_def_50": dfm["old_same_grid"],
            "pct_diff_cal_vs_p3": _pct_diff(cal["old_same_grid"]["mean"], p3["old_same_grid"]["mean"]),
            "pct_diff_def_vs_p3": _pct_diff(dfm["old_same_grid"]["mean"], p3["old_same_grid"]["mean"]),
        },
        "old_interp_ref": {
            "real_p3": p3["old_interp_ref"],
            "sim_cal_50": cal["old_interp_ref"],
            "sim_def_50": dfm["old_interp_ref"],
            "pct_diff_cal_vs_p3": _pct_diff(cal["old_interp_ref"]["mean"], p3["old_interp_ref"]["mean"]),
            "pct_diff_def_vs_p3": _pct_diff(dfm["old_interp_ref"]["mean"], p3["old_interp_ref"]["mean"]),
        },
        "new_same_grid_100_400m": {
            "real_p3": p3["new_same_grid_100_400m"],
            "sim_cal_50": cal["new_same_grid_100_400m"],
            "sim_def_50": dfm["new_same_grid_100_400m"],
            "pct_diff_cal_vs_p3": _pct_diff(cal["new_same_grid_100_400m"]["mean"], p3["new_same_grid_100_400m"]["mean"]),
            "pct_diff_def_vs_p3": _pct_diff(dfm["new_same_grid_100_400m"]["mean"], p3["new_same_grid_100_400m"]["mean"]),
            "cal_matches_within_4pct": bool(
                (_pct_diff(cal["new_same_grid_100_400m"]["mean"], p3["new_same_grid_100_400m"]["mean"]) or 999.0) <= 4.0
            ),
        },
    }
    payload = {
        "estimator": {
            "name": "estimate_wave_speed_integer_lag",
            "min_dist_m": US101_MIN_DIST_M,
            "max_dist_m": US101_MAX_DIST_M,
            "dt_s": DEFAULT_DT_S,
            "dx_m": DEFAULT_DX_M,
            "note": "Exact masked integer-lag correlation with per-location demeaning and lobe-based peak selection; zero spatial interpolation.",
        },
        "comparison_period3_vs_sims": summary,
        "real_us101": real,
        "simulations": sims,
    }
    FINAL_OUT.write_text(json.dumps(payload, indent=2) + "\n")
    print(f"[recheck_us101] Wrote {FINAL_OUT}", flush=True)
    print(json.dumps(summary["new_same_grid_100_400m"], indent=2), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
