"""Part B (B1-B4): Diagnose why simulated waves are ~17% slower than real US-101/I-24.

Diagnose only — does NOT retune drivers, controllers, or old results.
Saves all outputs to ``results/phase6_i24/partb_diagnosis.json``.
"""

from __future__ import annotations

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

from phase2_sim.highway_env import (
    CorridorConfig,
    apply_safety_shield,
    load_calibrated_driver_bank,
    run_simulation,
)
from phase5_trajectories.loader import DEFAULT_RAW, FT_TO_M, MAINLINE_LANES, PASSENGER_CAR_CLASS, add_kinematics, load_raw
from phase5_trajectories.wave_validation import (
    DEFAULT_DT_S,
    DEFAULT_DX_M,
    SIM_DURATION_S,
    SIM_ROAD_LENGTH_M,
    SIM_SEEDS,
    SIM_WARMUP_S,
    summarize_ci,
)
from phase6_i24.recheck_us101 import _raw_uninterp_grid
from phase6_i24.wave_estimator import estimate_wave_speed_integer_lag

OUT_JSON = REPO_ROOT / "results" / "phase6_i24" / "partb_diagnosis.json"
CALIB_JSON = REPO_ROOT / "results" / "phase5" / "idm_calibrated.json"
US101_RECHECK_JSON = REPO_ROOT / "results" / "phase6_i24" / "us101_wave_recheck.json"


# ---------------------------------------------------------------- custom ring runner for B3 ablations
def _run_custom_ring(
    seed: int,
    n_cars: int,
    road_length_m: float,
    duration_s: float,
    warmup_s: float,
    bank_rows: np.ndarray,
    car_lengths: np.ndarray | float = 5.0,
    t_scale: float = 1.0,
    s0_scale: float = 1.0,
    homogeneous: bool = False,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Run all-human zero-delay IDM ring matching ``highway_env.run_simulation``."""
    rng = np.random.default_rng(seed)
    n = n_cars
    lead = (np.arange(n) + 1) % n

    if homogeneous:
        med = np.median(bank_rows, axis=0)
        v0 = np.full(n, med[0], dtype=float)
        T = np.full(n, med[1] * t_scale, dtype=float)
        s0 = np.full(n, med[2] * s0_scale, dtype=float)
        a_max = np.full(n, med[3], dtype=float)
        b = np.full(n, med[4], dtype=float)
    else:
        idx = rng.integers(0, len(bank_rows), size=n)
        chosen = bank_rows[idx]
        v0 = chosen[:, 0].astype(float).copy()
        T = chosen[:, 1].astype(float).copy() * t_scale
        s0 = chosen[:, 2].astype(float).copy() * s0_scale
        a_max = chosen[:, 3].astype(float).copy()
        b = chosen[:, 4].astype(float).copy()

    if np.isscalar(car_lengths):
        L_arr = np.full(n, float(car_lengths), dtype=float)
    else:
        cl = np.asarray(car_lengths, dtype=float)
        L_arr = cl[rng.integers(0, len(cl), size=n)].copy()

    cfg = CorridorConfig(n_cars=n, road_length_m=road_length_m, duration_s=duration_s, warmup_s=warmup_s, seed=seed)
    dt = cfg.dt
    # Equilibrium speed approximation for initial condition
    mean_gap = max(road_length_m / n - float(np.mean(L_arr)), 1.0)
    v_eq = float(np.clip((mean_gap - float(np.mean(s0))) / max(float(np.mean(T)), 0.2), 2.0, 28.0))
    x = np.linspace(0.0, road_length_m, n, endpoint=False)
    v = np.full(n, v_eq, dtype=float)
    v[0:3] = np.maximum(v[0:3] - cfg.perturb_drop_mps, 1.0)

    n_steps = int(round(duration_s / dt))
    t_list, x_list, v_list = [], [], []
    a_min_phys, a_max_phys = cfg.a_emergency_min, cfg.a_max_phys

    for step in range(n_steps):
        t = step * dt
        gap = (x[lead] - x) % road_length_m - L_arr[lead]
        safe_gap = np.maximum(gap, 0.25)
        v_lead = v[lead]
        dv = v - v_lead
        s_star = s0 + np.maximum(0.0, v * T + v * dv / (2.0 * np.sqrt(a_max * b)))
        a = a_max * (1.0 - (v / v0) ** 4.0 - (s_star / safe_gap) ** 2.0)
        a = np.clip(a, a_min_phys, a_max_phys)
        if cfg.human_noise_std > 0.0:
            a = a + rng.normal(0.0, cfg.human_noise_std, size=n)
        a = apply_safety_shield(a, v, gap, v_lead, dt, a_min_phys, a_max_phys)

        # Record at 10 Hz (identical to wave_validation.py)
        if t >= warmup_s:
            t_list.append(t)
            x_list.append(x.copy())
            v_list.append(v.copy())

        v_next = np.maximum(0.0, v + a * dt)
        x = (x + 0.5 * (v + v_next) * dt) % road_length_m
        v = v_next

    return np.asarray(t_list), np.asarray(x_list), np.asarray(v_list)


def _eval_ring_grid(t_hist, x_hist, v_hist, road_length_m, seed, x_min=0.0, x_max=None, t_min=None, t_max=None, min_d=100.0, max_d=400.0, drop_frac=0.0):
    if x_max is None:
        x_max = road_length_m
    if t_min is None:
        t_min = float(t_hist[0])
    if t_max is None:
        t_max = float(t_hist[-1]) + 0.1
    n_cars = x_hist.shape[1]
    t_flat = np.repeat(t_hist, n_cars)
    x_flat = x_hist.ravel()
    v_flat = v_hist.ravel()
    raw_g, obs = _raw_uninterp_grid(t_flat, x_flat, v_flat, DEFAULT_DT_S, DEFAULT_DX_M, t_min, t_max, x_min, x_max)
    if drop_frac > 0.0:
        rng = np.random.default_rng(seed + 999)
        keep = obs & (rng.random(obs.shape) >= drop_frac)
        raw_g = np.where(keep, raw_g, np.nan)
        obs = keep
    ne = estimate_wave_speed_integer_lag(
        raw_g, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M,
        min_dist_m=min_d, max_dist_m=max_d,
        block_s=min(300.0, max(60.0, (t_max - t_min) / 4.0)),
        n_boot=30, seed=seed, observed_mask=obs,
    )
    obs_v_kmh = raw_g[obs] * 3.6
    if obs_v_kmh.size > 0:
        p10, p90 = [float(z) for z in np.percentile(obs_v_kmh, [10, 90])]
        speed_drop = p90 - p10
        jam_frac = float(np.mean(obs_v_kmh < 20.0))
        mean_v = float(np.mean(obs_v_kmh))
    else:
        speed_drop = jam_frac = mean_v = float("nan")
    return {
        "wave_speed_kmh": ne.wave_speed_kmh,
        "raw_wave_speed_kmh": ne.raw_wave_speed_kmh,
        "wave_detected": ne.wave_detected,
        "r": ne.mean_corr_peak,
        "r2": ne.fit_r2,
        "speed_drop_kmh": speed_drop,
        "jam_fraction": jam_frac,
        "mean_speed_kmh": mean_v,
        "coverage": float(obs.mean()),
    }


def _b1_worker(seed: int) -> dict[str, Any]:
    cfg = CorridorConfig(
        n_cars=100, road_length_m=SIM_ROAD_LENGTH_M,
        duration_s=SIM_DURATION_S, warmup_s=SIM_WARMUP_S,
        seed=seed, driver_params="calibrated",
    )
    res = run_simulation(cfg, controller="human", penetration_rate=0.0, record_trajectories=True, record_stride=1)
    m = res.t_hist >= SIM_WARMUP_S
    th, xh, vh = res.t_hist[m], res.x_hist[m], res.v_hist[m]
    full = _eval_ring_grid(th, xh, vh, SIM_ROAD_LENGTH_M, seed, 0.0, SIM_ROAD_LENGTH_M, SIM_WARMUP_S, SIM_DURATION_S, 100.0, 400.0)
    # Matched 560 m x 914 s window (middle of run, matching US-101 Period 3 geometry & duration)
    t_mid0 = SIM_WARMUP_S + (SIM_DURATION_S - SIM_WARMUP_S - 914.0) / 2.0
    match = _eval_ring_grid(th, xh, vh, SIM_ROAD_LENGTH_M, seed, 40.0, 600.0, t_mid0, t_mid0 + 914.0, 100.0, 400.0)
    # Matched 560 m x 914 s with US-101-like coverage? Sim at 50 veh/km has ~35-50% cell obs; record exact cov!
    return {"seed": int(seed), "full_2km_3400s": full, "match_560m_914s": match}


_BANK_CACHE: np.ndarray | None = None
_CAR_LEN_CACHE: np.ndarray | None = None
_ALL_LEN_CACHE: np.ndarray | None = None


def _init_b3(bank_rows: np.ndarray, car_lens: np.ndarray, all_lens: np.ndarray) -> None:
    global _BANK_CACHE, _CAR_LEN_CACHE, _ALL_LEN_CACHE
    _BANK_CACHE = bank_rows
    _CAR_LEN_CACHE = car_lens
    _ALL_LEN_CACHE = all_lens


def _b3_worker(job: tuple[str, dict[str, Any], int]) -> dict[str, Any]:
    label, kw, seed = job
    assert _BANK_CACHE is not None and _CAR_LEN_CACHE is not None and _ALL_LEN_CACHE is not None
    cl_mode = kw.get("car_length_mode", "fixed_5m")
    if cl_mode == "fixed_5m":
        cl = 5.0
    elif cl_mode == "us101_car_mean":
        cl = float(np.mean(_CAR_LEN_CACHE))
    elif cl_mode == "us101_mixed_all":
        cl = _ALL_LEN_CACHE
    else:
        raise ValueError(cl_mode)

    th, xh, vh = _run_custom_ring(
        seed=seed,
        n_cars=int(kw.get("n_cars", 100)),
        road_length_m=SIM_ROAD_LENGTH_M,
        duration_s=SIM_DURATION_S,
        warmup_s=SIM_WARMUP_S,
        bank_rows=_BANK_CACHE,
        car_lengths=cl,
        t_scale=float(kw.get("t_scale", 1.0)),
        s0_scale=float(kw.get("s0_scale", 1.0)),
        homogeneous=bool(kw.get("homogeneous", False)),
    )
    ev = _eval_ring_grid(th, xh, vh, SIM_ROAD_LENGTH_M, seed, 0.0, SIM_ROAD_LENGTH_M, SIM_WARMUP_S, SIM_DURATION_S, 100.0, 400.0)
    return {"label": label, "seed": int(seed), **ev}


def compute_b2_theory(bank_rows: np.ndarray, car_len_mean: float, all_len_mean: float) -> dict[str, Any]:
    """Exact IDM kinematic wave speed c = dq/dk from the 2,928 fitted drivers."""
    v0 = bank_rows[:, 0]
    T = bank_rows[:, 1]
    s0 = bank_rows[:, 2]

    def _c_zero_v(L: float, s0_arr: np.ndarray, T_arr: np.ndarray) -> np.ndarray:
        return -3.6 * (L + s0_arr) / T_arr

    def _c_exact_at_v(L: float, v_mps: float) -> np.ndarray:
        g = np.sqrt(1.0 - (v_mps / v0) ** 4.0)
        gp = -2.0 * (v_mps ** 3) / (v0 ** 4 * g)
        s_eq = (s0 + v_mps * T) / g
        h = L + s_eq
        hp = (T * g - (s0 + v_mps * T) * gp) / (g * g)
        return 3.6 * (v_mps - h / hp)

    c_5m = _c_zero_v(5.0, s0, T)
    c_carL = _c_zero_v(car_len_mean, s0, T)
    c_mixL = _c_zero_v(all_len_mean, s0, T)
    c_5m_at_30 = _c_exact_at_v(5.0, 30.0 / 3.6)
    c_5m_at_40 = _c_exact_at_v(5.0, 40.0 / 3.6)

    # Fleet-level (ratio of means: exact congested wave speed for a heterogeneous mix)
    # Using harmonic-mean conservation: c_fleet = -(L + mean(s0)) / mean(T)
    mean_T = float(np.mean(T))
    med_T = float(np.median(T))
    mean_s0 = float(np.mean(s0))
    med_s0 = float(np.median(s0))
    c_fleet_mean = -3.6 * (5.0 + mean_s0) / mean_T
    c_fleet_med = -3.6 * (5.0 + med_s0) / med_T

    target_mps = 20.0 / 3.6  # 5.556 m/s
    req_T_for_20 = (5.0 + mean_s0) / target_mps
    req_s0_for_20 = target_mps * mean_T - 5.0
    req_L_for_20 = target_mps * mean_T - mean_s0

    return {
        "n_drivers": int(len(bank_rows)),
        "fitted_stats": {
            "T_mean_s": round(mean_T, 3),
            "T_median_s": round(med_T, 3),
            "s0_mean_m": round(mean_s0, 3),
            "s0_median_m": round(med_s0, 3),
            "us101_car_len_mean_m": round(car_len_mean, 3),
            "us101_all_len_mean_m": round(all_len_mean, 3),
        },
        "theory_wave_speed_kmh": {
            "c_fleet_mean_ratio_L5": round(c_fleet_mean, 2),
            "c_fleet_median_ratio_L5": round(c_fleet_med, 2),
            "c_fleet_mean_ratio_us101_carL": round(-3.6 * (car_len_mean + mean_s0) / mean_T, 2),
            "c_fleet_mean_ratio_us101_mixL": round(-3.6 * (all_len_mean + mean_s0) / mean_T, 2),
            "per_driver_L5_zero_v_mean": round(float(np.mean(c_5m)), 2),
            "per_driver_L5_zero_v_median": round(float(np.median(c_5m)), 2),
            "per_driver_L5_zero_v_iqr": [round(float(np.percentile(c_5m, 25)), 2), round(float(np.percentile(c_5m, 75)), 2)],
            "per_driver_L5_at_30kmh_median": round(float(np.median(c_5m_at_30)), 2),
            "per_driver_L5_at_40kmh_median": round(float(np.median(c_5m_at_40)), 2),
            "per_driver_carL_median": round(float(np.median(c_carL)), 2),
            "per_driver_mixL_median": round(float(np.median(c_mixL)), 2),
        },
        "single_param_change_to_hit_minus20_kmh_from_fleet_mean": {
            "T_required_s": round(req_T_for_20, 3),
            "T_pct_change": round(100.0 * (req_T_for_20 - mean_T) / mean_T, 1),
            "s0_required_m": round(req_s0_for_20, 3),
            "s0_pct_change": round(100.0 * (req_s0_for_20 - mean_s0) / mean_s0, 1),
            "L_required_m": round(req_L_for_20, 3),
            "L_pct_change": round(100.0 * (req_L_for_20 - 5.0) / 5.0, 1),
        },
    }


def compute_b4_identifiability(bank_rows: np.ndarray, df_raw: pd.DataFrame) -> dict[str, Any]:
    """Check whether spacing RMSE pins down (T, s0) and wave speed -(5+s0)/T."""
    T = bank_rows[:, 1]
    s0 = bank_rows[:, 2]
    c_drv = -3.6 * (5.0 + s0) / T
    r_Ts0 = float(np.corrcoef(T, s0)[0, 1])

    # Evaluate a 2D (T, s0) spacing-RMSE surface on 40 random clean US-101 pairs
    # using fixed v0=30, a_max=median, b=median around best fit.
    from phase5_trajectories.loader import extract_leader_follower_pairs
    pairs = extract_leader_follower_pairs(df_raw, min_frames=150, lanes=MAINLINE_LANES, vehicle_class=PASSENGER_CAR_CLASS)
    rng = np.random.default_rng(42)
    sample_idx = rng.choice(len(pairs), size=min(40, len(pairs)), replace=False)
    sample_pairs = pairs.iloc[sample_idx]

    # Index trajectories by (period, vehicle_id)
    grp = {k: v.sort_values("global_time") for k, v in df_raw.groupby(["period", "vehicle_id"], sort=False)}
    # Build simple numpy replay arrays for the 40 pairs
    replays = []
    for _, row in sample_pairs.iterrows():
        p, fid, lid = int(row.period), int(row.follower_id), int(row.leader_id)
        t0_ms, t1_ms = int(row.start_time_ms), int(row.end_time_ms)
        fg = grp[(p, fid)]
        lg = grp[(p, lid)]
        fm = (fg["global_time"] >= t0_ms) & (fg["global_time"] <= t1_ms)
        lm = (lg["global_time"] >= t0_ms) & (lg["global_time"] <= t1_ms)
        fy = fg.loc[fm, "y_smooth_m"].to_numpy()
        fv = fg.loc[fm, "v_smooth_mps"].to_numpy()
        ly = lg.loc[lm, "y_smooth_m"].to_numpy()
        lv = lg.loc[lm, "v_smooth_mps"].to_numpy()
        ll = float(lg.loc[lm, "length_m"].iloc[0])
        if len(fy) == len(ly) and len(fy) >= 150 and np.all(np.isfinite(fy)) and np.all(np.isfinite(ly)):
            replays.append((fy, fv, ly, lv, ll))

    T_grid = np.array([0.8, 0.9, 1.0, 1.1, 1.2, 1.3, 1.4, 1.5])
    s0_grid = np.array([0.5, 1.5, 2.5, 3.5, 4.5, 5.5])
    a_med = float(np.median(bank_rows[:, 3]))
    b_med = float(np.median(bank_rows[:, 4]))
    dt = 0.1

    grid_results = []
    best_rmse = float("inf")
    for Ti in T_grid:
        for s0i in s0_grid:
            sq_errs = []
            for fy, fv, ly, lv, ll in replays:
                y_sim = float(fy[0])
                v_sim = max(0.0, float(fv[0]))
                for k in range(len(fy) - 1):
                    gap = max(float(ly[k]) - ll - y_sim, 0.25)
                    dv = v_sim - float(lv[k])
                    s_star = s0i + max(0.0, v_sim * Ti + v_sim * dv / (2.0 * np.sqrt(a_med * b_med)))
                    a = a_med * (1.0 - (v_sim / 30.0) ** 4.0 - (s_star / gap) ** 2.0)
                    a = float(np.clip(a, -6.0, 2.5))
                    v_next = max(0.0, v_sim + a * dt)
                    y_sim = y_sim + 0.5 * (v_sim + v_next) * dt
                    v_sim = v_next
                    real_gap = float(ly[k + 1]) - ll - float(fy[k + 1])
                    sim_gap = float(ly[k + 1]) - ll - y_sim
                    sq_errs.append((sim_gap - real_gap) ** 2)
            rmse = float(np.sqrt(np.mean(sq_errs)))
            if rmse < best_rmse:
                best_rmse = rmse
            grid_results.append({
                "T_s": float(Ti),
                "s0_m": float(s0i),
                "spacing_rmse_m": round(rmse, 3),
                "implied_wave_speed_kmh": round(-3.6 * (5.0 + float(s0i)) / float(Ti), 2),
            })

    near_opt = [r for r in grid_results if r["spacing_rmse_m"] <= 1.05 * best_rmse]
    near_speeds = [r["implied_wave_speed_kmh"] for r in near_opt]
    return {
        "n_drivers_in_bank": int(len(bank_rows)),
        "corr_T_vs_s0": round(r_Ts0, 3),
        "s0_at_lo_bound_pct": round(100.0 * float(np.mean(s0 <= 0.51)), 1),
        "s0_at_hi_bound_pct": round(100.0 * float(np.mean(s0 >= 5.99)), 1),
        "implied_driver_wave_speed_percentiles_kmh": {
            p: round(float(np.percentile(c_drv, p)), 2) for p in (10, 25, 50, 75, 90)
        },
        "n_pairs_in_2d_surface": len(replays),
        "best_grid_rmse_m": round(best_rmse, 3),
        "near_optimal_within_5pct_count": len(near_opt),
        "near_optimal_wave_speed_range_kmh": [min(near_speeds), max(near_speeds)] if near_speeds else None,
        "surface_within_5pct_points": near_opt,
        "full_surface": grid_results,
    }


def main() -> int:
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    calib = json.loads(CALIB_JSON.read_text())
    bank_rows = load_calibrated_driver_bank()
    n_workers = min(8, max(1, (os.cpu_count() or 2) - 1))

    # Measure real US-101 vehicle lengths once (for B2 and B3)
    print("[PartB] Loading NGSIM US-101 for vehicle lengths & B4...", flush=True)
    df_raw, _ = load_raw(DEFAULT_RAW)
    df_raw = add_kinematics(df_raw)
    car_df = df_raw[df_raw["v_class"] == PASSENGER_CAR_CLASS].drop_duplicates(["period", "vehicle_id"])
    all_df = df_raw[df_raw["lane_id"].isin(MAINLINE_LANES)].drop_duplicates(["period", "vehicle_id"])
    car_lens = car_df["length_m"].to_numpy(dtype=float)
    all_lens = all_df["length_m"].to_numpy(dtype=float)
    car_len_mean = float(np.mean(car_lens))
    all_len_mean = float(np.mean(all_lens))
    print(f"  US-101 mean car length = {car_len_mean:.3f} m (n={len(car_lens)}), mixed all = {all_len_mean:.3f} m (n={len(all_lens)})", flush=True)

    # B2 Theory
    print("[PartB] Computing B2 IDM theory...", flush=True)
    b2 = compute_b2_theory(bank_rows, car_len_mean, all_len_mean)
    print("  B2 theory:", json.dumps(b2["theory_wave_speed_kmh"]), flush=True)

    # B4 Identifiability
    print("[PartB] Computing B4 (T, s0) identifiability surface...", flush=True)
    b4 = compute_b4_identifiability(bank_rows, df_raw)
    print(
        f"  B4: best_rmse={b4['best_grid_rmse_m']} m, "
        f"{b4['near_optimal_within_5pct_count']} grid points within 5% span "
        f"c in {b4['near_optimal_wave_speed_range_kmh']} km/h",
        flush=True,
    )

    # B1 Fair comparison (30 seeds)
    print("[PartB] Running B1 fair 560 m x 914 s vs full 2 km x 3,400 s (30 seeds)...", flush=True)
    with ProcessPoolExecutor(max_workers=n_workers) as pool:
        b1_recs = list(pool.map(_b1_worker, [int(s) for s in SIM_SEEDS]))
    us101 = json.loads(US101_RECHECK_JSON.read_text())
    b1 = {
        "real_us101_period3_560m_914s": us101["real_us101"]["by_period"]["period_3"]["new_same_grid_100_400m"],
        "sim_full_2km_3400s": summarize_ci(r["full_2km_3400s"]["wave_speed_kmh"] for r in b1_recs),
        "sim_full_2km_3400s_speed_drop": summarize_ci(r["full_2km_3400s"]["speed_drop_kmh"] for r in b1_recs),
        "sim_match_560m_914s": summarize_ci(r["match_560m_914s"]["wave_speed_kmh"] for r in b1_recs),
        "sim_match_560m_914s_speed_drop": summarize_ci(r["match_560m_914s"]["speed_drop_kmh"] for r in b1_recs),
        "sim_match_560m_914s_coverage": summarize_ci(r["match_560m_914s"]["coverage"] for r in b1_recs),
        "records": b1_recs,
    }
    print(f"  B1 full={b1['sim_full_2km_3400s']['mean']:.2f} +/- {b1['sim_full_2km_3400s']['ci95_half']:.2f} | match={b1['sim_match_560m_914s']['mean']:.2f} +/- {b1['sim_match_560m_914s']['ci95_half']:.2f} | real_p3={b1['real_us101_period3_560m_914s']['mean']:.2f}", flush=True)

    # B3 One-factor-at-a-time ablations (30 paired seeds each)
    b3_specs: list[tuple[str, dict[str, Any]]] = [
        ("baseline_L5_d50_hetero", {}),
        ("car_length_us101_car_mean", {"car_length_mode": "us101_car_mean"}),
        ("car_length_us101_mixed_all", {"car_length_mode": "us101_mixed_all"}),
        ("density_40", {"n_cars": 80}),
        ("density_46", {"n_cars": 92}),
        ("density_55", {"n_cars": 110}),
        ("density_60", {"n_cars": 120}),
        ("homogeneous_median_driver", {"homogeneous": True}),
        ("T_minus_20pct", {"t_scale": 0.8}),
        ("T_minus_10pct", {"t_scale": 0.9}),
        ("T_plus_10pct", {"t_scale": 1.1}),
        ("T_plus_20pct", {"t_scale": 1.2}),
        ("s0_minus_20pct", {"s0_scale": 0.8}),
        ("s0_minus_10pct", {"s0_scale": 0.9}),
        ("s0_plus_10pct", {"s0_scale": 1.1}),
        ("s0_plus_20pct", {"s0_scale": 1.2}),
    ]
    b3_summary: dict[str, Any] = {}
    with ProcessPoolExecutor(max_workers=n_workers, initializer=_init_b3, initargs=(bank_rows, car_lens, all_lens)) as pool:
        for label, kw in b3_specs:
            print(f"[PartB] B3 {label} (30 seeds)...", flush=True)
            recs = list(pool.map(_b3_worker, [(label, kw, int(s)) for s in SIM_SEEDS]))
            b3_summary[label] = {
                "params": kw,
                "wave_speed_kmh": summarize_ci(r["wave_speed_kmh"] for r in recs),
                "speed_drop_kmh": summarize_ci(r["speed_drop_kmh"] for r in recs),
                "jam_fraction": summarize_ci(r["jam_fraction"] for r in recs),
                "mean_speed_kmh": summarize_ci(r["mean_speed_kmh"] for r in recs),
                "wave_detected_n": int(sum(1 for r in recs if r["wave_detected"])),
            }
            ws = b3_summary[label]["wave_speed_kmh"]
            sd = b3_summary[label]["speed_drop_kmh"]
            print(
                f"  c={ws['mean']} +/- {ws['ci95_half']} km/h (n={ws['n']}) | "
                f"drop={sd['mean']} +/- {sd['ci95_half']} km/h",
                flush=True,
            )

    payload = {
        "b1_fair_comparison": b1,
        "b2_idm_theory": b2,
        "b3_ablations": b3_summary,
        "b4_identifiability": b4,
    }
    OUT_JSON.write_text(json.dumps(payload, indent=2) + "\n")
    print(f"[PartB] Wrote {OUT_JSON}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
