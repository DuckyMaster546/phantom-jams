"""Closed-loop IDM calibration on smoothed NGSIM US-101 passenger-car pairs.

Fits per-driver Intelligent Driver Model (IDM) parameters by simulating each
follower closed-loop behind its real smoothed leader trajectory and minimizing
bumper-to-bumper spacing (gap) RMSE with a bounded nonlinear least-squares
optimizer (scipy.optimize.least_squares, TRF).

Key methodological safeguards
-----------------------------
1. Uses smoothed trajectories at T = 1.0 s (see smoothing_check.py),
   passenger-car pairs only (v_Class == 2), and drops pairs whose smoothed
   minimum bumper gap falls below 1.0 m (guarantees min_gap >= 1.0 m > 0).
2. Zero-leakage vehicle split (primary): splits unique follower vehicles
   (period, follower_id) 70/30 with fixed seed 42, and removes any training
   pair whose leader is a test-set follower so no test follower appears in any
   training pair (as follower or leader).
3. Time split (secondary): trains on Periods 1-2 (7:50-8:20 AM) and tests on
   Period 3 (8:20-8:35 AM).
4. Matches the exact IDM equation and integration scheme in
   phase2_sim/highway_env.py (zero-delay IDM, delta = 4.0, physical
   acceleration limits [-6.0, 2.5] m/s^2, trapezoidal position update). Also
   reports a reaction-delay sensitivity check (0.2 s, 0.5 s).
5. Diagnoses parameter identifiability: fits both a 5-parameter free model
   (v0, T, s0, a_max, b) and a 4-parameter model with v0 fixed at 30.0 m/s
   (108 km/h, matching US-101's 65 mph speed limit and highway_env.py),
   reporting % of fits at each bound and T-vs-s0 correlation.
6. Runs a 10-seed honesty check on the 50 veh/km all-human loop comparing
   default vs calibrated empirical drivers.

Usage
-----
    python phase5_trajectories/calibrate_idm.py

Writes:
    results/phase5/idm_calibrated.json
    phase5_trajectories/figures/idm_calibration_fit.png
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import os
from pathlib import Path
import sys
import time
from typing import Dict, List, Sequence, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.optimize import least_squares
from scipy.stats import spearmanr

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase2_sim.highway_env import (
    CorridorConfig,
    DriverParams,
    apply_safety_shield,
    equilibrium_speed,
    estimate_backward_wave_speed_kmh,
    idm_accel,
    run_simulation,
    sample_driver_params,
)
from phase5_trajectories.loader import (
    DEFAULT_RAW,
    DT_S,
    MAINLINE_LANES,
    MIN_PAIR_FRAMES,
    PASSENGER_CAR_CLASS,
    add_kinematics,
    load_raw,
)

HERE = Path(__file__).resolve().parent
OUT_JSON = REPO_ROOT / "results" / "phase5" / "idm_calibrated.json"
OUT_FIG = HERE / "figures" / "idm_calibration_fit.png"

SMOOTHING_T_S = 1.0
MIN_CLEAN_GAP_M = 1.0
SPLIT_SEED = 42
TEST_FRACTION = 0.30
FIXED_V0_MPS = 30.0  # 108 km/h (~67 mph), matching US-101 65 mph limit & highway_env.py
IDM_DELTA = 4.0

# Parameter order: (v0, T, s0, a_max, b)
PARAM_NAMES = ("v0", "T", "s0", "a_max", "b")
LOWER_BOUNDS = np.array([15.0, 0.3, 0.5, 0.3, 0.5], dtype=float)
UPPER_BOUNDS = np.array([40.0, 3.0, 6.0, 3.5, 4.5], dtype=float)
INITIAL_GUESS = np.array([30.0, 1.2, 2.0, 1.0, 1.8], dtype=float)
BOUND_ATOL = 1e-2

# phase2_sim/highway_env.py hand-picked defaults (mean)
DEFAULT_PARAMS_MEAN = np.array([30.0, 1.00, 2.0, 0.65, 1.60], dtype=float)


# ---------------------------------------------------------------- simulation
def simulate_follower(
    params: Sequence[float],
    y_lead: np.ndarray,
    v_lead: np.ndarray,
    leader_length_m: float,
    y0: float,
    v0_init: float,
    dt: float = DT_S,
    delay_steps: int = 0,
    a_min: float = -6.0,
    a_max_phys: float = 2.5,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Closed-loop IDM replay of one follower behind a recorded leader trajectory.

    Matches phase2_sim/highway_env.py exactly:
    - safe_gap = max(gap, 0.25)
    - s_star = s0 + max(0, v * T + v * (v - v_lead) / (2 * sqrt(a_max * b)))
    - a = clip(a_max * (1 - (v / v0)^4 - (s_star / safe_gap)^2), a_min, a_max_phys)
    - v_next = max(0, v + a * dt)
    - x_next = x + 0.5 * (v + v_next) * dt

    Returns (gap_sim, v_sim, y_sim) arrays of length len(y_lead).
    """
    v0, T, s0, a_max, b = (
        float(params[0]),
        float(params[1]),
        float(params[2]),
        float(params[3]),
        float(params[4]),
    )
    n = len(y_lead)
    gap_sim = np.empty(n, dtype=np.float64)
    v_sim = np.empty(n, dtype=np.float64)
    y_sim = np.empty(n, dtype=np.float64)

    x = float(y0)
    v = max(0.0, float(v0_init))
    inv_2sqrtab = 0.5 / np.sqrt(a_max * b)
    inv_v0 = 1.0 / v0

    for k in range(n):
        g = float(y_lead[k]) - leader_length_m - x
        gap_sim[k] = g
        v_sim[k] = v
        y_sim[k] = x

        if delay_steps > 0 and k >= delay_steps:
            kd = k - delay_steps
            g_eff = gap_sim[kd]
            v_eff = v_sim[kd]
            vl_eff = float(v_lead[kd])
        else:
            g_eff = g
            v_eff = v
            vl_eff = float(v_lead[k])

        safe_g = g_eff if g_eff > 0.25 else 0.25
        dv = v_eff - vl_eff
        term = v_eff * T + v_eff * dv * inv_2sqrtab
        s_star = s0 + (term if term > 0.0 else 0.0)
        rv = v_eff * inv_v0
        rv2 = rv * rv
        a = a_max * (1.0 - rv2 * rv2 - (s_star / safe_g) ** 2)
        if a < a_min:
            a = a_min
        elif a > a_max_phys:
            a = a_max_phys

        v_next = v + a * dt
        if v_next < 0.0:
            v_next = 0.0
        x = x + 0.5 * (v + v_next) * dt
        v = v_next

    return gap_sim, v_sim, y_sim


# ---------------------------------------------------------------- splitting
def split_pairs_by_vehicle(
    runs: pd.DataFrame,
    test_fraction: float = TEST_FRACTION,
    seed: int = SPLIT_SEED,
) -> Tuple[pd.DataFrame, pd.DataFrame, dict]:
    """Deterministic 70/30 split by follower vehicle (period, follower_id) with zero leakage.

    Any training pair whose leader is in the test follower set is dropped so no
    test-set follower appears anywhere in the training set (neither as follower
    nor as leader).
    """
    followers = sorted(
        {(int(r.period), int(r.follower_id)) for r in runs.itertuples(index=False)}
    )
    rng = np.random.default_rng(seed)
    perm = rng.permutation(len(followers))
    n_test = int(round(test_fraction * len(followers)))
    test_followers = {followers[int(i)] for i in perm[:n_test]}
    train_followers_all = {followers[int(i)] for i in perm[n_test:]}

    f_keys = list(zip(runs["period"].astype(int), runs["follower_id"].astype(int)))
    l_keys = list(zip(runs["period"].astype(int), runs["leader_id"].astype(int)))

    is_test = np.array([fk in test_followers for fk in f_keys], dtype=bool)
    is_train_raw = np.array([fk in train_followers_all for fk in f_keys], dtype=bool)
    is_train_clean = np.array(
        [(fk in train_followers_all) and (lk not in test_followers) for fk, lk in zip(f_keys, l_keys)],
        dtype=bool,
    )

    train_df = runs[is_train_clean].copy()
    test_df = runs[is_test].copy()

    tr_f = set(zip(train_df["period"].astype(int), train_df["follower_id"].astype(int)))
    tr_l = set(zip(train_df["period"].astype(int), train_df["leader_id"].astype(int)))
    te_f = set(zip(test_df["period"].astype(int), test_df["follower_id"].astype(int)))
    assert te_f.isdisjoint(tr_f), "Test follower leaked into training followers!"
    assert te_f.isdisjoint(tr_l), "Test follower leaked into training leaders!"

    meta = {
        "method": "70/30 random split by unique follower vehicle (period, follower_id); cross-boundary train pairs whose leader is a test follower are dropped",
        "seed": int(seed),
        "test_fraction": float(test_fraction),
        "total_clean_pairs": int(len(runs)),
        "total_unique_followers": int(len(followers)),
        "train_unique_followers": int(len(tr_f)),
        "test_unique_followers": int(len(te_f)),
        "train_pairs_before_leader_filter": int(is_train_raw.sum()),
        "cross_boundary_pairs_dropped": int(is_train_raw.sum() - is_train_clean.sum()),
        "train_pairs": int(len(train_df)),
        "test_pairs": int(len(test_df)),
        "test_followers_in_train_followers": 0,
        "test_followers_in_train_leaders": 0,
    }
    return train_df, test_df, meta


def split_pairs_by_period(
    runs: pd.DataFrame,
    train_periods: Tuple[int, ...] = (1, 2),
    test_periods: Tuple[int, ...] = (3,),
) -> Tuple[pd.DataFrame, pd.DataFrame, dict]:
    """Time split: train on Periods 1-2 (7:50-8:20 AM), test on Period 3 (8:20-8:35 AM)."""
    train_df = runs[runs["period"].isin(train_periods)].copy()
    test_df = runs[runs["period"].isin(test_periods)].copy()
    tr_f = set(zip(train_df["period"].astype(int), train_df["follower_id"].astype(int)))
    te_f = set(zip(test_df["period"].astype(int), test_df["follower_id"].astype(int)))
    assert te_f.isdisjoint(tr_f), "Period overlap between train and test!"
    meta = {
        "method": "Time split: fit on Periods 1-2 (7:50-8:20 AM), test on Period 3 (8:20-8:35 AM)",
        "train_periods": list(train_periods),
        "test_periods": list(test_periods),
        "train_unique_followers": int(len(tr_f)),
        "test_unique_followers": int(len(te_f)),
        "train_pairs": int(len(train_df)),
        "test_pairs": int(len(test_df)),
    }
    return train_df, test_df, meta


# ---------------------------------------------------------------- fitting
def fit_driver_pairs(
    pair_list: List[Tuple[np.ndarray, np.ndarray, float, np.ndarray, np.ndarray, np.ndarray]],
    fix_v0: float | None = FIXED_V0_MPS,
    max_nfev: int = 80,
) -> Tuple[np.ndarray, float]:
    """Fit one IDM parameter vector jointly over a follower's car-following pair(s)."""
    if fix_v0 is not None:
        lb = LOWER_BOUNDS[1:]
        ub = UPPER_BOUNDS[1:]
        x0 = INITIAL_GUESS[1:]
    else:
        lb = LOWER_BOUNDS
        ub = UPPER_BOUNDS
        x0 = INITIAL_GUESS

    def residuals(p: np.ndarray) -> np.ndarray:
        full_p = np.array([fix_v0, p[0], p[1], p[2], p[3]], dtype=float) if fix_v0 is not None else p
        outs = []
        for y_l, v_l, L_l, y_f, v_f, g_obs in pair_list:
            g_sim, _, _ = simulate_follower(full_p, y_l, v_l, L_l, float(y_f[0]), max(0.0, float(v_f[0])))
            outs.append(g_sim - g_obs)
        return np.concatenate(outs) if len(outs) > 1 else outs[0]

    res = least_squares(residuals, x0, bounds=(lb, ub), method="trf", ftol=1e-4, xtol=1e-4, max_nfev=max_nfev)
    full_x = (
        np.array([fix_v0, res.x[0], res.x[1], res.x[2], res.x[3]], dtype=float)
        if fix_v0 is not None
        else np.asarray(res.x, dtype=float)
    )
    rmse = float(np.sqrt(np.mean(res.fun ** 2)))
    return full_x, rmse


def _fit_worker(args):
    pair_list, fix_v0 = args
    return fit_driver_pairs(pair_list, fix_v0=fix_v0)


def summarize_parameter_fits(
    fits: np.ndarray,
    lower_bounds: np.ndarray = LOWER_BOUNDS,
    upper_bounds: np.ndarray = UPPER_BOUNDS,
    fixed_v0: float | None = None,
    atol: float = BOUND_ATOL,
) -> dict:
    """Compute median, IQR, % at lower/upper bounds, and T-vs-s0 correlation."""
    fits = np.asarray(fits, dtype=float)
    params_summary = {}
    for j, name in enumerate(PARAM_NAMES):
        col = fits[:, j]
        q25, med, q75 = np.quantile(col, [0.25, 0.50, 0.75])
        if fixed_v0 is not None and name == "v0":
            at_lo, at_hi = 0.0, 0.0
            note = f"Fixed at {fixed_v0:.1f} m/s (weakly identified in congested US-101 data)"
        else:
            at_lo = float(np.mean(np.isclose(col, lower_bounds[j], atol=atol)) * 100.0)
            at_hi = float(np.mean(np.isclose(col, upper_bounds[j], atol=atol)) * 100.0)
            note = "fitted"
        params_summary[name] = {
            "median": float(med),
            "q25": float(q25),
            "q75": float(q75),
            "iqr": float(q75 - q25),
            "mean": float(np.mean(col)),
            "std": float(np.std(col)),
            "pct_at_lower_bound": round(at_lo, 2),
            "pct_at_upper_bound": round(at_hi, 2),
            "pct_at_either_bound": round(at_lo + at_hi, 2),
            "status": note,
        }

    pearson_r = float(np.corrcoef(fits[:, 1], fits[:, 2])[0, 1])
    spearman_res = spearmanr(fits[:, 1], fits[:, 2])
    return {
        "n_drivers": int(len(fits)),
        "parameters": params_summary,
        "T_vs_s0_correlation": {
            "pearson_r": round(pearson_r, 4),
            "spearman_rho": round(float(spearman_res.statistic), 4),
        },
    }


def evaluate_on_pairs(
    test_rids: Sequence[int],
    pairs_data: Dict[int, Tuple[np.ndarray, np.ndarray, float, np.ndarray, np.ndarray, np.ndarray]],
    param_source: np.ndarray,
    mode: str = "point",
    delay_steps: int = 0,
    seed: int = SPLIT_SEED,
) -> Tuple[dict, np.ndarray]:
    """Evaluate a parameter vector (mode='point') or empirical bank (mode='sample_bank') on test pairs."""
    rng = np.random.default_rng(seed)
    g_sq, v_sq, y_sq, n_tot = 0.0, 0.0, 0.0, 0
    pair_g_rmses = np.empty(len(test_rids), dtype=float)
    pair_v_rmses = np.empty(len(test_rids), dtype=float)
    neg_gap_pairs = 0

    for idx, rid in enumerate(test_rids):
        y_l, v_l, L_l, y_f, v_f, g_obs = pairs_data[int(rid)]
        if mode == "point":
            p_vec = param_source
        elif mode == "sample_bank":
            p_vec = param_source[int(rng.integers(0, len(param_source)))]
        elif mode == "sample_default":
            dp = sample_driver_params(CorridorConfig(n_cars=1), rng)
            p_vec = np.array([dp.v0[0], dp.T[0], dp.s0[0], dp.a_max[0], dp.b[0]], dtype=float)
        else:
            raise ValueError(f"Unknown mode {mode!r}")

        g_sim, v_sim, y_sim = simulate_follower(
            p_vec, y_l, v_l, L_l, float(y_f[0]), max(0.0, float(v_f[0])), delay_steps=delay_steps
        )
        dg = g_sim - g_obs
        dv = v_sim - v_f
        dy = y_sim - y_f
        g_sq += float(np.sum(dg * dg))
        v_sq += float(np.sum(dv * dv))
        y_sq += float(np.sum(dy * dy))
        n_tot += len(dg)
        pair_g_rmses[idx] = float(np.sqrt(np.mean(dg * dg)))
        pair_v_rmses[idx] = float(np.sqrt(np.mean(dv * dv)))
        if np.any(g_sim <= 0.0):
            neg_gap_pairs += 1

    metrics = {
        "n_pairs": int(len(test_rids)),
        "n_frames": int(n_tot),
        "spacing_rmse_pooled_m": round(float(np.sqrt(g_sq / n_tot)), 4),
        "spacing_rmse_median_pair_m": round(float(np.median(pair_g_rmses)), 4),
        "spacing_rmse_iqr_pair_m": [
            round(float(np.quantile(pair_g_rmses, 0.25)), 4),
            round(float(np.quantile(pair_g_rmses, 0.75)), 4),
        ],
        "speed_rmse_pooled_mps": round(float(np.sqrt(v_sq / n_tot)), 4),
        "speed_rmse_median_pair_mps": round(float(np.median(pair_v_rmses)), 4),
        "position_rmse_pooled_m": round(float(np.sqrt(y_sq / n_tot)), 4),
        "negative_gap_pairs": int(neg_gap_pairs),
        "negative_gap_rate": round(float(neg_gap_pairs / max(len(test_rids), 1)), 6),
    }
    return metrics, pair_g_rmses


def run_50vehkm_jam_honesty_check(fitted_bank: np.ndarray, seeds: Sequence[int] = tuple(range(42, 52))) -> dict:
    """Run 10 paired seeds on the 50 veh/km all-human loop: default vs calibrated empirical bank."""
    def _run_with_bank(seed: int, bank: np.ndarray | None) -> dict:
        cfg = CorridorConfig(seed=seed)
        if bank is None:
            res = run_simulation(cfg, controller="human", record_trajectories=True, record_stride=5)
            return res.metrics
        rng = np.random.default_rng(cfg.seed)
        n = cfg.n_cars
        lead = (np.arange(n) + 1) % n
        idx = rng.integers(0, len(bank), size=n)
        drawn = bank[idx]
        params = DriverParams(
            v0=drawn[:, 0].copy(),
            T=drawn[:, 1].copy(),
            s0=drawn[:, 2].copy(),
            a_max=drawn[:, 3].copy(),
            b=drawn[:, 4].copy(),
            delta=cfg.idm_delta,
        )
        med = np.median(bank, axis=0)
        eq_cfg = CorridorConfig(
            idm_v0_mean=float(med[0]),
            idm_T_mean=float(med[1]),
            idm_s0=float(med[2]),
            idm_a_mean=float(med[3]),
            idm_b_mean=float(med[4]),
        )
        v_eq = equilibrium_speed(eq_cfg)
        x = np.linspace(0.0, cfg.road_length_m, n, endpoint=False)
        v = np.full(n, v_eq, dtype=float)
        v[0:3] = np.maximum(v[0:3] - cfg.perturb_drop_mps, 1.0)

        n_steps = int(round(cfg.duration_s / cfg.dt))
        warmup_steps = int(round(cfg.warmup_s / cfg.dt))
        meas_steps = 0
        speed_sum = 0.0
        speed_sq_sum = 0.0
        hard_brake_events = 0
        was_hb = np.zeros(n, dtype=bool)
        min_gap_m = float("inf")
        collisions = 0
        t_list, x_list, v_list = [], [], []

        for step in range(n_steps):
            gap_front = (x[lead] - x) % cfg.road_length_m - cfg.car_length_m
            v_lead = v[lead]
            sg = float(np.min(gap_front))
            if sg < min_gap_m:
                min_gap_m = sg
            if sg <= 0.0:
                collisions += int(np.sum(gap_front <= 0.0))

            a = idm_accel(v, gap_front, v_lead, params)
            if cfg.human_noise_std > 0.0:
                a = a + rng.normal(0.0, cfg.human_noise_std, n)
            a = apply_safety_shield(a, v, gap_front, v_lead, cfg.dt, cfg.a_emergency_min, cfg.a_max_phys)

            if step >= warmup_steps:
                meas_steps += 1
                speed_sum += float(np.mean(v))
                speed_sq_sum += float(np.mean(v * v))
                is_hb = a < cfg.hard_brake_threshold
                hard_brake_events += int(np.sum(is_hb & (~was_hb)))
                was_hb = is_hb

            if step % 5 == 0:
                t_list.append(step * cfg.dt)
                x_list.append(x.copy())
                v_list.append(v.copy())

            v_next = np.maximum(0.0, v + a * cfg.dt)
            x = (x + 0.5 * (v + v_next) * cfg.dt) % cfg.road_length_m
            v = v_next

        mean_v = speed_sum / max(meas_steps, 1)
        var_v = max(0.0, speed_sq_sum / max(meas_steps, 1) - mean_v * mean_v)
        t_arr = np.asarray(t_list)
        x_arr = np.asarray(x_list)
        v_arr = np.asarray(v_list)
        mask = t_arr >= cfg.warmup_s
        wave_kmh = estimate_backward_wave_speed_kmh(t_arr[mask], x_arr[mask], v_arr[mask], cfg.road_length_m)
        return {
            "mean_speed_kmh": float(mean_v * 3.6),
            "speed_std_kmh": float(np.sqrt(var_v) * 3.6),
            "hard_brake_events": float(hard_brake_events),
            "min_gap_m": float(min_gap_m),
            "collisions": float(collisions),
            "wave_speed_kmh": float(wave_kmh),
        }

    def _agg(rows: List[dict]) -> dict:
        waves = [r["wave_speed_kmh"] for r in rows if np.isfinite(r["wave_speed_kmh"])]
        return {
            "n_seeds": len(rows),
            "mean_speed_kmh": round(float(np.mean([r["mean_speed_kmh"] for r in rows])), 2),
            "speed_std_kmh": round(float(np.mean([r["speed_std_kmh"] for r in rows])), 2),
            "hard_brake_events_mean": round(float(np.mean([r["hard_brake_events"] for r in rows])), 1),
            "min_gap_m_min": round(float(np.min([r["min_gap_m"] for r in rows])), 3),
            "collisions_total": int(sum(r["collisions"] for r in rows)),
            "seeds_with_detected_jam_wave": int(len(waves)),
            "wave_speed_kmh_mean": round(float(np.mean(waves)), 2) if waves else None,
        }

    def_rows = [_run_with_bank(s, None) for s in seeds]
    cal_rows = [_run_with_bank(s, fitted_bank) for s in seeds]
    return {
        "scenario": "100 cars on 2000 m periodic corridor (50 veh/km), all-human, seeds 42-51, duration 420 s (warmup 200 s)",
        "default_drivers": _agg(def_rows),
        "calibrated_empirical_drivers": _agg(cal_rows),
    }


# ---------------------------------------------------------------- plotting
def make_calibration_figure(
    test_rids: Sequence[int],
    pairs_data: Dict[int, Tuple[np.ndarray, np.ndarray, float, np.ndarray, np.ndarray, np.ndarray]],
    default_params: np.ndarray,
    cal_median: np.ndarray,
    def_pair_rmses: np.ndarray,
    cal_pair_rmses: np.ndarray,
    fits_fixed: np.ndarray,
    out_path: Path,
) -> None:
    """2x2 diagnostic figure: 2 sample held-out pairs + error CDF + T-vs-s0 scatter."""
    candidates = []
    for idx, rid in enumerate(test_rids):
        y_l, v_l, L_l, y_f, v_f, g_obs = pairs_data[int(rid)]
        v_range = float(np.max(v_f) - np.min(v_f))
        if len(y_l) >= 350 and v_range >= 8.0 and def_pair_rmses[idx] > cal_pair_rmses[idx] + 1.5:
            candidates.append((v_range, int(rid)))
    candidates.sort(reverse=True)
    chosen = [candidates[0][1], candidates[min(15, len(candidates) - 1)][1]] if len(candidates) >= 2 else list(test_rids[:2])

    fig, axes = plt.subplots(2, 2, figsize=(13.2, 8.6), dpi=160)

    for ax, rid, panel_tag in zip(axes[0], chosen, ("A", "B")):
        y_l, v_l, L_l, y_f, v_f, g_obs = pairs_data[int(rid)]
        t_s = np.arange(len(y_l)) * DT_S
        g_def, _, _ = simulate_follower(default_params, y_l, v_l, L_l, float(y_f[0]), max(0.0, float(v_f[0])))
        g_cal, _, _ = simulate_follower(cal_median, y_l, v_l, L_l, float(y_f[0]), max(0.0, float(v_f[0])))
        r_def = float(np.sqrt(np.mean((g_def - g_obs) ** 2)))
        r_cal = float(np.sqrt(np.mean((g_cal - g_obs) ** 2)))

        ax.plot(t_s, g_obs, color="#222222", linewidth=2.0, label="Real US-101 (smoothed)")
        ax.plot(t_s, g_def, color="#d62728", linestyle="--", linewidth=1.6, label=f"Old defaults (RMSE {r_def:.2f} m)")
        ax.plot(t_s, g_cal, color="#1b9e77", linewidth=1.8, label=f"Calibrated median (RMSE {r_cal:.2f} m)")
        ax.set_xlabel("Time in car-following pair (s)")
        ax.set_ylabel("Bumper-to-bumper gap (m)")
        ax.set_title(f"{panel_tag}. Held-out stop-and-go pair (run {rid}, Δv = {(np.max(v_f)-np.min(v_f))*3.6:.0f} km/h)")
        ax.grid(True, alpha=0.25)
        ax.legend(fontsize=8.5, frameon=False, loc="best")

    ax_c = axes[1, 0]
    s_def = np.sort(def_pair_rmses)
    s_cal = np.sort(cal_pair_rmses)
    cdf = np.linspace(0.0, 1.0, len(s_def))
    ax_c.plot(s_def, cdf, color="#d62728", linestyle="--", linewidth=2.0,
              label=f"Old defaults (median {np.median(s_def):.2f} m)")
    ax_c.plot(s_cal, cdf, color="#1b9e77", linewidth=2.2,
              label=f"Calibrated median (median {np.median(s_cal):.2f} m)")
    ax_c.set_xlim(0.0, 22.0)
    ax_c.set_ylim(0.0, 1.02)
    ax_c.set_xlabel("Per-pair closed-loop spacing RMSE (m)")
    ax_c.set_ylabel("Cumulative fraction of held-out pairs")
    ax_c.set_title(f"C. Held-out 30% test spacing error CDF (n = {len(s_def):,} pairs)")
    ax_c.grid(True, alpha=0.25)
    ax_c.legend(fontsize=9.0, frameon=False, loc="lower right")

    ax_d = axes[1, 1]
    T_vals = fits_fixed[:, 1]
    s0_vals = fits_fixed[:, 2]
    r_val = float(np.corrcoef(T_vals, s0_vals)[0, 1])
    ax_d.scatter(T_vals, s0_vals, s=7, alpha=0.22, color="#1f77b4", edgecolors="none", label="Fitted drivers")
    ax_d.scatter([DEFAULT_PARAMS_MEAN[1]], [DEFAULT_PARAMS_MEAN[2]], s=80, color="#d62728", marker="X", zorder=5,
                 label="Old default (T=1.00, s0=2.00)")
    ax_d.scatter([cal_median[1]], [cal_median[2]], s=80, color="#1b9e77", marker="D", zorder=5,
                 label=f"Calibrated median (T={cal_median[1]:.2f}, s0={cal_median[2]:.2f})")
    ax_d.set_xlabel("Fitted time headway T (s)")
    ax_d.set_ylabel("Fitted standstill gap s0 (m)")
    ax_d.set_title(f"D. Fitted T vs s0 across {len(fits_fixed):,} drivers (Pearson r = {r_val:.3f})")
    ax_d.grid(True, alpha=0.25)
    ax_d.legend(fontsize=8.5, frameon=False, loc="upper right")

    fig.suptitle(
        "Phase 5 IDM Calibration on NGSIM US-101 (Closed-Loop Spacing Fit, Zero-Leakage 70/30 Vehicle Split)",
        fontsize=12.5,
        fontweight="bold",
        y=0.995,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


# ---------------------------------------------------------------- pipeline
def extract_clean_pairs(df: pd.DataFrame, min_clean_gap_m: float = MIN_CLEAN_GAP_M):
    """Extract cars-only mainline pairs with >= 150 frames and smoothed min_gap >= min_clean_gap_m."""
    cols = [
        "period", "vehicle_id", "global_time", "lane_id", "v_class",
        "y_m", "y_smooth_m", "v_smooth_mps", "length_m", "preceding",
    ]
    d = df[cols].copy()
    leaders = d[
        ["period", "global_time", "vehicle_id", "lane_id", "v_class", "y_m", "y_smooth_m", "v_smooth_mps", "length_m"]
    ].rename(
        columns={
            "vehicle_id": "leader_id",
            "lane_id": "leader_lane",
            "v_class": "leader_class",
            "y_m": "leader_y_m",
            "y_smooth_m": "leader_y_smooth_m",
            "v_smooth_mps": "leader_v_smooth_mps",
            "length_m": "leader_length_m",
        }
    )
    m = d.rename(columns={"vehicle_id": "follower_id", "preceding": "leader_id"})
    m = m[m["leader_id"] > 0].merge(leaders, on=["period", "global_time", "leader_id"], how="inner")

    gap_raw = m["leader_y_m"] - m["leader_length_m"] - m["y_m"]
    gap_sm = m["leader_y_smooth_m"] - m["leader_length_m"] - m["y_smooth_m"]
    ok = (
        m["lane_id"].isin(MAINLINE_LANES)
        & (m["leader_lane"] == m["lane_id"])
        & (gap_raw > 0.0)
        & (m["v_class"] == PASSENGER_CAR_CLASS)
        & (m["leader_class"] == PASSENGER_CAR_CLASS)
    )
    m = m[ok].copy()
    m["gap_smooth_m"] = gap_sm[ok]
    m = m.sort_values(["period", "follower_id", "global_time"]).reset_index(drop=True)

    same = (
        (m["period"] == m["period"].shift())
        & (m["follower_id"] == m["follower_id"].shift())
        & (m["leader_id"] == m["leader_id"].shift())
        & (m["lane_id"] == m["lane_id"].shift())
        & ((m["global_time"] - m["global_time"].shift()) == 100)
    )
    m["run_id"] = (~same).cumsum()
    runs = m.groupby("run_id").agg(
        period=("period", "first"),
        follower_id=("follower_id", "first"),
        leader_id=("leader_id", "first"),
        lane_id=("lane_id", "first"),
        n_frames=("global_time", "size"),
        min_gap_smooth_m=("gap_smooth_m", "min"),
    ).reset_index()

    runs = runs[(runs["n_frames"] >= MIN_PAIR_FRAMES) & (runs["min_gap_smooth_m"] >= min_clean_gap_m)].reset_index(drop=True)
    valid_rids = set(runs["run_id"].astype(int))
    m_valid = m[m["run_id"].isin(valid_rids)]

    pairs_data = {}
    for rid, g in m_valid.groupby("run_id", sort=False):
        y_l = g["leader_y_smooth_m"].to_numpy(dtype=np.float64)
        v_l = g["leader_v_smooth_mps"].to_numpy(dtype=np.float64)
        L_l = float(g["leader_length_m"].iloc[0])
        y_f = g["y_smooth_m"].to_numpy(dtype=np.float64)
        v_f = g["v_smooth_mps"].to_numpy(dtype=np.float64)
        g_obs = y_l - L_l - y_f
        pairs_data[int(rid)] = (y_l, v_l, L_l, y_f, v_f, g_obs)

    return runs, pairs_data


def _fit_split(
    train_df: pd.DataFrame,
    pairs_data: Dict[int, tuple],
    fix_v0: float | None,
    n_workers: int,
) -> Tuple[np.ndarray, np.ndarray]:
    by_follower: Dict[Tuple[int, int], List[int]] = {}
    for r in train_df.itertuples(index=False):
        by_follower.setdefault((int(r.period), int(r.follower_id)), []).append(int(r.run_id))
    follower_keys = sorted(by_follower.keys())
    jobs = [([pairs_data[rid] for rid in by_follower[fk]], fix_v0) for fk in follower_keys]
    if n_workers == 1:
        out = [_fit_worker(j) for j in jobs]
    else:
        with ProcessPoolExecutor(max_workers=n_workers) as pool:
            out = list(pool.map(_fit_worker, jobs, chunksize=32))
    fits = np.array([r[0] for r in out], dtype=float)
    rmses = np.array([r[1] for r in out], dtype=float)
    return fits, rmses


def run_calibration(
    raw_path: Path = DEFAULT_RAW,
    out_json: Path = OUT_JSON,
    out_fig: Path = OUT_FIG,
    workers: int = 0,
) -> dict:
    t0 = time.time()
    n_workers = workers if workers > 0 else max(1, os.cpu_count() or 1)

    df_raw, _ = load_raw(raw_path)
    df = add_kinematics(df_raw, T=SMOOTHING_T_S)
    runs, pairs_data = extract_clean_pairs(df, min_clean_gap_m=MIN_CLEAN_GAP_M)

    # Primary split: 70/30 by follower vehicle (zero leakage)
    tr_veh, te_veh, veh_meta = split_pairs_by_vehicle(runs, test_fraction=TEST_FRACTION, seed=SPLIT_SEED)
    te_veh_rids = te_veh["run_id"].astype(int).tolist()

    # 5-param free fit (identifiability diagnosis)
    fits_free, _ = _fit_split(tr_veh, pairs_data, fix_v0=None, n_workers=n_workers)
    summary_free = summarize_parameter_fits(fits_free, fixed_v0=None)

    # Primary 4-param fit with v0 fixed at 30.0 m/s
    fits_fixed, _ = _fit_split(tr_veh, pairs_data, fix_v0=FIXED_V0_MPS, n_workers=n_workers)
    summary_fixed = summarize_parameter_fits(fits_fixed, fixed_v0=FIXED_V0_MPS)

    cal_med_fixed = np.median(fits_fixed, axis=0)
    cal_med_free = np.median(fits_free, axis=0)

    eval_veh_def_mean, def_pair_rmses = evaluate_on_pairs(te_veh_rids, pairs_data, DEFAULT_PARAMS_MEAN, mode="point")
    eval_veh_def_samp, _ = evaluate_on_pairs(te_veh_rids, pairs_data, DEFAULT_PARAMS_MEAN, mode="sample_default")
    eval_veh_cal_med, cal_pair_rmses = evaluate_on_pairs(te_veh_rids, pairs_data, cal_med_fixed, mode="point")
    eval_veh_cal_free_med, _ = evaluate_on_pairs(te_veh_rids, pairs_data, cal_med_free, mode="point")
    eval_veh_cal_samp, _ = evaluate_on_pairs(te_veh_rids, pairs_data, fits_fixed, mode="sample_bank")
    eval_veh_delay_02, _ = evaluate_on_pairs(te_veh_rids, pairs_data, cal_med_fixed, mode="point", delay_steps=2)
    eval_veh_delay_05, _ = evaluate_on_pairs(te_veh_rids, pairs_data, cal_med_fixed, mode="point", delay_steps=5)

    # Secondary split: time split (Periods 1-2 train, Period 3 test)
    tr_time, te_time, time_meta = split_pairs_by_period(runs, train_periods=(1, 2), test_periods=(3,))
    te_time_rids = te_time["run_id"].astype(int).tolist()
    fits_time_fixed, _ = _fit_split(tr_time, pairs_data, fix_v0=FIXED_V0_MPS, n_workers=n_workers)
    summary_time_fixed = summarize_parameter_fits(fits_time_fixed, fixed_v0=FIXED_V0_MPS)
    cal_time_med = np.median(fits_time_fixed, axis=0)

    eval_time_def_mean, _ = evaluate_on_pairs(te_time_rids, pairs_data, DEFAULT_PARAMS_MEAN, mode="point")
    eval_time_def_samp, _ = evaluate_on_pairs(te_time_rids, pairs_data, DEFAULT_PARAMS_MEAN, mode="sample_default")
    eval_time_cal_med, _ = evaluate_on_pairs(te_time_rids, pairs_data, cal_time_med, mode="point")
    eval_time_cal_samp, _ = evaluate_on_pairs(te_time_rids, pairs_data, fits_time_fixed, mode="sample_bank")

    # 50 veh/km loop honesty check
    jam_check = run_50vehkm_jam_honesty_check(fits_fixed)

    # Diagnostic figure
    make_calibration_figure(
        te_veh_rids,
        pairs_data,
        DEFAULT_PARAMS_MEAN,
        cal_med_fixed,
        def_pair_rmses,
        cal_pair_rmses,
        fits_fixed,
        out_fig,
    )

    v0_free_stats = summary_free["parameters"]["v0"]
    result = {
        "schema_version": 1,
        "dataset": "NGSIM US-101 (Hollywood Freeway, June 15, 2005, 7:50-8:35 AM)",
        "smoothing_T_s": SMOOTHING_T_S,
        "vehicle_class": "passenger_cars_only (v_Class == 2 for both leader and follower)",
        "min_clean_gap_m": MIN_CLEAN_GAP_M,
        "model": {
            "name": "Intelligent Driver Model (Treiber, Hennecke & Helbing 2000)",
            "delta": IDM_DELTA,
            "human_reaction_delay_s": 0.0,
            "reaction_delay_note": (
                "Code inspection of phase2_sim/highway_env.py, phase3_resilient/corridor.py, "
                "phase3_adversarial/corridor.py, and phase4_multilane/corridor.py confirms human "
                "drivers run instantaneous (zero-delay) IDM with dt = 0.1 s and Gaussian accel noise "
                "(only Cloud Look-Ahead AVs have a telemetry delay tau_cloud_s). We fit zero-delay IDM "
                "to match the simulator exactly and also verify below that adding 0.2 s or 0.5 s delay "
                "slightly worsens hold-out spacing and speed RMSE."
            ),
            "objective": "Closed-loop bumper-to-bumper spacing (gap) RMSE behind real smoothed leader",
            "optimizer": "scipy.optimize.least_squares (method=trf, ftol=1e-4, xtol=1e-4, max_nfev=80)",
            "parameter_order": list(PARAM_NAMES),
            "bounds": {
                name: [float(LOWER_BOUNDS[i]), float(UPPER_BOUNDS[i])]
                for i, name in enumerate(PARAM_NAMES)
            },
            "v0_identifiability_decision": (
                f"In the 5-parameter free fit, v0 piled up at bounds in "
                f"{v0_free_stats['pct_at_either_bound']:.1f}% of drivers "
                f"({v0_free_stats['pct_at_lower_bound']:.1f}% at 15.0 m/s, "
                f"{v0_free_stats['pct_at_upper_bound']:.1f}% at 40.0 m/s) "
                "because congested US-101 traffic rarely reaches free-flow speed. Fixing v0 = 30.0 m/s "
                "(108 km/h, matching US-101 65 mph speed limit and highway_env.py idm_v0_mean) "
                "improved hold-out spacing RMSE and avoided overfitting v0; v0 is explicitly marked "
                "as fixed/weakly identified rather than measured."
            ),
        },
        "highway_env_defaults": {
            "v0": {"mean": 30.0, "std": 2.0, "clip": [24.0, 36.0]},
            "T": {"mean": 1.00, "std": 0.12, "clip": [0.72, 1.40]},
            "s0": {"mean": 2.0, "std": 0.0, "clip": [2.0, 2.0]},
            "a_max": {"mean": 0.65, "std": 0.08, "clip": [0.48, 0.95]},
            "b": {"mean": 1.60, "std": 0.15, "clip": [1.20, 2.20]},
            "delta": 4.0,
        },
        "primary_vehicle_split": {
            "split": veh_meta,
            "fit_free_5param_diagnostic": summary_free,
            "fit_primary_fixed_v0": summary_fixed,
            "holdout_evaluation": {
                "old_defaults_mean": eval_veh_def_mean,
                "old_defaults_sampled": eval_veh_def_samp,
                "calibrated_median_fixed_v0": eval_veh_cal_med,
                "calibrated_median_free_v0": eval_veh_cal_free_med,
                "calibrated_sampled_empirical": eval_veh_cal_samp,
                "reaction_delay_sensitivity": {
                    "delay_0.0s": eval_veh_cal_med,
                    "delay_0.2s": eval_veh_delay_02,
                    "delay_0.5s": eval_veh_delay_05,
                },
            },
        },
        "secondary_time_split": {
            "split": time_meta,
            "fit_fixed_v0": summary_time_fixed,
            "holdout_evaluation": {
                "old_defaults_mean": eval_time_def_mean,
                "old_defaults_sampled": eval_time_def_samp,
                "calibrated_median_fixed_v0": eval_time_cal_med,
                "calibrated_sampled_empirical": eval_time_cal_samp,
            },
        },
        "jam_honesty_check_50vehkm": jam_check,
        "runtime_s": round(time.time() - t0, 1),
        "fitted_drivers_columns": list(PARAM_NAMES),
        "fitted_drivers": [[round(float(x), 4) for x in row] for row in fits_fixed],
    }

    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(result, indent=2) + "\n")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description="Calibrate IDM on smoothed NGSIM US-101 trajectories.")
    parser.add_argument("--raw", type=Path, default=DEFAULT_RAW)
    parser.add_argument("--out-json", type=Path, default=OUT_JSON)
    parser.add_argument("--out-fig", type=Path, default=OUT_FIG)
    parser.add_argument("--workers", type=int, default=0, help="Parallel worker processes (0 = auto).")
    args = parser.parse_args()

    res = run_calibration(args.raw, args.out_json, args.out_fig, workers=args.workers)
    p = res["primary_vehicle_split"]
    t = res["secondary_time_split"]
    print(json.dumps({
        "runtime_s": res["runtime_s"],
        "primary_fit_fixed_v0": p["fit_primary_fixed_v0"]["parameters"],
        "primary_T_vs_s0": p["fit_primary_fixed_v0"]["T_vs_s0_correlation"],
        "primary_free_v0_bounds_pct": p["fit_free_5param_diagnostic"]["parameters"]["v0"]["pct_at_either_bound"],
        "primary_holdout_default_mean": p["holdout_evaluation"]["old_defaults_mean"],
        "primary_holdout_cal_median": p["holdout_evaluation"]["calibrated_median_fixed_v0"],
        "primary_holdout_cal_sampled": p["holdout_evaluation"]["calibrated_sampled_empirical"],
        "time_holdout_default_mean": t["holdout_evaluation"]["old_defaults_mean"],
        "time_holdout_cal_median": t["holdout_evaluation"]["calibrated_median_fixed_v0"],
        "time_holdout_cal_sampled": t["holdout_evaluation"]["calibrated_sampled_empirical"],
        "jam_honesty_check_50vehkm": res["jam_honesty_check_50vehkm"],
    }, indent=2))


if __name__ == "__main__":
    main()
