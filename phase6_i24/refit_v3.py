"""Phase 6, Milestone 3: Refit IDM drivers (calibrated_v3) on US-101 Periods 1-2 ONLY.

Strictly enforces docs/REFIT_PLAN.md:
- Loads data/raw/ngsim_us101.csv in chunks and IMMEDIATELY discards Period 3
  before smoothing, pair extraction, or section-replay preparation.
- Uses real per-car vehicle lengths in both fitting and section replay.
- Evaluates Candidate A (constrained + mild ridge), Candidate B (shrinkage toward
  median, alpha in {0.0, 0.25, 0.50, 0.75}), and Candidate C (bounded global
  scaling of a_max, b, T each in [0.70, 1.30]).
- Selects winner strictly on Periods 1-2 (10 lane-periods, >= 10 seeds) with
  0 collisions and spacing RMSE <= 1.05 * RMSE_A, minimizing combined relative
  miss on wave speed and slowdown size (p90 - p10).
- Saves results/phase6_i24/idm_calibrated_v3.json WITHOUT touching Period 3.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import os
from pathlib import Path
import sys
import time
from typing import Any, Sequence

import numpy as np
import pandas as pd
from scipy.optimize import least_squares

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase2_sim.highway_env import (
    CorridorConfig,
    load_calibrated_driver_bank,
    sample_driver_params,
)
from phase5_trajectories.calibrate_idm import (
    BOUND_ATOL,
    FIXED_V0_MPS,
    MIN_CLEAN_GAP_M,
    simulate_follower,
    summarize_parameter_fits,
)
from phase5_trajectories.loader import (
    DEFAULT_RAW,
    DT_S,
    FT_TO_M,
    MAINLINE_LANES,
    MIN_PAIR_FRAMES,
    PASSENGER_CAR_CLASS,
    SMOOTHING_T_S,
    central_derivatives,
)
from phase5_trajectories.wave_validation import (
    DEFAULT_DT_S,
    DEFAULT_DX_M,
    US101_T_MARGIN_S,
)
from phase6_i24.loader import fast_sema_smooth
from phase6_i24.section_replay import SectionData, prepare_section_data, simulate_section_replay
from phase6_i24.wave_estimator import estimate_wave_speed_integer_lag

OUT_JSON = REPO_ROOT / "results" / "phase6_i24" / "idm_calibrated_v3.json"

TRAIN_PERIODS = (1, 2)
SEEDS_10 = tuple(range(42, 52))
SEEDS_5 = tuple(range(42, 47))

# Candidate A constrained bounds & mild ridge priors: [T, s0, a_max, b]
CAND_A_LB = np.array([0.5, 1.0, 0.5, 0.6], dtype=float)
CAND_A_UB = np.array([2.5, 4.0, 2.5, 3.5], dtype=float)
CAND_A_PRIOR = np.array([1.2, 2.0, 1.2, 1.6], dtype=float)
CAND_A_SCALE = np.array([0.5, 1.0, 0.5, 0.8], dtype=float)
RIDGE_WEIGHT = 5.0

# Physical clip limits after Candidate C global scaling (prevents unphysical extremes
# without piling half the scaled population onto Candidate A's tighter bounds)
PHYS_CLIP_LB = np.array([30.0, 0.4, 1.0, 0.3, 0.4], dtype=float)
PHYS_CLIP_UB = np.array([30.0, 3.0, 4.0, 3.5, 4.5], dtype=float)

USECOLS = [
    "vehicle_id", "frame_id", "global_time", "local_y",
    "lane_id", "v_class", "v_length", "preceding",
]


def load_p12_only(raw_path: Path = DEFAULT_RAW) -> pd.DataFrame:
    """Load US-101 in chunks, drop exact dupes, and IMMEDIATELY keep ONLY Periods 1-2."""
    parts = []
    for chunk in pd.read_csv(raw_path, usecols=USECOLS, chunksize=500_000):
        parts.append(chunk.drop_duplicates())
    df = pd.concat(parts, ignore_index=True).drop_duplicates().copy()

    clock = df["global_time"] - 100 * df["frame_id"]
    origins = sorted(clock.unique())
    period_of = {o: i + 1 for i, o in enumerate(origins)}
    df["period"] = clock.map(period_of).astype(np.int8)

    # HARD ISOLATION: Period 3 is discarded before any smoothing, pairing, or replay
    df = df[df["period"].isin(TRAIN_PERIODS)].copy()
    assert set(df["period"].unique()).issubset({1, 2}), "Period 3 leaked into training load!"

    df = df.sort_values(["period", "vehicle_id", "global_time"]).reset_index(drop=True)
    df["y_m"] = df["local_y"] * FT_TO_M
    df["length_m"] = df["v_length"] * FT_TO_M
    t0 = df.groupby("period")["global_time"].transform("min")
    df["t_s"] = (df["global_time"] - t0) / 1000.0

    n = len(df)
    y_sm = np.full(n, np.nan, dtype=np.float64)
    v_sm = np.full(n, np.nan, dtype=np.float64)
    y_all = df["y_m"].to_numpy(dtype=np.float64)
    for _, idx in df.groupby(["period", "vehicle_id"], sort=False).indices.items():
        y = y_all[idx]
        ys = fast_sema_smooth(y, T=SMOOTHING_T_S, dt=DT_S) if len(y) > 30 else y.copy()
        vs, _ = central_derivatives(ys, dt=DT_S)
        y_sm[idx] = ys
        v_sm[idx] = vs
    df["y_smooth_m"] = y_sm
    df["v_smooth_mps"] = v_sm
    return df


def extract_p12_pairs(df: pd.DataFrame) -> tuple[pd.DataFrame, dict[int, tuple], dict[tuple[int, int], float]]:
    """Extract clean passenger-car mainline pairs from P1-P2 with real per-car lengths."""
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
        follower_length_m=("length_m", "first"),
    ).reset_index()
    runs = runs[(runs["n_frames"] >= MIN_PAIR_FRAMES) & (runs["min_gap_smooth_m"] >= MIN_CLEAN_GAP_M)].reset_index(drop=True)
    valid_rids = set(runs["run_id"].astype(int))
    m_valid = m[m["run_id"].isin(valid_rids)]

    pairs_data: dict[int, tuple] = {}
    for rid, g in m_valid.groupby("run_id", sort=False):
        y_l = g["leader_y_smooth_m"].to_numpy(dtype=np.float64)
        v_l = g["leader_v_smooth_mps"].to_numpy(dtype=np.float64)
        L_l = float(g["leader_length_m"].iloc[0])
        y_f = g["y_smooth_m"].to_numpy(dtype=np.float64)
        v_f = g["v_smooth_mps"].to_numpy(dtype=np.float64)
        g_obs = y_l - L_l - y_f
        pairs_data[int(rid)] = (y_l, v_l, L_l, y_f, v_f, g_obs)

    follower_lengths: dict[tuple[int, int], float] = {}
    for r in runs.itertuples(index=False):
        key = (int(r.period), int(r.follower_id))
        if key not in follower_lengths:
            follower_lengths[key] = float(r.follower_length_m)

    return runs, pairs_data, follower_lengths


def _fit_one_driver_ridge(args) -> tuple[np.ndarray, float]:
    pair_list, ridge_w = args
    n_frames = sum(len(p[0]) for p in pair_list)
    rw = ridge_w * np.sqrt(max(n_frames, 1) / 300.0)

    def residuals(p: np.ndarray) -> np.ndarray:
        full_p = np.array([FIXED_V0_MPS, p[0], p[1], p[2], p[3]], dtype=float)
        outs = []
        for y_l, v_l, L_l, y_f, v_f, g_obs in pair_list:
            g_sim, _, _ = simulate_follower(full_p, y_l, v_l, L_l, float(y_f[0]), max(0.0, float(v_f[0])))
            outs.append(g_sim - g_obs)
        if rw > 0.0:
            outs.append(rw * (p - CAND_A_PRIOR) / CAND_A_SCALE)
        return np.concatenate(outs) if len(outs) > 1 else outs[0]

    res = least_squares(
        residuals,
        CAND_A_PRIOR,
        bounds=(CAND_A_LB, CAND_A_UB),
        method="trf",
        ftol=1e-4,
        xtol=1e-4,
        max_nfev=80,
    )
    full_x = np.array([FIXED_V0_MPS, res.x[0], res.x[1], res.x[2], res.x[3]], dtype=float)
    data_res = res.fun[:-4] if rw > 0.0 else res.fun
    rmse = float(np.sqrt(np.mean(data_res ** 2)))
    return full_x, rmse


def fit_candidate_a(
    runs: pd.DataFrame,
    pairs_data: dict[int, tuple],
    follower_lengths: dict[tuple[int, int], float],
    n_workers: int,
    ridge_w: float = RIDGE_WEIGHT,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Fit Candidate A (constrained + mild ridge) on all unique P1-P2 followers."""
    by_follower: dict[tuple[int, int], list[int]] = {}
    for r in runs.itertuples(index=False):
        by_follower.setdefault((int(r.period), int(r.follower_id)), []).append(int(r.run_id))
    keys = sorted(by_follower.keys())
    jobs = [([pairs_data[rid] for rid in by_follower[fk]], ridge_w) for fk in keys]
    if n_workers == 1:
        out = [_fit_one_driver_ridge(j) for j in jobs]
    else:
        with ProcessPoolExecutor(max_workers=n_workers) as pool:
            out = list(pool.map(_fit_one_driver_ridge, jobs, chunksize=32))
    bank = np.array([r[0] for r in out], dtype=float)
    rmses = np.array([r[1] for r in out], dtype=float)
    lengths = np.array([follower_lengths[fk] for fk in keys], dtype=float)
    return bank, rmses, lengths


def build_candidate_bank(
    bank_a: np.ndarray,
    alpha: float,
    m_a: float = 1.0,
    m_b: float = 1.0,
    m_T: float = 1.0,
) -> np.ndarray:
    """Apply shrinkage alpha toward median(bank_a), then global scaling (m_a, m_b, m_T)."""
    med = np.median(bank_a, axis=0)
    b = (1.0 - alpha) * bank_a + alpha * med
    b = b.copy()
    b[:, 1] *= m_T
    b[:, 3] *= m_a
    b[:, 4] *= m_b
    b = np.clip(b, PHYS_CLIP_LB, PHYS_CLIP_UB)
    return b


def pooled_spacing_rmse(
    rids: Sequence[int],
    pairs_data: dict[int, tuple],
    p_vec: np.ndarray,
) -> float:
    """Pooled bumper-to-bumper spacing RMSE (m) using a single parameter vector."""
    g_sq = 0.0
    n_tot = 0
    for rid in rids:
        y_l, v_l, L_l, y_f, v_f, g_obs = pairs_data[int(rid)]
        g_sim, _, _ = simulate_follower(p_vec, y_l, v_l, L_l, float(y_f[0]), max(0.0, float(v_f[0])))
        dg = g_sim - g_obs
        g_sq += float(np.sum(dg * dg))
        n_tot += len(dg)
    return float(np.sqrt(g_sq / max(n_tot, 1)))


def pooled_spacing_rmse_bank(
    rids: Sequence[int],
    pairs_data: dict[int, tuple],
    bank: np.ndarray,
    seed: int = 42,
) -> float:
    """Informational random-draw pooled spacing RMSE (m) from a driver bank."""
    rng = np.random.default_rng(seed)
    g_sq = 0.0
    n_tot = 0
    for rid in rids:
        y_l, v_l, L_l, y_f, v_f, g_obs = pairs_data[int(rid)]
        p_vec = bank[int(rng.integers(0, len(bank)))]
        g_sim, _, _ = simulate_follower(p_vec, y_l, v_l, L_l, float(y_f[0]), max(0.0, float(v_f[0])))
        dg = g_sim - g_obs
        g_sq += float(np.sum(dg * dg))
        n_tot += len(dg)
    return float(np.sqrt(g_sq / max(n_tot, 1)))


def _replay_worker(args) -> dict[str, Any]:
    sec, bank, seed = args
    r = simulate_section_replay(sec, bank, seed=seed, use_real_lengths=True, record_stride=1)
    # Drop large 2D grids before IPC return
    r.pop("sim_grid_mps", None)
    r.pop("sim_obs_mask", None)
    return r


def evaluate_bank_on_sections(
    sections: list[SectionData],
    real_stats: dict[tuple[int, int], dict[str, float]],
    bank: np.ndarray,
    seeds: Sequence[int],
    n_workers: int,
) -> dict[str, Any]:
    """Run bank across all sections × seeds and compute REFIT_PLAN.md score."""
    jobs = [(sec, bank, int(s)) for sec in sections for s in seeds]
    if n_workers == 1:
        rows = [_replay_worker(j) for j in jobs]
    else:
        with ProcessPoolExecutor(max_workers=n_workers) as pool:
            rows = list(pool.map(_replay_worker, jobs, chunksize=4))

    total_collisions = int(sum(r["collisions"] for r in rows))
    det_rows = [r for r in rows if r["wave_detected"] and np.isfinite(r["wave_speed_kmh"])]
    neg_det_rows = [r for r in det_rows if r["wave_speed_kmh"] < 0.0]

    # Per lane-period mean across seeds, then mean across all 10 lane-periods
    lp_c_sim, lp_c_real, lp_d_sim, lp_d_real = [], [], [], []
    p2_c_sim, p2_c_real, p2_d_sim, p2_d_real = [], [], [], []
    for sec in sections:
        key = (sec.period, sec.lane)
        rs = [r for r in rows if r["period"] == sec.period and r["lane"] == sec.lane]
        cs = [r["wave_speed_kmh"] for r in rs if r["wave_detected"] and np.isfinite(r["wave_speed_kmh"])]
        ds = [r["speed_drop_kmh"] for r in rs if np.isfinite(r["speed_drop_kmh"])]
        if cs:
            c_m = float(np.mean(cs))
            lp_c_sim.append(c_m)
            lp_c_real.append(real_stats[key]["wave_speed_kmh"])
            if sec.period == 2:
                p2_c_sim.append(c_m)
                p2_c_real.append(real_stats[key]["wave_speed_kmh"])
        if ds:
            d_m = float(np.mean(ds))
            lp_d_sim.append(d_m)
            lp_d_real.append(real_stats[key]["speed_drop_kmh"])
            if sec.period == 2:
                p2_d_sim.append(d_m)
                p2_d_real.append(real_stats[key]["speed_drop_kmh"])

    c_sim_mean = float(np.mean(lp_c_sim)) if lp_c_sim else float("nan")
    c_real_mean = float(np.mean(lp_c_real)) if lp_c_real else float("nan")
    d_sim_mean = float(np.mean(lp_d_sim)) if lp_d_sim else float("nan")
    d_real_mean = float(np.mean(lp_d_real)) if lp_d_real else float("nan")

    if np.isfinite(c_sim_mean) and np.isfinite(d_sim_mean) and c_real_mean != 0.0 and d_real_mean != 0.0:
        score = abs(c_sim_mean - c_real_mean) / abs(c_real_mean) + abs(d_sim_mean - d_real_mean) / d_real_mean
    else:
        score = float("inf")

    p2_c_sim_m = float(np.mean(p2_c_sim)) if p2_c_sim else float("nan")
    p2_c_real_m = float(np.mean(p2_c_real)) if p2_c_real else float("nan")
    p2_d_sim_m = float(np.mean(p2_d_sim)) if p2_d_sim else float("nan")
    p2_d_real_m = float(np.mean(p2_d_real)) if p2_d_real else float("nan")
    if np.isfinite(p2_c_sim_m) and np.isfinite(p2_d_sim_m) and p2_c_real_m != 0.0 and p2_d_real_m != 0.0:
        p2_score = abs(p2_c_sim_m - p2_c_real_m) / abs(p2_c_real_m) + abs(p2_d_sim_m - p2_d_real_m) / p2_d_real_m
    else:
        p2_score = float("inf")

    return {
        "n_runs": len(rows),
        "n_seeds": len(seeds),
        "collisions": total_collisions,
        "wave_detected_pct": round(100.0 * len(det_rows) / max(len(rows), 1), 1),
        "neg_wave_detected_pct": round(100.0 * len(neg_det_rows) / max(len(rows), 1), 1),
        "mean_r2": round(float(np.mean([r["r2"] for r in det_rows])), 3) if det_rows else None,
        "wave_speed_kmh": round(c_sim_mean, 3) if np.isfinite(c_sim_mean) else None,
        "wave_speed_real_kmh": round(c_real_mean, 3) if np.isfinite(c_real_mean) else None,
        "speed_drop_kmh": round(d_sim_mean, 3) if np.isfinite(d_sim_mean) else None,
        "speed_drop_real_kmh": round(d_real_mean, 3) if np.isfinite(d_real_mean) else None,
        "mean_speed_kmh": round(float(np.mean([r["mean_speed_kmh"] for r in rows])), 2),
        "jam_fraction_pct": round(float(np.mean([r["jam_fraction_pct"] for r in rows])), 2),
        "shield_override_pct": round(float(np.mean([r["shield_override_pct"] for r in rows])), 4),
        "mid_in_inserted_mean": round(float(np.mean([r["mid_in_inserted"] for r in rows])), 1),
        "mid_in_skipped_mean": round(float(np.mean([r["mid_in_skipped"] for r in rows])), 1),
        "upstream_in_skipped_mean": round(float(np.mean([r["upstream_in_skipped"] for r in rows])), 1),
        "mid_out_removed_mean": round(float(np.mean([r["mid_out_removed"] for r in rows])), 1),
        "score_p12": round(float(score), 4) if np.isfinite(score) else None,
        "p2_wave_speed_kmh": round(p2_c_sim_m, 3) if np.isfinite(p2_c_sim_m) else None,
        "p2_speed_drop_kmh": round(p2_d_sim_m, 3) if np.isfinite(p2_d_sim_m) else None,
        "p2_score": round(float(p2_score), 4) if np.isfinite(p2_score) else None,
    }


def _default_sample_bank(n: int = 2000, seed: int = 42) -> np.ndarray:
    rng = np.random.default_rng(seed)
    dp = sample_driver_params(CorridorConfig(n_cars=n), rng)
    return np.column_stack([dp.v0, dp.T, dp.s0, dp.a_max, dp.b])


def _simplicity_key(c: dict[str, Any]) -> float:
    return float(c["alpha"]) + abs(c["m_a"] - 1.0) + abs(c["m_b"] - 1.0) + abs(c["m_T"] - 1.0)


def _rmse_job(args) -> tuple[tuple[float, float, float, float], float]:
    key, p_med, rids, pairs_data = args
    return key, pooled_spacing_rmse(rids, pairs_data, p_med)


def main() -> None:
    parser = argparse.ArgumentParser(description="Phase 6 Milestone 3 refit (US-101 Periods 1-2 only)")
    parser.add_argument("--workers", type=int, default=0)
    parser.add_argument("--out", type=Path, default=OUT_JSON)
    args = parser.parse_args()

    n_workers = args.workers if args.workers > 0 else max(1, (os.cpu_count() or 2) - 1)
    t_start = time.time()
    print(f"[refit_v3] Using {n_workers} workers; strictly Periods 1-2 ONLY.")

    df_p12 = load_p12_only(DEFAULT_RAW)
    print(f"[refit_v3] Loaded P1-P2: {len(df_p12):,} rows, periods={sorted(df_p12['period'].unique().tolist())}")

    runs, pairs_data, follower_lengths = extract_p12_pairs(df_p12)
    p12_rids = runs["run_id"].astype(int).tolist()
    print(f"[refit_v3] Extracted {len(runs):,} clean P1-P2 pairs, {len(follower_lengths):,} unique followers.")

    # Prepare 10 P1-P2 section replays
    sections: list[SectionData] = []
    real_stats: dict[tuple[int, int], dict[str, float]] = {}
    for p in TRAIN_PERIODS:
        dp = df_p12[df_p12["period"] == p]
        t_min = float(dp["t_s"].min()) + US101_T_MARGIN_S
        t_max = float(dp["t_s"].max()) - US101_T_MARGIN_S
        for lane in MAINLINE_LANES:
            dl = dp[dp["lane_id"] == lane].copy()
            sec = prepare_section_data(dl, p, lane, t_min, t_max)
            sections.append(sec)
            ne = estimate_wave_speed_integer_lag(
                sec.real_grid_mps, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M,
                min_dist_m=100.0, max_dist_m=400.0, block_s=150.0, n_boot=20, seed=42,
                observed_mask=sec.real_obs_mask,
            )
            ov = sec.real_grid_mps[sec.real_obs_mask] * 3.6
            p10, p90 = [float(z) for z in np.percentile(ov, [10, 90])]
            real_stats[(p, lane)] = {
                "wave_speed_kmh": float(ne.wave_speed_kmh),
                "wave_detected": bool(ne.wave_detected),
                "speed_drop_kmh": p90 - p10,
                "mean_speed_kmh": float(np.mean(ov)),
                "jam_fraction_pct": float(100.0 * np.mean(ov < 20.0)),
                "coverage_pct": float(100.0 * sec.real_obs_mask.mean()),
                **sec.stats,
            }
    real_c_mean = float(np.mean([real_stats[k]["wave_speed_kmh"] for k in real_stats]))
    real_d_mean = float(np.mean([real_stats[k]["speed_drop_kmh"] for k in real_stats]))
    print(f"[refit_v3] Real P1-P2 (10 lane-periods): mean c={real_c_mean:.2f} km/h, mean drop={real_d_mean:.2f} km/h")

    # Baseline replay: current calibrated bank & old defaults
    cur_bank = load_calibrated_driver_bank()
    def_bank = _default_sample_bank()
    p12_base_cur = evaluate_bank_on_sections(sections, real_stats, cur_bank, SEEDS_10, n_workers)
    p12_base_def = evaluate_bank_on_sections(sections, real_stats, def_bank, SEEDS_10, n_workers)
    print(f"[refit_v3] Current bank P1-P2: c={p12_base_cur['wave_speed_kmh']}, drop={p12_base_cur['speed_drop_kmh']}, score={p12_base_cur['score_p12']}, col={p12_base_cur['collisions']}")
    print(f"[refit_v3] Old default  P1-P2: c={p12_base_def['wave_speed_kmh']}, drop={p12_base_def['speed_drop_kmh']}, score={p12_base_def['score_p12']}, col={p12_base_def['collisions']}")

    # Candidate A: constrained + mild ridge fit on P1-P2
    t_a = time.time()
    bank_a, _fit_rmses, lengths_a = fit_candidate_a(runs, pairs_data, follower_lengths, n_workers=n_workers, ridge_w=RIDGE_WEIGHT)
    full_lb = np.concatenate([[15.0], CAND_A_LB])
    full_ub = np.concatenate([[40.0], CAND_A_UB])
    bound_stats_a = summarize_parameter_fits(bank_a, lower_bounds=full_lb, upper_bounds=full_ub, fixed_v0=FIXED_V0_MPS, atol=BOUND_ATOL)
    rmse_a_med = pooled_spacing_rmse(p12_rids, pairs_data, np.median(bank_a, axis=0))
    rmse_a_rnd = pooled_spacing_rmse_bank(p12_rids, pairs_data, bank_a, seed=42)
    print(f"[refit_v3] Candidate A fit done in {time.time()-t_a:.1f}s | P1-P2 med RMSE={rmse_a_med:.4f} m, rnd RMSE={rmse_a_rnd:.4f} m")
    for pname, ps in bound_stats_a["parameters"].items():
        if pname != "v0":
            print(f"    {pname:5s}: med={ps['median']:.3f} IQR={ps['iqr']:.3f} at_lo={ps['pct_at_lower_bound']:.1f}% at_hi={ps['pct_at_upper_bound']:.1f}%")

    # Pre-screen Candidate B + coarse Candidate C by P1-P2 median-driver spacing RMSE
    rmse_cap = 1.05 * rmse_a_med
    alphas = (0.0, 0.25, 0.50, 0.75)
    ma_grid = (0.75, 0.90, 1.00, 1.15, 1.30)
    mb_grid = (0.70, 0.85, 1.00, 1.15)
    mT_grid = (0.85, 1.00, 1.15)

    specs: list[tuple[float, float, float, float]] = []
    for alpha in alphas:
        specs.append((alpha, 1.0, 1.0, 1.0))
    for alpha in alphas:
        for ma in ma_grid:
            for mb in mb_grid:
                for mT in mT_grid:
                    key = (alpha, ma, mb, mT)
                    if key not in specs:
                        specs.append(key)

    print(f"[refit_v3] Screening {len(specs)} (alpha, m_a, m_b, m_T) combos by P1-P2 spacing RMSE <= {rmse_cap:.4f} m...")
    t_s = time.time()
    med_a = np.median(bank_a, axis=0)
    # Note: median(build_candidate_bank(...)) equals scaled & clipped med_a when monotonic
    rmse_map: dict[tuple[float, float, float, float], float] = {}
    for key in specs:
        alpha, ma, mb, mT = key
        p_med = np.median(build_candidate_bank(bank_a, alpha, ma, mb, mT), axis=0)
        rmse_map[key] = pooled_spacing_rmse(p12_rids, pairs_data, p_med)
    feasible_c = [k for k in specs if (k[1:] != (1.0, 1.0, 1.0)) and (rmse_map[k] <= rmse_cap)]
    print(f"[refit_v3] Spacing screen done in {time.time()-t_s:.1f}s | {len(feasible_c)}/{len(specs)-4} C combos feasible.")

    # Candidate B (all 4 alphas, 10 seeds)
    candidate_table: list[dict[str, Any]] = []
    def _eval_and_record(label: str, key: tuple[float, float, float, float], seeds: Sequence[int], stage: str) -> dict[str, Any]:
        alpha, ma, mb, mT = key
        bank = build_candidate_bank(bank_a, alpha, ma, mb, mT)
        med = np.median(bank, axis=0)
        rep = evaluate_bank_on_sections(sections, real_stats, bank, seeds, n_workers)
        r_med = rmse_map.get(key)
        if r_med is None:
            r_med = pooled_spacing_rmse(p12_rids, pairs_data, med)
            rmse_map[key] = r_med
        r_rnd = pooled_spacing_rmse_bank(p12_rids, pairs_data, bank, seed=42) if len(seeds) >= 10 else None
        rec = {
            "label": label,
            "stage": stage,
            "alpha": alpha,
            "m_a": ma,
            "m_b": mb,
            "m_T": mT,
            "median_T": round(float(med[1]), 4),
            "median_s0": round(float(med[2]), 4),
            "median_a_max": round(float(med[3]), 4),
            "median_b": round(float(med[4]), 4),
            "p12_spacing_rmse_median_m": round(float(r_med), 4),
            "p12_spacing_rmse_random_m": round(float(r_rnd), 4) if r_rnd is not None else None,
            "within_rmse_cap": bool(r_med <= rmse_cap),
            **rep,
        }
        candidate_table.append(rec)
        print(
            f"  [{stage}] {label:28s} RMSE={r_med:.3f}m c={rec['wave_speed_kmh']} "
            f"drop={rec['speed_drop_kmh']} score={rec['score_p12']} det={rec['neg_wave_detected_pct']}% col={rec['collisions']}"
        )
        return rec

    print("[refit_v3] Evaluating Candidate A & B (10 seeds each)...")
    for alpha in alphas:
        lbl = "A (alpha=0.00)" if alpha == 0.0 else f"B (alpha={alpha:.2f})"
        _eval_and_record(lbl, (alpha, 1.0, 1.0, 1.0), SEEDS_10, "B_10s")

    # Stage 1: coarse C screen (5 seeds) on feasible combos — sample evenly if > 48
    if len(feasible_c) > 48:
        # Prioritize broader spread across alpha and m_a, plus lowest spacing RMSE
        by_alpha: list[tuple[float, float, float, float]] = []
        for alpha in alphas:
            sub_k = sorted([k for k in feasible_c if k[0] == alpha], key=lambda k: rmse_map[k])
            # Take evenly spaced across m_a up to 12 per alpha
            if len(sub_k) > 12:
                idx = np.linspace(0, len(sub_k) - 1, 12).round().astype(int)
                sub_k = [sub_k[i] for i in idx]
            by_alpha.extend(sub_k)
        coarse_keys = by_alpha
    else:
        coarse_keys = feasible_c

    print(f"[refit_v3] Stage 1 coarse C replay (5 seeds) on {len(coarse_keys)} feasible combos...")
    stage1_recs = []
    for k in coarse_keys:
        lbl = f"C a={k[0]:.2f} ma={k[1]:.2f} mb={k[2]:.2f} mT={k[3]:.2f}"
        stage1_recs.append(_eval_and_record(lbl, k, SEEDS_5, "C_coarse_5s"))

    # Stage 2: top 12 feasible coarse C candidates re-evaluated with 10 seeds
    valid_s1 = [
        r for r in stage1_recs
        if r["collisions"] == 0 and r["within_rmse_cap"] and r["score_p12"] is not None
    ]
    valid_s1.sort(key=lambda r: r["score_p12"])
    top_s1 = valid_s1[:12]
    print(f"[refit_v3] Stage 2 top-{len(top_s1)} C candidates (10 seeds)...")
    stage2_recs = []
    for r in top_s1:
        k = (r["alpha"], r["m_a"], r["m_b"], r["m_T"])
        stage2_recs.append(_eval_and_record(r["label"], k, SEEDS_10, "C_top_10s"))

    # Stage 3: fine local refinement (±0.05) around top 2 Stage 2 winners (10 seeds)
    valid_s2 = [
        r for r in stage2_recs
        if r["collisions"] == 0 and r["within_rmse_cap"] and r["score_p12"] is not None
    ]
    valid_s2.sort(key=lambda r: r["score_p12"])
    tested_10s = {(r["alpha"], r["m_a"], r["m_b"], r["m_T"]) for r in candidate_table if r["n_seeds"] >= 10}
    fine_keys = []
    for base in valid_s2[:2]:
        a0, ma0, mb0, mT0 = base["alpha"], base["m_a"], base["m_b"], base["m_T"]
        for dma in (-0.05, 0.0, 0.05):
            for dmb in (-0.05, 0.0, 0.05):
                for dmT in (-0.05, 0.0, 0.05):
                    ma = round(float(np.clip(ma0 + dma, 0.70, 1.30)), 2)
                    mb = round(float(np.clip(mb0 + dmb, 0.70, 1.30)), 2)
                    mT = round(float(np.clip(mT0 + dmT, 0.70, 1.30)), 2)
                    k = (a0, ma, mb, mT)
                    if k in tested_10s or k in fine_keys:
                        continue
                    p_med = np.median(build_candidate_bank(bank_a, a0, ma, mb, mT), axis=0)
                    r_m = pooled_spacing_rmse(p12_rids, pairs_data, p_med)
                    rmse_map[k] = r_m
                    if r_m <= rmse_cap:
                        fine_keys.append(k)
    # Cap fine refinement at 16 combos closest to best
    fine_keys = fine_keys[:16]
    print(f"[refit_v3] Stage 3 fine local refinement (10 seeds) on {len(fine_keys)} combos...")
    for k in fine_keys:
        lbl = f"C a={k[0]:.2f} ma={k[1]:.2f} mb={k[2]:.2f} mT={k[3]:.2f}"
        _eval_and_record(lbl, k, SEEDS_10, "C_fine_10s")

    # Pick winner strictly per REFIT_PLAN.md section 4 among 10-seed candidates
    elig = [
        r for r in candidate_table
        if r["n_seeds"] >= 10
        and r["collisions"] == 0
        and r["within_rmse_cap"]
        and r["score_p12"] is not None
    ]
    if not elig:
        raise RuntimeError("No eligible 10-seed candidate satisfied 0 collisions and spacing RMSE cap!")
    best_score = min(r["score_p12"] for r in elig)
    near_best = [r for r in elig if r["score_p12"] <= best_score + 0.02]
    near_best.sort(key=lambda r: (_simplicity_key(r), r["score_p12"]))
    winner = near_best[0]

    win_bank = build_candidate_bank(bank_a, winner["alpha"], winner["m_a"], winner["m_b"], winner["m_T"])
    win_med = np.median(win_bank, axis=0)
    win_summary = summarize_parameter_fits(win_bank, lower_bounds=PHYS_CLIP_LB, upper_bounds=PHYS_CLIP_UB, fixed_v0=FIXED_V0_MPS, atol=BOUND_ATOL)

    # Realism flags
    flags = []
    if not (0.5 <= float(win_med[3]) <= 2.5):
        flags.append(f"median a_max={win_med[3]:.3f} outside [0.5, 2.5] m/s^2")
    for name, val in (("m_a", winner["m_a"]), ("m_b", winner["m_b"]), ("m_T", winner["m_T"])):
        if val <= 0.70 or val >= 1.30:
            flags.append(f"{name}={val:.2f} pinned at search edge [0.70, 1.30]")

    print(
        f"\n[refit_v3] WINNER (P1-P2 only): {winner['label']} | score={winner['score_p12']} "
        f"(best={best_score}, {len(near_best)} within 0.02) | c={winner['wave_speed_kmh']} "
        f"(real {real_c_mean:.2f}) | drop={winner['speed_drop_kmh']} (real {real_d_mean:.2f}) | "
        f"RMSE_med={winner['p12_spacing_rmse_median_m']} m | flags={flags}"
    )

    out_data = {
        "schema_version": 1,
        "model_name": "calibrated_v3",
        "dataset": "NGSIM US-101 Periods 1-2 ONLY (7:50-8:20 AM, June 15, 2005)",
        "period3_used": False,
        "i24_used": False,
        "train_periods": list(TRAIN_PERIODS),
        "n_train_pairs": int(len(runs)),
        "n_train_unique_followers": int(len(win_bank)),
        "mean_car_length_m": round(float(np.mean(lengths_a)), 4),
        "parameter_order": ["v0", "T", "s0", "a_max", "b"],
        "candidate_a_bounds": {
            "T": [float(CAND_A_LB[0]), float(CAND_A_UB[0])],
            "s0": [float(CAND_A_LB[1]), float(CAND_A_UB[1])],
            "a_max": [float(CAND_A_LB[2]), float(CAND_A_UB[2])],
            "b": [float(CAND_A_LB[3]), float(CAND_A_UB[3])],
            "ridge_prior": {"T": 1.2, "s0": 2.0, "a_max": 1.2, "b": 1.6},
            "ridge_weight": RIDGE_WEIGHT,
        },
        "candidate_a_summary": bound_stats_a,
        "candidate_a_p12_rmse_median_m": round(rmse_a_med, 4),
        "candidate_a_p12_rmse_random_m": round(rmse_a_rnd, 4),
        "rmse_cap_1p05x_m": round(rmse_cap, 4),
        "p12_real_by_lane_period": {f"p{p}_l{l}": v for (p, l), v in sorted(real_stats.items())},
        "p12_real_summary": {
            "wave_speed_kmh": round(real_c_mean, 3),
            "speed_drop_kmh": round(real_d_mean, 3),
        },
        "p12_baselines": {
            "current_calibrated": p12_base_cur,
            "old_defaults": p12_base_def,
        },
        "winner_selection_details": {
            "rule": "0 collisions, P1-P2 median RMSE <= 1.05 * RMSE_A, min combined relative miss on c & drop, tie-break 0.02 toward simpler",
            "winner": winner,
            "best_score_p12": best_score,
            "n_near_best_within_0p02": len(near_best),
            "realism_flags": flags,
            "runtime_s": round(time.time() - t_start, 1),
        },
        "winner_summary": win_summary,
        "median_driver": [round(float(x), 6) for x in win_med],
        "candidate_table": candidate_table,
        "fitted_drivers": [[round(float(x), 6) for x in row] for row in win_bank],
        "vehicle_lengths_m": [round(float(x), 4) for x in lengths_a],
    }

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(out_data, indent=2) + "\n")
    print(f"[refit_v3] Saved {args.out.name} ({args.out.stat().st_size / 1024:.1f} KB) in {time.time() - t_start:.1f}s.")


if __name__ == "__main__":
    main()
