"""Phase 6, Milestone 3: Single final Period 3 evaluation + 2 km loop extra check.

IMPORTANT: Run this ONLY AFTER results/phase6_i24/idm_calibrated_v3.json has been
saved and committed. Do NOT adjust or rerun Period 3 if any rule fails.
"""

from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
import json
import os
from pathlib import Path
import sys
import time
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase2_sim.highway_env import (
    CorridorConfig,
    load_calibrated_driver_bank,
    load_calibrated_v3_driver_bank,
    run_simulation,
    sample_driver_params,
)
from phase5_trajectories.calibrate_idm import (
    DEFAULT_PARAMS_MEAN,
    MIN_CLEAN_GAP_M,
    simulate_follower,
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
    SIM_DURATION_S,
    SIM_ROAD_LENGTH_M,
    SIM_SEEDS,
    SIM_WARMUP_S,
    US101_T_MARGIN_S,
    summarize_ci,
)
from phase6_i24.loader import fast_sema_smooth
from phase6_i24.recheck_us101 import _raw_uninterp_grid
from phase6_i24.section_replay import SectionData, prepare_section_data, simulate_section_replay
from phase6_i24.wave_estimator import estimate_wave_speed_integer_lag

V3_JSON = REPO_ROOT / "results" / "phase6_i24" / "idm_calibrated_v3.json"
EVAL_OUT = REPO_ROOT / "results" / "phase6_i24" / "v3_period3_eval.json"
FIG_OUT = REPO_ROOT / "results" / "phase6_i24" / "p3_section_replay_compare.png"

SAVED_OLD_DEFAULT_P3_RMSE_M = 8.1677  # results/phase5/idm_calibrated.json secondary_time_split
TARGET_P3_RMSE_M = SAVED_OLD_DEFAULT_P3_RMSE_M * 0.85  # 6.9425 m

USECOLS = [
    "vehicle_id", "frame_id", "global_time", "local_y",
    "lane_id", "v_class", "v_length", "preceding",
]


def load_p3_only(raw_path: Path = DEFAULT_RAW) -> pd.DataFrame:
    """Load US-101 in chunks and keep ONLY Period 3 for the single final test."""
    parts = []
    for chunk in pd.read_csv(raw_path, usecols=USECOLS, chunksize=500_000):
        parts.append(chunk.drop_duplicates())
    df = pd.concat(parts, ignore_index=True).drop_duplicates().copy()

    clock = df["global_time"] - 100 * df["frame_id"]
    origins = sorted(clock.unique())
    period_of = {o: i + 1 for i, o in enumerate(origins)}
    df["period"] = clock.map(period_of).astype(np.int8)
    df = df[df["period"] == 3].copy()
    assert df["period"].unique().tolist() == [3]

    df = df.sort_values(["vehicle_id", "global_time"]).reset_index(drop=True)
    df["y_m"] = df["local_y"] * FT_TO_M
    df["length_m"] = df["v_length"] * FT_TO_M
    df["t_s"] = (df["global_time"] - df["global_time"].min()) / 1000.0

    n = len(df)
    y_sm = np.full(n, np.nan, dtype=np.float64)
    v_sm = np.full(n, np.nan, dtype=np.float64)
    y_all = df["y_m"].to_numpy(dtype=np.float64)
    for _, idx in df.groupby("vehicle_id", sort=False).indices.items():
        y = y_all[idx]
        ys = fast_sema_smooth(y, T=SMOOTHING_T_S, dt=DT_S) if len(y) > 30 else y.copy()
        vs, _ = central_derivatives(ys, dt=DT_S)
        y_sm[idx] = ys
        v_sm[idx] = vs
    df["y_smooth_m"] = y_sm
    df["v_smooth_mps"] = v_sm
    return df


def extract_p3_pairs(df: pd.DataFrame) -> tuple[pd.DataFrame, dict[int, tuple]]:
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
        pairs_data[int(rid)] = (y_l, v_l, L_l, y_f, v_f, y_l - L_l - y_f)
    return runs, pairs_data


def _spacing_metrics(rids, pairs_data, p_med: np.ndarray, bank: np.ndarray | None = None, seed: int = 42) -> dict[str, Any]:
    g_sq, n_tot = 0.0, 0
    neg_pairs = 0
    for rid in rids:
        y_l, v_l, L_l, y_f, v_f, g_obs = pairs_data[int(rid)]
        g_sim, _, _ = simulate_follower(p_med, y_l, v_l, L_l, float(y_f[0]), max(0.0, float(v_f[0])))
        dg = g_sim - g_obs
        g_sq += float(np.sum(dg * dg))
        n_tot += len(dg)
        if np.any(g_sim <= 0.0):
            neg_pairs += 1
    out = {
        "n_pairs": len(rids),
        "n_frames": int(n_tot),
        "median_driver_spacing_rmse_m": round(float(np.sqrt(g_sq / max(n_tot, 1))), 4),
        "median_driver_neg_gap_pairs": int(neg_pairs),
    }
    if bank is not None:
        rng = np.random.default_rng(seed)
        g_sq_r, n_tot_r, neg_r = 0.0, 0, 0
        for rid in rids:
            y_l, v_l, L_l, y_f, v_f, g_obs = pairs_data[int(rid)]
            p_vec = bank[int(rng.integers(0, len(bank)))]
            g_sim, _, _ = simulate_follower(p_vec, y_l, v_l, L_l, float(y_f[0]), max(0.0, float(v_f[0])))
            dg = g_sim - g_obs
            g_sq_r += float(np.sum(dg * dg))
            n_tot_r += len(dg)
            if np.any(g_sim <= 0.0):
                neg_r += 1
        out["random_draw_spacing_rmse_m"] = round(float(np.sqrt(g_sq_r / max(n_tot_r, 1))), 4)
        out["random_draw_neg_gap_pairs"] = int(neg_r)
    return out


def _replay_worker(args):
    sec, bank, seed, use_real_len = args
    r = simulate_section_replay(sec, bank, seed=seed, use_real_lengths=use_real_len, record_stride=1)
    r.pop("sim_grid_mps", None)
    r.pop("sim_obs_mask", None)
    return r


def _eval_model_p3(sections, bank, seeds, use_real_len: bool, n_workers: int) -> dict[str, Any]:
    jobs = [(sec, bank, int(s), use_real_len) for sec in sections for s in seeds]
    with ProcessPoolExecutor(max_workers=n_workers) as pool:
        rows = list(pool.map(_replay_worker, jobs, chunksize=4))

    total_col = int(sum(r["collisions"] for r in rows))
    det = [r for r in rows if r["wave_detected"] and np.isfinite(r["wave_speed_kmh"])]
    neg_det = [r for r in det if r["wave_speed_kmh"] < 0.0]

    by_lane = {}
    lane_c_means, lane_d_means, lane_m_means, lane_j_means = [], [], [], []
    for sec in sections:
        rs = [r for r in rows if r["lane"] == sec.lane]
        cs = [r["wave_speed_kmh"] for r in rs if r["wave_detected"] and np.isfinite(r["wave_speed_kmh"])]
        ds = [r["speed_drop_kmh"] for r in rs if np.isfinite(r["speed_drop_kmh"])]
        ms = [r["mean_speed_kmh"] for r in rs if np.isfinite(r["mean_speed_kmh"])]
        js = [r["jam_fraction_pct"] for r in rs if np.isfinite(r["jam_fraction_pct"])]
        if cs:
            lane_c_means.append(float(np.mean(cs)))
        if ds:
            lane_d_means.append(float(np.mean(ds)))
        if ms:
            lane_m_means.append(float(np.mean(ms)))
        if js:
            lane_j_means.append(float(np.mean(js)))
        by_lane[f"lane_{sec.lane}"] = {
            "wave_speed_kmh": summarize_ci(cs) if cs else None,
            "wave_detected_seeds": len(cs),
            "neg_wave_detected_seeds": sum(1 for v in cs if v < 0.0),
            "speed_drop_kmh": summarize_ci(ds) if ds else None,
            "mean_speed_kmh": summarize_ci(ms) if ms else None,
            "jam_fraction_pct": summarize_ci(js) if js else None,
            "collisions": int(sum(r["collisions"] for r in rs)),
            "shield_override_pct": round(float(np.mean([r["shield_override_pct"] for r in rs])), 4),
            "mid_in_inserted_mean": round(float(np.mean([r["mid_in_inserted"] for r in rs])), 1),
            "mid_in_skipped_mean": round(float(np.mean([r["mid_in_skipped"] for r in rs])), 1),
            "upstream_in_skipped_mean": round(float(np.mean([r["upstream_in_skipped"] for r in rs])), 1),
            "mid_out_removed_mean": round(float(np.mean([r["mid_out_removed"] for r in rs])), 1),
        }

    return {
        "n_runs": len(rows),
        "n_seeds": len(seeds),
        "collisions_total": total_col,
        "wave_detected_pct": round(100.0 * len(det) / max(len(rows), 1), 1),
        "neg_wave_detected_pct": round(100.0 * len(neg_det) / max(len(rows), 1), 1),
        "mean_r2": round(float(np.mean([r["r2"] for r in det])), 3) if det else None,
        "wave_speed_across_lanes_kmh": summarize_ci(lane_c_means) if lane_c_means else None,
        "wave_speed_across_all_det_runs_kmh": summarize_ci([r["wave_speed_kmh"] for r in det]) if det else None,
        "speed_drop_across_lanes_kmh": summarize_ci(lane_d_means) if lane_d_means else None,
        "mean_speed_across_lanes_kmh": summarize_ci(lane_m_means) if lane_m_means else None,
        "jam_fraction_across_lanes_pct": summarize_ci(lane_j_means) if lane_j_means else None,
        "shield_override_pct_mean": round(float(np.mean([r["shield_override_pct"] for r in rows])), 4),
        "by_lane": by_lane,
    }


def _ring_worker(seed: int) -> dict[str, Any]:
    cfg = CorridorConfig(
        seed=seed,
        driver_params="calibrated_v3",
        duration_s=SIM_DURATION_S,
        warmup_s=SIM_WARMUP_S,
        road_length_m=SIM_ROAD_LENGTH_M,
    )
    res = run_simulation(cfg, controller="human", record_trajectories=True, record_stride=10)
    mask = res.t_hist >= cfg.warmup_s
    t = res.t_hist[mask]
    x = res.x_hist[mask]
    v = res.v_hist[mask]
    t_flat = np.repeat(t, x.shape[1])
    x_flat = x.ravel()
    v_flat = v.ravel()
    g, obs = _raw_uninterp_grid(
        t_flat, x_flat, v_flat, DEFAULT_DT_S, DEFAULT_DX_M,
        float(t[0]), float(t[-1]), 0.0, SIM_ROAD_LENGTH_M,
    )
    ne = estimate_wave_speed_integer_lag(
        g, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M,
        min_dist_m=300.0, max_dist_m=1200.0,
        block_s=300.0, n_boot=20, seed=seed, observed_mask=obs,
    )
    ov = g[obs] * 3.6
    p10, p90 = [float(z) for z in np.percentile(ov, [10, 90])]
    return {
        "seed": int(seed),
        "wave_detected": bool(ne.wave_detected),
        "wave_speed_kmh": float(ne.wave_speed_kmh),
        "r": float(ne.mean_corr_peak),
        "r2": float(ne.fit_r2),
        "speed_drop_kmh": p90 - p10,
        "mean_speed_kmh": float(np.mean(ov)),
        "jam_fraction_pct": float(100.0 * np.mean(ov < 20.0)),
        "collisions": int(res.metrics["collisions"]),
    }


def make_comparison_figure(
    sec: SectionData,
    cur_bank: np.ndarray,
    v3_bank: np.ndarray,
    out_path: Path,
    seed: int = 42,
) -> None:
    r_cur = simulate_section_replay(sec, cur_bank, seed=seed, use_real_lengths=True, record_stride=1)
    r_v3 = simulate_section_replay(sec, v3_bank, seed=seed, use_real_lengths=True, record_stride=1)

    panels = [
        ("Real US-101 Period 3", sec.real_grid_mps, sec.real_obs_mask, None),
        ("Current calibrated (v2 bank)", r_cur["sim_grid_mps"], r_cur["sim_obs_mask"], r_cur["wave_speed_kmh"]),
        ("New calibrated_v3 (P1-P2 refit)", r_v3["sim_grid_mps"], r_v3["sim_obs_mask"], r_v3["wave_speed_kmh"]),
    ]

    cmap = plt.get_cmap("turbo_r").copy()
    cmap.set_bad(color="#cccccc")

    fig, axes = plt.subplots(1, 3, figsize=(15.2, 4.9), dpi=120, sharey=True)
    fig.subplots_adjust(left=0.06, right=0.91, top=0.81, bottom=0.14, wspace=0.08)
    extent = [sec.t_min, sec.t_max, sec.x_min, sec.x_max]
    im = None
    for ax, (title, g, obs, c_val) in zip(axes, panels):
        arr = np.where(obs, g * 3.6, np.nan)
        ov = arr[np.isfinite(arr)]
        p10, p90 = np.percentile(ov, [10, 90]) if ov.size else (np.nan, np.nan)
        drop = p90 - p10
        if c_val is None:
            ne = estimate_wave_speed_integer_lag(
                g, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M,
                min_dist_m=100.0, max_dist_m=400.0, block_s=150.0, n_boot=20, seed=42,
                observed_mask=obs,
            )
            c_val = ne.wave_speed_kmh
        im = ax.imshow(
            arr.T, origin="lower", aspect="auto", extent=extent,
            vmin=0.0, vmax=80.0, cmap=cmap, interpolation="nearest",
        )
        ax.set_title(f"{title}\nc = {c_val:.1f} km/h | drop = {drop:.1f} km/h", fontsize=10.5)
        ax.set_xlabel("Time in Period 3 (s)")
        ax.grid(False)

    axes[0].set_ylabel("Position along US-101 section (m)")
    cax = fig.add_axes([0.925, 0.14, 0.015, 0.67])
    cbar = fig.colorbar(im, cax=cax)
    cbar.set_label("Speed (km/h); gray = unobserved")
    fig.suptitle(
        f"US-101 Period 3, Lane {sec.lane} (Section Replay, Seed {seed}) — Real vs Current vs calibrated_v3",
        fontsize=12.0, fontweight="bold", y=0.95,
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    if not V3_JSON.exists():
        raise FileNotFoundError(f"Missing {V3_JSON}; save and commit it before running Period 3 eval!")
    t0 = time.time()
    n_workers = max(1, (os.cpu_count() or 2) - 1)

    v3_bank, _v3_lens = load_calibrated_v3_driver_bank(str(V3_JSON))
    v3_med = np.median(v3_bank, axis=0)
    cur_bank = load_calibrated_driver_bank()
    cur_med = np.median(cur_bank, axis=0)

    rng = np.random.default_rng(42)
    dp = sample_driver_params(CorridorConfig(n_cars=2000), rng)
    def_bank = np.column_stack([dp.v0, dp.T, dp.s0, dp.a_max, dp.b])

    df_p3 = load_p3_only(DEFAULT_RAW)
    runs_p3, pairs_p3 = extract_p3_pairs(df_p3)
    p3_rids = runs_p3["run_id"].astype(int).tolist()
    print(f"[eval_p3] Loaded Period 3 ONLY: {len(df_p3):,} rows, {len(runs_p3):,} clean pairs.")

    t_min = float(df_p3["t_s"].min()) + US101_T_MARGIN_S
    t_max = float(df_p3["t_s"].max()) - US101_T_MARGIN_S
    sections = []
    real_lanes = {}
    for lane in MAINLINE_LANES:
        dl = df_p3[df_p3["lane_id"] == lane].copy()
        sec = prepare_section_data(dl, 3, lane, t_min, t_max)
        sections.append(sec)
        ne = estimate_wave_speed_integer_lag(
            sec.real_grid_mps, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M,
            min_dist_m=100.0, max_dist_m=400.0, block_s=150.0, n_boot=200, seed=42,
            observed_mask=sec.real_obs_mask,
        )
        ov = sec.real_grid_mps[sec.real_obs_mask] * 3.6
        p10, p90 = [float(z) for z in np.percentile(ov, [10, 90])]
        real_lanes[f"lane_{lane}"] = {
            "wave_speed_kmh": round(float(ne.wave_speed_kmh), 3),
            "wave_detected": bool(ne.wave_detected),
            "r": round(float(ne.mean_corr_peak), 3),
            "r2": round(float(ne.fit_r2), 3),
            "speed_drop_kmh": round(p90 - p10, 3),
            "mean_speed_kmh": round(float(np.mean(ov)), 2),
            "jam_fraction_pct": round(float(100.0 * np.mean(ov < 20.0)), 2),
            "coverage_pct": round(float(100.0 * sec.real_obs_mask.mean()), 2),
            **sec.stats,
        }

    real_c_vals = [real_lanes[f"lane_{l}"]["wave_speed_kmh"] for l in MAINLINE_LANES]
    real_d_vals = [real_lanes[f"lane_{l}"]["speed_drop_kmh"] for l in MAINLINE_LANES]
    real_c_ci = summarize_ci(real_c_vals)
    real_d_ci = summarize_ci(real_d_vals)
    real_c_mean = float(real_c_ci["mean"])
    real_d_mean = float(real_d_ci["mean"])
    print(f"[eval_p3] Real P3 (5 lanes): c={real_c_mean:.2f} km/h, drop={real_d_mean:.2f} km/h")

    # Spacing RMSE on Period 3 pairs
    sp_def = _spacing_metrics(p3_rids, pairs_p3, DEFAULT_PARAMS_MEAN, bank=def_bank, seed=42)
    sp_cur = _spacing_metrics(p3_rids, pairs_p3, cur_med, bank=cur_bank, seed=42)
    sp_v3 = _spacing_metrics(p3_rids, pairs_p3, v3_med, bank=v3_bank, seed=42)
    print(f"[eval_p3] Spacing RMSE (med / rnd): def={sp_def['median_driver_spacing_rmse_m']} / {sp_def['random_draw_spacing_rmse_m']} | cur={sp_cur['median_driver_spacing_rmse_m']} / {sp_cur['random_draw_spacing_rmse_m']} | v3={sp_v3['median_driver_spacing_rmse_m']} / {sp_v3['random_draw_spacing_rmse_m']}")

    # Section replay: 30 seeds x 5 lanes for old defaults, current calibrated, calibrated_v3
    print("[eval_p3] Running Period 3 section replays (30 seeds x 5 lanes x 3 models)...")
    rep_def = _eval_model_p3(sections, def_bank, SIM_SEEDS, use_real_len=False, n_workers=n_workers)
    rep_cur = _eval_model_p3(sections, cur_bank, SIM_SEEDS, use_real_len=False, n_workers=n_workers)
    rep_v3 = _eval_model_p3(sections, v3_bank, SIM_SEEDS, use_real_len=True, n_workers=n_workers)

    # Extra check: 2 km loop (30 seeds, 50 veh/km)
    print("[eval_p3] Running extra check: calibrated_v3 on 2 km loop (30 seeds, 50 veh/km)...")
    with ProcessPoolExecutor(max_workers=n_workers) as pool:
        ring_rows = list(pool.map(_ring_worker, list(SIM_SEEDS)))
    ring_det = [r for r in ring_rows if r["wave_detected"] and np.isfinite(r["wave_speed_kmh"])]
    ring_summary = {
        "n_seeds": len(ring_rows),
        "wave_detected_seeds": len(ring_det),
        "neg_wave_detected_seeds": sum(1 for r in ring_det if r["wave_speed_kmh"] < 0.0),
        "wave_speed_kmh": summarize_ci([r["wave_speed_kmh"] for r in ring_det]) if ring_det else None,
        "speed_drop_kmh": summarize_ci([r["speed_drop_kmh"] for r in ring_rows]),
        "mean_speed_kmh": summarize_ci([r["mean_speed_kmh"] for r in ring_rows]),
        "jam_fraction_pct": summarize_ci([r["jam_fraction_pct"] for r in ring_rows]),
        "collisions_total": int(sum(r["collisions"] for r in ring_rows)),
        "i24_2022_11_29_reference_already_inspected_kmh": [-21.22, -18.96],
    }

    # Evaluate the 4 pre-registered PASS/FAIL rules
    c_v3 = rep_v3["wave_speed_across_lanes_kmh"]["mean"] if rep_v3["wave_speed_across_lanes_kmh"] else float("nan")
    d_v3 = rep_v3["speed_drop_across_lanes_kmh"]["mean"] if rep_v3["speed_drop_across_lanes_kmh"] else float("nan")
    rmse_v3 = sp_v3["median_driver_spacing_rmse_m"]
    col_v3 = rep_v3["collisions_total"]

    c_lo, c_hi = real_c_mean * 1.10, real_c_mean * 0.90  # negative speeds
    d_lo, d_hi = real_d_mean * 0.80, real_d_mean * 1.20

    pass_wave = bool(np.isfinite(c_v3) and (c_lo <= c_v3 <= c_hi))
    pass_drop = bool(np.isfinite(d_v3) and (d_lo <= d_v3 <= d_hi))
    pass_rmse = bool(rmse_v3 <= TARGET_P3_RMSE_M)
    pass_col = bool(col_v3 == 0)

    rules = {
        "wave_speed": {
            "measured_kmh": round(c_v3, 3) if np.isfinite(c_v3) else None,
            "target_range_kmh": [round(c_lo, 2), round(c_hi, 2)],
            "real_p3_kmh": round(real_c_mean, 3),
            "pct_diff_from_real": round(100.0 * (c_v3 - real_c_mean) / abs(real_c_mean), 2) if np.isfinite(c_v3) else None,
            "pass": pass_wave,
        },
        "slowdown_size": {
            "measured_kmh": round(d_v3, 3) if np.isfinite(d_v3) else None,
            "target_range_kmh": [round(d_lo, 2), round(d_hi, 2)],
            "real_p3_kmh": round(real_d_mean, 3),
            "ratio_to_real": round(d_v3 / real_d_mean, 3) if np.isfinite(d_v3) else None,
            "pass": pass_drop,
        },
        "spacing_rmse_median_driver": {
            "measured_m": rmse_v3,
            "target_max_m": round(TARGET_P3_RMSE_M, 4),
            "saved_old_default_m": SAVED_OLD_DEFAULT_P3_RMSE_M,
            "pct_improvement_vs_old_default": round(100.0 * (SAVED_OLD_DEFAULT_P3_RMSE_M - rmse_v3) / SAVED_OLD_DEFAULT_P3_RMSE_M, 2),
            "random_draw_info_m": sp_v3["random_draw_spacing_rmse_m"],
            "pass": pass_rmse,
        },
        "collisions": {
            "measured_total": col_v3,
            "target": 0,
            "pass": pass_col,
        },
        "overall_pass": bool(pass_wave and pass_drop and pass_rmse and pass_col),
    }

    # Side-by-side figure on Lane 3 (middle mainline lane)
    sec_l3 = [s for s in sections if s.lane == 3][0]
    make_comparison_figure(sec_l3, cur_bank, v3_bank, FIG_OUT, seed=42)

    out = {
        "schema_version": 1,
        "dataset": "NGSIM US-101 Period 3 (8:20-8:35 AM, single final evaluation)",
        "honesty_note": "Period 3 was NOT used for fitting or selection, but its wave speed (-19.92 km/h) was seen in Milestone 1B, so it is not a fully blind test.",
        "real_period3_by_lane": real_lanes,
        "real_period3_summary": {
            "wave_speed_kmh": real_c_ci,
            "speed_drop_kmh": real_d_ci,
        },
        "spacing_rmse_period3": {
            "old_defaults": sp_def,
            "current_calibrated": sp_cur,
            "calibrated_v3": sp_v3,
        },
        "section_replay_period3": {
            "old_defaults": rep_def,
            "current_calibrated": rep_cur,
            "calibrated_v3": rep_v3,
        },
        "pass_fail": rules,
        "extra_check_2km_loop_calibrated_v3": ring_summary,
        "figure": str(FIG_OUT.relative_to(REPO_ROOT)),
        "runtime_s": round(time.time() - t0, 1),
    }
    EVAL_OUT.write_text(json.dumps(out, indent=2) + "\n")

    print("\n=== PERIOD 3 FINAL PASS/FAIL ===")
    for k, v in rules.items():
        print(f"  {k}: {v}")
    print(f"=== 2 KM LOOP EXTRA CHECK ===\n  {ring_summary}")
    print(f"Saved {EVAL_OUT.name} and {FIG_OUT.name} ({FIG_OUT.stat().st_size / 1024:.1f} KB) in {time.time() - t0:.1f}s.")


if __name__ == "__main__":
    main()
