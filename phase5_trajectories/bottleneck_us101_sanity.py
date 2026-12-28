"""Phase 5 Milestone 3D (Part 4): Sanity-check the all-human 3C-EXT bottleneck
against real NGSIM US-101 data near the Ventura Blvd on-ramp.

Compares identically-defined space-time grid metrics (dt = 1 s, dx = 10 m,
periodic = False via wave_validation.measure_waves):
  1. Backward wave speed (km/h) upstream of the merge
  2. Upstream queue growth rate (km/h and m/min) of congested road length
     (v < 40 km/h and jam v < 20 km/h), reported both on the full simulated
     upstream corridor (0-3,000 m) and on a camera-matched 560 m upstream
     window (2,440-3,000 m, matching US-101's 40-600 m camera segment).

Reproduces Part 4 in one command:
    python phase5_trajectories/bottleneck_us101_sanity.py

Outputs:
    results/phase5/bottleneck_us101_sanity.json
    results/phase5/bottleneck_us101_sanity.png
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Any, Dict, List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase2_sim.highway_env import load_calibrated_driver_bank  # noqa: E402
from phase5_trajectories.loader import MAINLINE_LANES, add_kinematics, load_raw  # noqa: E402
from phase5_trajectories.open_road_bottleneck import (  # noqa: E402
    MERGE_RATES,
    SEEDS,
    BottleneckConfig,
    simulate_bottleneck,
)
from phase5_trajectories.wave_validation import (  # noqa: E402
    DEFAULT_DT_S,
    DEFAULT_DX_M,
    JSON_OUT as WAVE_VAL_JSON,
    US101_T_MARGIN_S,
    US101_X_MAX_M,
    US101_X_MIN_M,
    bin_trajectories_to_grid,
    measure_waves,
    summarize_ci,
)

RESULTS_DIR = REPO_ROOT / "results" / "phase5"
OUT_JSON = RESULTS_DIR / "bottleneck_us101_sanity.json"
OUT_FIG = RESULTS_DIR / "bottleneck_us101_sanity.png"

CONGESTED_THRESH_KMH = 40.0
JAM_THRESH_KMH = 20.0
MATCHED_WINDOW_M = US101_X_MAX_M - US101_X_MIN_M  # 560 m


def measure_queue_growth(
    speed_grid_mps: np.ndarray,
    dt_s: float = DEFAULT_DT_S,
    dx_m: float = DEFAULT_DX_M,
    congested_thresh_kmh: float = CONGESTED_THRESH_KMH,
    jam_thresh_kmh: float = JAM_THRESH_KMH,
) -> Dict[str, float]:
    """Measure upstream queue length and linear growth rate on a 2D speed grid."""
    v_kmh = np.asarray(speed_grid_mps, dtype=float) * 3.6
    nt, nx = v_kmh.shape
    t_s = np.arange(nt, dtype=float) * dt_s

    cong_mask = v_kmh < congested_thresh_kmh
    jam_mask = v_kmh < jam_thresh_kmh

    q_len_40_m = np.sum(cong_mask, axis=1) * dx_m
    q_len_20_m = np.sum(jam_mask, axis=1) * dx_m

    tail_extent_40_m = np.zeros(nt, dtype=float)
    for i in range(nt):
        idx = np.flatnonzero(cong_mask[i])
        if idx.size > 0:
            tail_extent_40_m[i] = float(nx - idx[0]) * dx_m

    slope_40_mps = float(np.polyfit(t_s, q_len_40_m, 1)[0]) if nt >= 2 else float("nan")
    slope_20_mps = float(np.polyfit(t_s, q_len_20_m, 1)[0]) if nt >= 2 else float("nan")
    slope_tail_mps = float(np.polyfit(t_s, tail_extent_40_m, 1)[0]) if nt >= 2 else float("nan")

    span_m = float(nx) * dx_m
    win_end = max(1, min(30, nt // 4))
    return {
        "corridor_span_m": span_m,
        "congested_len_40_start_m": float(np.mean(q_len_40_m[:win_end])),
        "congested_len_40_end_m": float(np.mean(q_len_40_m[-win_end:])),
        "congested_len_40_mean_m": float(np.mean(q_len_40_m)),
        "congested_len_40_max_m": float(np.max(q_len_40_m)),
        "queue_growth_40_kmh": slope_40_mps * 3.6,
        "queue_growth_40_m_per_min": slope_40_mps * 60.0,
        "queue_growth_20_kmh": slope_20_mps * 3.6,
        "queue_growth_20_m_per_min": slope_20_mps * 60.0,
        "tail_growth_40_kmh": slope_tail_mps * 3.6,
        "tail_extent_40_end_m": float(np.mean(tail_extent_40_m[-win_end:])),
        "saturated_fraction_90pct": float(np.mean(q_len_40_m >= 0.90 * span_m)),
    }


def _init_worker() -> None:
    load_calibrated_driver_bank()


def _run_sim_seed(job: Tuple[str, float, int]) -> Dict[str, Any]:
    mr_label, ramp_q, seed = job
    cfg = BottleneckConfig(ramp_inflow_veh_h=ramp_q)
    res = simulate_bottleneck(
        cfg=cfg,
        seed=seed,
        condition="human",
        penetration=0.0,
        controller="human",
        tau_cloud_s=None,
        merge_rate_label=mr_label,
        record_upstream_grid=True,
    )
    assert res.upstream_samples is not None
    t_s, x_m, v_mps = res.upstream_samples

    grid_full, cov_full = bin_trajectories_to_grid(
        t_s, x_m, v_mps,
        dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M,
        x_min=0.0, x_max=cfg.merge_x_m,
        t_min=cfg.warmup_s, t_max=cfg.total_s,
    )
    wm_full = measure_waves(grid_full, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M, periodic=False, grid_coverage=cov_full)
    qg_full = measure_queue_growth(grid_full, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M)

    grid_match, cov_match = bin_trajectories_to_grid(
        t_s, x_m, v_mps,
        dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M,
        x_min=cfg.merge_x_m - MATCHED_WINDOW_M, x_max=cfg.merge_x_m,
        t_min=cfg.warmup_s, t_max=cfg.total_s,
    )
    wm_match = measure_waves(grid_match, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M, periodic=False, grid_coverage=cov_match)
    qg_match = measure_queue_growth(grid_match, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M)

    return {
        "merge_rate": mr_label,
        "ramp_inflow_veh_h": ramp_q,
        "seed": seed,
        "throughput_veh_h": res.metrics["throughput_veh_h"],
        "full_wave_detected": float(wm_full.wave_detected),
        "full_wave_speed_kmh": wm_full.wave_speed_kmh,
        "full_raw_wave_speed_kmh": wm_full.raw_wave_speed_kmh,
        "full_wave_r2": wm_full.wave_r2,
        "full_speed_drop_kmh": wm_full.speed_drop_kmh,
        "full_speed_std_kmh": wm_full.speed_std_kmh,
        "full_jam_fraction_pct": wm_full.jam_fraction * 100.0,
        "full_queue_growth_40_kmh": qg_full["queue_growth_40_kmh"],
        "full_queue_growth_40_m_per_min": qg_full["queue_growth_40_m_per_min"],
        "full_queue_growth_20_kmh": qg_full["queue_growth_20_kmh"],
        "full_tail_growth_40_kmh": qg_full["tail_growth_40_kmh"],
        "full_congested_len_40_end_m": qg_full["congested_len_40_end_m"],
        "full_tail_extent_40_end_m": qg_full["tail_extent_40_end_m"],
        "match_wave_detected": float(wm_match.wave_detected),
        "match_wave_speed_kmh": wm_match.wave_speed_kmh,
        "match_wave_r2": wm_match.wave_r2,
        "match_queue_growth_40_kmh": qg_match["queue_growth_40_kmh"],
        "match_queue_growth_40_m_per_min": qg_match["queue_growth_40_m_per_min"],
        "match_queue_growth_20_kmh": qg_match["queue_growth_20_kmh"],
        "match_congested_len_40_end_m": qg_match["congested_len_40_end_m"],
        "match_saturated_fraction_90pct": qg_match["saturated_fraction_90pct"],
    }


def measure_real_us101_ventura() -> Dict[str, Any]:
    """Measure real US-101 backward wave speed and upstream queue growth near Ventura on-ramp."""
    df_raw, _ = load_raw()
    df_smooth = add_kinematics(df_raw)
    df_main = df_smooth[df_smooth["lane_id"].isin(MAINLINE_LANES)].copy()

    per_period: Dict[str, Any] = {}
    all_lane_rows: List[Dict[str, Any]] = []
    for p in (1, 2, 3):
        sub_p = df_main[df_main["period"] == p]
        t0 = float(sub_p["t_s"].min()) + US101_T_MARGIN_S
        t1 = float(sub_p["t_s"].max()) - US101_T_MARGIN_S
        lane_rows = []
        for lane in MAINLINE_LANES:
            sub_l = sub_p[sub_p["lane_id"] == lane]
            grid, cov = bin_trajectories_to_grid(
                sub_l["t_s"].to_numpy(),
                sub_l["y_m"].to_numpy(),
                sub_l["v_smooth_mps"].to_numpy(),
                dt_s=DEFAULT_DT_S,
                dx_m=DEFAULT_DX_M,
                x_min=US101_X_MIN_M,
                x_max=US101_X_MAX_M,
                t_min=t0,
                t_max=t1,
            )
            wm = measure_waves(grid, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M, periodic=False, grid_coverage=cov)
            qg = measure_queue_growth(grid, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M)
            row = {
                "period": p,
                "lane": lane,
                "wave_detected": wm.wave_detected,
                "wave_speed_kmh": wm.wave_speed_kmh,
                "wave_r2": wm.wave_r2,
                "speed_drop_kmh": wm.speed_drop_kmh,
                "speed_std_kmh": wm.speed_std_kmh,
                "jam_fraction_pct": wm.jam_fraction * 100.0,
                **qg,
            }
            lane_rows.append(row)
            all_lane_rows.append(row)

        def _sum(key: str) -> Dict[str, Any]:
            vals = [r[key] for r in lane_rows if np.isfinite(r[key])]
            return summarize_ci(vals) if vals else {}

        per_period[f"period_{p}"] = {
            "n_lanes": len(lane_rows),
            "wave_speed_kmh": _sum("wave_speed_kmh"),
            "wave_r2": _sum("wave_r2"),
            "speed_drop_kmh": _sum("speed_drop_kmh"),
            "speed_std_kmh": _sum("speed_std_kmh"),
            "jam_fraction_pct": _sum("jam_fraction_pct"),
            "queue_growth_40_kmh": _sum("queue_growth_40_kmh"),
            "queue_growth_40_m_per_min": _sum("queue_growth_40_m_per_min"),
            "queue_growth_20_kmh": _sum("queue_growth_20_kmh"),
            "congested_len_40_start_m": _sum("congested_len_40_start_m"),
            "congested_len_40_end_m": _sum("congested_len_40_end_m"),
            "lane5_ventura_adjacent": [r for r in lane_rows if r["lane"] == 5][0],
        }

    g0 = float(df_main["global_time"].min())
    df_main["t_all_s"] = (df_main["global_time"] - g0) / 1000.0
    t_end = float(df_main["t_all_s"].max()) - US101_T_MARGIN_S
    stitched_lanes = []
    for lane in MAINLINE_LANES:
        sub_l = df_main[df_main["lane_id"] == lane]
        grid_a, _ = bin_trajectories_to_grid(
            sub_l["t_all_s"].to_numpy(),
            sub_l["y_m"].to_numpy(),
            sub_l["v_smooth_mps"].to_numpy(),
            dt_s=DEFAULT_DT_S,
            dx_m=DEFAULT_DX_M,
            x_min=US101_X_MIN_M,
            x_max=US101_X_MAX_M,
            t_min=US101_T_MARGIN_S,
            t_max=t_end,
        )
        stitched_lanes.append(measure_queue_growth(grid_a, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M))

    def _sum_all(rows: List[Dict[str, Any]], key: str) -> Dict[str, Any]:
        vals = [r[key] for r in rows if np.isfinite(r[key])]
        return summarize_ci(vals) if vals else {}

    pr22_ref = {}
    if WAVE_VAL_JSON.exists():
        wv = json.loads(WAVE_VAL_JSON.read_text())
        pr22_ref = wv.get("summary", {})

    return {
        "camera_span_m": MATCHED_WINDOW_M,
        "ventura_onramp_lane7_y_m": [112.2, 199.8],
        "ventura_aux_lane6_y_m": [187.6, 411.5],
        "per_period": per_period,
        "all_15_lane_periods": {
            "wave_speed_kmh": _sum_all(all_lane_rows, "wave_speed_kmh"),
            "queue_growth_40_kmh": _sum_all(all_lane_rows, "queue_growth_40_kmh"),
            "queue_growth_40_m_per_min": _sum_all(all_lane_rows, "queue_growth_40_m_per_min"),
            "queue_growth_20_kmh": _sum_all(all_lane_rows, "queue_growth_20_kmh"),
        },
        "full_45min_buildup_by_lane": {
            "queue_growth_40_kmh": _sum_all(stitched_lanes, "queue_growth_40_kmh"),
            "queue_growth_40_m_per_min": _sum_all(stitched_lanes, "queue_growth_40_m_per_min"),
            "queue_growth_20_kmh": _sum_all(stitched_lanes, "queue_growth_20_kmh"),
            "congested_len_40_start_m": _sum_all(stitched_lanes, "congested_len_40_start_m"),
            "congested_len_40_end_m": _sum_all(stitched_lanes, "congested_len_40_end_m"),
        },
        "pr22_wave_validation_reference": pr22_ref,
    }


def plot_sanity(payload: Dict[str, Any], out_path: Path) -> None:
    plt.rcParams.update({
        "font.size": 9.5, "axes.titlesize": 10.5, "axes.labelsize": 9.5,
        "legend.fontsize": 8.0, "axes.spines.top": False, "axes.spines.right": False,
    })
    fig, axes = plt.subplots(1, 2, figsize=(12.2, 4.8), dpi=180)
    us = payload["real_us101"]
    sim = payload["sim_all_human_bottleneck"]

    ax = axes[0]
    labels_a = [
        "US-101 P2\n(8:05-8:20)", "US-101 P3\n(8:20-8:35)",
        "US-101 All\n(15 lane-pds)", "Sim Medium\n(300 veh/h)", "Sim High\n(480 veh/h)",
    ]
    means_a = [
        us["per_period"]["period_2"]["wave_speed_kmh"]["mean"],
        us["per_period"]["period_3"]["wave_speed_kmh"]["mean"],
        us["all_15_lane_periods"]["wave_speed_kmh"]["mean"],
        sim["medium"]["full_wave_speed_kmh"]["mean"],
        sim["high"]["full_wave_speed_kmh"]["mean"],
    ]
    cis_a = [
        us["per_period"]["period_2"]["wave_speed_kmh"]["ci95_half"],
        us["per_period"]["period_3"]["wave_speed_kmh"]["ci95_half"],
        us["all_15_lane_periods"]["wave_speed_kmh"]["ci95_half"],
        sim["medium"]["full_wave_speed_kmh"]["ci95_half"],
        sim["high"]["full_wave_speed_kmh"]["ci95_half"],
    ]
    colors_a = ["#475569", "#334155", "#64748b", "#0ea5e9", "#2563eb"]
    xa = np.arange(len(labels_a))
    ax.bar(xa, means_a, yerr=cis_a, capsize=4, color=colors_a, alpha=0.9, width=0.58)
    ax.axhline(0.0, color="#0f172a", linewidth=0.8)
    for i, (m, c) in enumerate(zip(means_a, cis_a)):
        ax.text(i, m - c - 0.7, f"{m:.1f}", ha="center", va="top", fontsize=8.5, fontweight="bold")
    ax.set_xticks(xa)
    ax.set_xticklabels(labels_a)
    ax.set_ylabel("Backward wave speed (km/h)")
    ax.set_title("A. Backward Wave Speed Upstream of Merge")
    ax.set_ylim(min(means_a) - 6.0, 1.0)
    ax.grid(axis="y", alpha=0.25)

    ax = axes[1]
    labels_b = [
        "US-101 P1\n(560m)", "US-101 P2\n(560m)", "US-101 45m\n(560m)",
        "Sim Med\n(560m)", "Sim High\n(560m)", "Sim High\n(full 3km)",
    ]
    means_b = [
        us["per_period"]["period_1"]["queue_growth_40_kmh"]["mean"],
        us["per_period"]["period_2"]["queue_growth_40_kmh"]["mean"],
        us["full_45min_buildup_by_lane"]["queue_growth_40_kmh"]["mean"],
        sim["medium"]["match_queue_growth_40_kmh"]["mean"],
        sim["high"]["match_queue_growth_40_kmh"]["mean"],
        sim["high"]["full_queue_growth_40_kmh"]["mean"],
    ]
    cis_b = [
        us["per_period"]["period_1"]["queue_growth_40_kmh"]["ci95_half"],
        us["per_period"]["period_2"]["queue_growth_40_kmh"]["ci95_half"],
        us["full_45min_buildup_by_lane"]["queue_growth_40_kmh"]["ci95_half"],
        sim["medium"]["match_queue_growth_40_kmh"]["ci95_half"],
        sim["high"]["match_queue_growth_40_kmh"]["ci95_half"],
        sim["high"]["full_queue_growth_40_kmh"]["ci95_half"],
    ]
    colors_b = ["#475569", "#334155", "#64748b", "#0ea5e9", "#2563eb", "#7c3aed"]
    xb = np.arange(len(labels_b))
    ax.bar(xb, means_b, yerr=cis_b, capsize=4, color=colors_b, alpha=0.9, width=0.58)
    ax.axhline(0.0, color="#0f172a", linewidth=0.8)
    for i, (m, c) in enumerate(zip(means_b, cis_b)):
        y_txt = m + c + 0.18 if m >= 0 else m - c - 0.25
        ax.text(i, y_txt, f"{m:+.2f}", ha="center", va="bottom" if m >= 0 else "top", fontsize=8.3, fontweight="bold")
    ax.set_xticks(xb)
    ax.set_xticklabels(labels_b)
    ax.set_ylabel("Upstream queue growth rate (km/h, v < 40 km/h)")
    ax.set_title("B. Upstream Queue Growth Rate (560 m Matched vs Full 3 km)")
    ax.set_ylim(min(0.0, min(means_b) - 1.0), max(means_b) + max(cis_b) + 1.5)
    ax.grid(axis="y", alpha=0.25)

    fig.suptitle("All-Human 3C-EXT Bottleneck vs Real NGSIM US-101 (Ventura On-Ramp, 95% CIs)", fontsize=11.0, fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=180)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Sanity-check all-human bottleneck against real US-101")
    parser.add_argument("--workers", type=int, default=max(1, min(8, (os.cpu_count() or 4))))
    parser.add_argument("--n-seeds", type=int, default=len(SEEDS))
    args = parser.parse_args()

    t0 = time.perf_counter()
    seeds = SEEDS[: args.n_seeds]
    jobs = [(mr, q, s) for mr, q in MERGE_RATES for s in seeds]
    print(f"Running {len(jobs)} all-human bottleneck grid runs across {args.workers} workers...", flush=True)

    sim_rows: List[Dict[str, Any]] = []
    with ProcessPoolExecutor(max_workers=args.workers, initializer=_init_worker) as pool:
        for row in pool.map(_run_sim_seed, jobs, chunksize=2):
            sim_rows.append(row)

    print(f"Sim runs done in {time.perf_counter() - t0:.1f}s; measuring real US-101 Ventura on-ramp...", flush=True)
    real_us101 = measure_real_us101_ventura()

    metric_keys = [
        "throughput_veh_h", "full_wave_detected", "full_wave_speed_kmh",
        "full_raw_wave_speed_kmh", "full_wave_r2", "full_speed_drop_kmh",
        "full_speed_std_kmh", "full_jam_fraction_pct",
        "full_queue_growth_40_kmh", "full_queue_growth_40_m_per_min",
        "full_queue_growth_20_kmh", "full_tail_growth_40_kmh",
        "full_congested_len_40_end_m", "full_tail_extent_40_end_m",
        "match_wave_detected", "match_wave_speed_kmh", "match_wave_r2",
        "match_queue_growth_40_kmh", "match_queue_growth_40_m_per_min",
        "match_queue_growth_20_kmh", "match_congested_len_40_end_m",
        "match_saturated_fraction_90pct",
    ]

    sim_summary: Dict[str, Any] = {}
    for mr_label, ramp_q in MERGE_RATES:
        rows = [r for r in sim_rows if r["merge_rate"] == mr_label]
        entry: Dict[str, Any] = {"ramp_inflow_veh_h": ramp_q, "n_seeds": len(rows)}
        for k in metric_keys:
            vals = [r[k] for r in rows if np.isfinite(r[k])]
            if vals:
                entry[k] = summarize_ci(vals)
        sim_summary[mr_label] = entry

    payload = {
        "schema_version": 1,
        "experiment": "phase5_milestone_3d_bottleneck_us101_sanity",
        "config": {
            "seeds": list(seeds), "dt_s": DEFAULT_DT_S, "dx_m": DEFAULT_DX_M,
            "congested_thresh_kmh": CONGESTED_THRESH_KMH, "jam_thresh_kmh": JAM_THRESH_KMH,
            "matched_window_m": MATCHED_WINDOW_M,
        },
        "runtime_s": round(time.perf_counter() - t0, 2),
        "real_us101": real_us101,
        "sim_all_human_bottleneck": sim_summary,
    }

    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    OUT_JSON.write_text(json.dumps(payload, indent=2))
    plot_sanity(payload, OUT_FIG)
    print(f"Saved {OUT_JSON} and {OUT_FIG} in {payload['runtime_s']}s")


if __name__ == "__main__":
    main()
