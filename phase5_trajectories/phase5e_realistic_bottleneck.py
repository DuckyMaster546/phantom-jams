"""Milestone 5E Parts 3 & 4: Realistic Bottleneck Calibration, Headline Comparison,
and Optional Low-Merge Free-Flow Headway Tweak.

Part 3a — 1-lane main-line inflow sweep at High merge (480 veh/h), all-human,
          30 paired seeds (42..71): 1,500 / 1,600 / 1,750 veh/h.
Part 3b — 2-lane MOBIL open-road bottleneck (ramp merges into right lane at 3 km,
          480 veh/h ramp, 1,650 veh/h/lane main-line), all-human, 30 paired seeds.
Part 3  — Pick the setup whose upstream queue growth (v < 40 km/h on matched
          560 m window) best matches real US-101 (+0.52 to +1.21 km/h, midpoint
          +0.865 km/h), and rerun the full 30-seed headline comparison:
          All-Human vs FollowerStopper vs Cloud Look-Ahead (tau=2 s) vs
          Fixed Resilient Cloud (tau=2 s, 10 s alert, merge-aware), at 5% and 10% AV.
Part 4  — Optional low-merge dip tweak: cap Cloud Look-Ahead free-flow time headway
          at 1.85 s (near calibrated human median 1.86 s) whenever downstream speed
          >= 18 m/s (64.8 km/h). Tested on Low merge (120 veh/h) and High merge
          (480 veh/h) at 10% AV across the same 30 paired seeds (42..71).

Reproduce in one command:
    python phase5_trajectories/phase5e_realistic_bottleneck.py

Outputs (all under results/phase5e/):
    results/phase5e/realistic_bottleneck.json
    results/phase5e/realistic_bottleneck_headline.csv
    results/phase5e/low_merge_tweak.json
    results/phase5e/realistic_bottleneck_comparison.png
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from bench_stats import mean_ci95, paired_diff_ci95  # noqa: E402
from phase2_sim.controllers import ControllerConfig  # noqa: E402
from phase2_sim.highway_env import load_calibrated_driver_bank  # noqa: E402
from phase3_resilient.controllers import ResilientConfig  # noqa: E402
from phase5_trajectories.bottleneck_us101_sanity import (  # noqa: E402
    MATCHED_WINDOW_M,
    measure_queue_growth,
)
from phase5_trajectories.open_road_bottleneck import (  # noqa: E402
    MERGE_X_M,
    SEEDS,
    BottleneckConfig,
    simulate_bottleneck,
)
from phase5_trajectories.open_road_bottleneck_2lane import (  # noqa: E402
    Bottleneck2LaneConfig,
    simulate_bottleneck_2lane,
)
from phase5_trajectories.wave_validation import (  # noqa: E402
    DEFAULT_DT_S,
    DEFAULT_DX_M,
    bin_trajectories_to_grid,
    measure_waves,
)

RESULTS_DIR = REPO_ROOT / "results" / "phase5e"
OUT_JSON = RESULTS_DIR / "realistic_bottleneck.json"
OUT_HEADLINE_CSV = RESULTS_DIR / "realistic_bottleneck_headline.csv"
OUT_TWEAK_JSON = RESULTS_DIR / "low_merge_tweak.json"
OUT_FIG = RESULTS_DIR / "realistic_bottleneck_comparison.png"

US101_QG_LOW = 0.52
US101_QG_HIGH = 1.21
US101_QG_MID = 0.5 * (US101_QG_LOW + US101_QG_HIGH)

ONE_LANE_INFLOWS = (1500.0, 1600.0, 1750.0)
TWO_LANE_PER_LANE_INFLOW = 1650.0
RAMP_HIGH_VEH_H = 480.0
RAMP_LOW_VEH_H = 120.0
TAU_CLOUD_S = 2.0
FREEFLOW_HEADWAY_CAP_S = 1.85

HEADLINE_CONDITIONS: Tuple[Tuple[str, float, str, Optional[float]], ...] = (
    ("human", 0.0, "human", None),
    ("follower_stopper_5", 0.05, "follower_stopper", None),
    ("cloud_lookahead_5", 0.05, "cloud_lookahead", TAU_CLOUD_S),
    ("resilient_cloud_fixed_5", 0.05, "resilient_cloud", TAU_CLOUD_S),
    ("follower_stopper_10", 0.10, "follower_stopper", None),
    ("cloud_lookahead_10", 0.10, "cloud_lookahead", TAU_CLOUD_S),
    ("resilient_cloud_fixed_10", 0.10, "resilient_cloud", TAU_CLOUD_S),
)


def _init_worker() -> None:
    load_calibrated_driver_bank()


def _measure_grid_metrics(
    t_s: np.ndarray, x_m: np.ndarray, v_mps: np.ndarray, merge_x_m: float, warmup_s: float, total_s: float
) -> Dict[str, float]:
    g_full, c_full = bin_trajectories_to_grid(
        t_s, x_m, v_mps, DEFAULT_DT_S, DEFAULT_DX_M, 0.0, merge_x_m, warmup_s, total_s
    )
    wm_full = measure_waves(g_full, DEFAULT_DT_S, DEFAULT_DX_M, periodic=False, grid_coverage=c_full)
    qg_full = measure_queue_growth(g_full, DEFAULT_DT_S, DEFAULT_DX_M)

    g_match, c_match = bin_trajectories_to_grid(
        t_s, x_m, v_mps, DEFAULT_DT_S, DEFAULT_DX_M, merge_x_m - MATCHED_WINDOW_M, merge_x_m, warmup_s, total_s
    )
    wm_match = measure_waves(g_match, DEFAULT_DT_S, DEFAULT_DX_M, periodic=False, grid_coverage=c_match)
    qg_match = measure_queue_growth(g_match, DEFAULT_DT_S, DEFAULT_DX_M)
    return {
        "queue_growth_560m_kmh": float(qg_match["queue_growth_40_kmh"]),
        "queue_growth_3km_kmh": float(qg_full["queue_growth_40_kmh"]),
        "wave_speed_3km_kmh": float(wm_full.wave_speed_kmh),
        "wave_speed_560m_kmh": float(wm_match.wave_speed_kmh),
        "wave_detected_3km": float(wm_full.wave_detected),
    }


def _run_calib_job(job: Tuple[str, float, int]) -> Dict[str, Any]:
    setup_key, q_val, seed = job
    if setup_key.startswith("1lane_"):
        cfg = BottleneckConfig(mainline_inflow_veh_h=q_val, ramp_inflow_veh_h=RAMP_HIGH_VEH_H)
        res = simulate_bottleneck(cfg, seed, controller="human", record_upstream_grid=True)
        assert res.upstream_samples is not None
        gm = _measure_grid_metrics(*res.upstream_samples, cfg.merge_x_m, cfg.warmup_s, cfg.total_s)
        return {
            "setup": setup_key,
            "n_lanes": 1,
            "inflow_per_lane_veh_h": q_val,
            "seed": seed,
            "throughput_veh_h": float(res.metrics["throughput_veh_h"]),
            "throughput_per_lane_veh_h": float(res.metrics["throughput_veh_h"]),
            "collisions": float(res.metrics["collisions"]),
            "lane_changes": 0.0,
            **gm,
        }
    else:
        cfg2 = Bottleneck2LaneConfig(mainline_inflow_per_lane_veh_h=q_val, ramp_inflow_veh_h=RAMP_HIGH_VEH_H)
        res2 = simulate_bottleneck_2lane(cfg2, seed, controller="human", record_upstream_grid=True)
        assert res2.upstream_samples is not None
        gm = _measure_grid_metrics(*res2.upstream_samples, cfg2.merge_x_m, cfg2.warmup_s, cfg2.total_s)
        return {
            "setup": setup_key,
            "n_lanes": 2,
            "inflow_per_lane_veh_h": q_val,
            "seed": seed,
            "throughput_veh_h": float(res2.metrics["throughput_veh_h"]),
            "throughput_per_lane_veh_h": float(res2.metrics["throughput_per_lane_veh_h"]),
            "collisions": float(res2.metrics["collisions"]),
            "lane_changes": float(res2.metrics["lane_changes"]),
            **gm,
        }


def _run_headline_job(job: Tuple[str, float, str, float, str, Optional[float], int]) -> Dict[str, Any]:
    setup_key, q_val, label, pen, ctrl, tau, seed = job
    r_cfg = (
        ResilientConfig(alert_duration_s=10.0, merge_ignore_x_m=MERGE_X_M, merge_ignore_half_width_m=100.0)
        if ctrl == "resilient_cloud"
        else None
    )
    if setup_key.startswith("1lane_"):
        cfg = BottleneckConfig(mainline_inflow_veh_h=q_val, ramp_inflow_veh_h=RAMP_HIGH_VEH_H)
        res = simulate_bottleneck(
            cfg, seed, condition=label, penetration=pen, controller=ctrl,
            tau_cloud_s=tau, merge_rate_label="high", resilient_cfg=r_cfg,
        )
        m = res.metrics
        return {
            "condition": label,
            "controller": ctrl,
            "penetration_pct": round(pen * 100.0, 1),
            "seed": seed,
            "throughput_veh_h": float(m["throughput_veh_h"]),
            "throughput_per_lane_veh_h": float(m["throughput_veh_h"]),
            "travel_time_s": float(m["travel_time_s"]),
            "speed_std_kmh": float(m["speed_std_kmh"]),
            "peak_upstream_drop_kmh": float(m["peak_upstream_drop_kmh"]),
            "hard_brake_events": float(m["hard_brake_events"]),
            "hard_brake_events_non_shield": float(m["hard_brake_events_non_shield"]),
            "min_gap_m": float(m["min_gap_m"]),
            "collisions": float(m["collisions"]),
            "cloud_window_hit_pct": float(m["cloud_window_hit_fraction"] * 100.0) if np.isfinite(m["cloud_window_hit_fraction"]) else float("nan"),
            "lane_changes": 0.0,
            "natural_cutins_ahead_of_av": 0.0,
            "resilient_cutin_detections": float(m["resilient_cutin_detections"]),
            "resilient_ignored_merge_events": float(m["resilient_ignored_merge_events"]),
        }
    else:
        cfg2 = Bottleneck2LaneConfig(mainline_inflow_per_lane_veh_h=q_val, ramp_inflow_veh_h=RAMP_HIGH_VEH_H)
        res2 = simulate_bottleneck_2lane(
            cfg2, seed, condition=label, penetration=pen, controller=ctrl,
            tau_cloud_s=tau, resilient_cfg=r_cfg,
        )
        m = res2.metrics
        return {
            "condition": label,
            "controller": ctrl,
            "penetration_pct": round(pen * 100.0, 1),
            "seed": seed,
            "throughput_veh_h": float(m["throughput_veh_h"]),
            "throughput_per_lane_veh_h": float(m["throughput_per_lane_veh_h"]),
            "travel_time_s": float(m["travel_time_s"]),
            "speed_std_kmh": float(m["speed_std_kmh"]),
            "peak_upstream_drop_kmh": float(m["peak_upstream_drop_kmh"]),
            "hard_brake_events": float(m["hard_brake_events"]),
            "hard_brake_events_non_shield": float(m["hard_brake_events_non_shield"]),
            "min_gap_m": float(m["min_gap_m"]),
            "collisions": float(m["collisions"]),
            "cloud_window_hit_pct": float(m["cloud_window_hit_fraction"] * 100.0) if np.isfinite(m["cloud_window_hit_fraction"]) else float("nan"),
            "lane_changes": float(m["lane_changes"]),
            "natural_cutins_ahead_of_av": float(m["natural_cutins_ahead_of_av"]),
            "resilient_cutin_detections": float(m["resilient_cutin_detections"]),
            "resilient_ignored_merge_events": float(m["resilient_ignored_merge_events"]),
        }


def _run_tweak_job(job: Tuple[str, float, str, int]) -> Dict[str, Any]:
    mr_label, ramp_q, variant, seed = job
    cfg = BottleneckConfig(ramp_inflow_veh_h=ramp_q)
    if variant == "human":
        res = simulate_bottleneck(cfg, seed, condition="human", penetration=0.0, controller="human", merge_rate_label=mr_label)
    elif variant == "cloud_original":
        res = simulate_bottleneck(
            cfg, seed, condition="cloud_original", penetration=0.10, controller="cloud_lookahead",
            tau_cloud_s=TAU_CLOUD_S, merge_rate_label=mr_label, record_freeflow_diag=True,
        )
    elif variant == "cloud_headway_cap":
        res = simulate_bottleneck(
            cfg, seed, condition="cloud_headway_cap", penetration=0.10, controller="cloud_lookahead",
            tau_cloud_s=TAU_CLOUD_S, merge_rate_label=mr_label,
            ctrl_cfg=ControllerConfig(freeflow_headway_cap_s=FREEFLOW_HEADWAY_CAP_S),
            record_freeflow_diag=True,
        )
    else:
        raise ValueError(variant)
    m = res.metrics
    av_hw = float(res.freeflow_diag["av_headway_mean_s"]) if res.freeflow_diag and "av_headway_mean_s" in res.freeflow_diag else float("nan")
    return {
        "merge_rate": mr_label,
        "variant": variant,
        "seed": seed,
        "throughput_veh_h": float(m["throughput_veh_h"]),
        "travel_time_s": float(m["travel_time_s"]),
        "hard_brake_events": float(m["hard_brake_events"]),
        "min_gap_m": float(m["min_gap_m"]),
        "collisions": float(m["collisions"]),
        "av_freeflow_headway_s": av_hw,
    }


def _stat_dict(arr: np.ndarray) -> Dict[str, float]:
    vals = arr[np.isfinite(arr)]
    if len(vals) == 0:
        return {"mean": None, "std": None, "ci95": None}
    st = mean_ci95(vals)
    return {
        "mean": round(st["mean"], 3),
        "std": round(st["std"], 3),
        "ci95": round(st["ci95_half"], 3) if len(vals) > 1 else 0.0,
        "ci95_low": round(st["ci95_low"], 3),
        "ci95_high": round(st["ci95_high"], 3),
    }


def _plot_figure(calib_sum: Dict[str, Any], head_sum: Dict[str, Any], tweak_sum: Dict[str, Any], out_path: Path) -> None:
    fig, axes = plt.subplots(1, 3, figsize=(15.0, 5.0))
    fig.patch.set_facecolor("white")

    # Panel A: Queue growth calibration vs real US-101
    ax = axes[0]
    setups = [
        ("1lane_1500", "1L 1,500"),
        ("1lane_1600", "1L 1,600"),
        ("1lane_1750", "1L 1,750\n(PR #24)"),
        ("2lane_1650", "2L MOBIL\n1,650/ln"),
    ]
    x = np.arange(len(setups))
    w = 0.35
    m560 = [calib_sum[k]["queue_growth_560m_kmh"]["mean"] for k, _ in setups]
    c560 = [calib_sum[k]["queue_growth_560m_kmh"]["ci95"] for k, _ in setups]
    m3k = [calib_sum[k]["queue_growth_3km_kmh"]["mean"] for k, _ in setups]
    c3k = [calib_sum[k]["queue_growth_3km_kmh"]["ci95"] for k, _ in setups]
    ax.axhspan(US101_QG_LOW, US101_QG_HIGH, color="#10b981", alpha=0.22, label="Real US-101 (+0.52 to +1.21)")
    ax.bar(x - w / 2, m560, w, yerr=c560, capsize=3, color="#2563eb", edgecolor="black", linewidth=0.5, label="Matched 560 m window")
    ax.bar(x + w / 2, m3k, w, yerr=c3k, capsize=3, color="#93c5fd", edgecolor="black", linewidth=0.5, label="Full 3 km corridor")
    ax.set_xticks(x)
    ax.set_xticklabels([lbl for _, lbl in setups], fontsize=8.5)
    ax.set_ylabel("Upstream queue growth rate (km/h)")
    ax.set_title("A. All-Human Queue Growth vs. Real US-101", fontsize=10.2, fontweight="bold")
    ax.grid(axis="y", alpha=0.25)
    ax.legend(fontsize=7.8, loc="upper left")

    # Panel B: Headline comparison on selected realistic setup
    ax = axes[1]
    sel = head_sum["selected_setup"]
    aggs = head_sum["aggregates"]
    ctrls = [
        ("human", "All-Human", "#6b7280"),
        ("follower_stopper", "FollowerStopper", "#d97706"),
        ("cloud_lookahead", "Cloud Look-Ahead", "#2563eb"),
        ("resilient_cloud_fixed", "Fixed Resilient", "#059669"),
    ]
    xp = np.arange(2)
    bw = 0.19
    for i, (ckey, clbl, col) in enumerate(ctrls):
        means, cis = [], []
        for p in ("5", "10"):
            k = "human" if ckey == "human" else f"{ckey}_{p}"
            means.append(aggs[k]["throughput_veh_h"]["mean"])
            cis.append(aggs[k]["throughput_veh_h"]["ci95"])
        ax.bar(xp + (i - 1.5) * bw, means, bw, yerr=cis, capsize=3, color=col, edgecolor="black", linewidth=0.5, label=clbl)
    ax.set_xticks(xp)
    ax.set_xticklabels(["5% AV", "10% AV"])
    ax.set_ylabel("Total detector throughput (veh/h)")
    ax.set_title(f"B. Headline Comparison ({sel}, 30 seeds)", fontsize=10.2, fontweight="bold")
    if sel.startswith("2lane_"):
        ax.set_ylim(bottom=3000)
    else:
        ax.set_ylim(bottom=1300)
    ax.grid(axis="y", alpha=0.25)
    ax.legend(fontsize=7.8, loc="lower right")

    # Panel C: Part 4 Low-merge & High-merge tweak (paired diff vs All-Human)
    ax = axes[2]
    xt = np.arange(2)
    tw_w = 0.32
    orig_diffs = [
        tweak_sum["low"]["paired_vs_human"]["cloud_original"]["mean_diff"],
        tweak_sum["high"]["paired_vs_human"]["cloud_original"]["mean_diff"],
    ]
    orig_cis = [
        tweak_sum["low"]["paired_vs_human"]["cloud_original"]["ci95"],
        tweak_sum["high"]["paired_vs_human"]["cloud_original"]["ci95"],
    ]
    cap_diffs = [
        tweak_sum["low"]["paired_vs_human"]["cloud_headway_cap"]["mean_diff"],
        tweak_sum["high"]["paired_vs_human"]["cloud_headway_cap"]["mean_diff"],
    ]
    cap_cis = [
        tweak_sum["low"]["paired_vs_human"]["cloud_headway_cap"]["ci95"],
        tweak_sum["high"]["paired_vs_human"]["cloud_headway_cap"]["ci95"],
    ]
    ax.axhline(0.0, color="black", linewidth=0.9)
    ax.bar(xt - tw_w / 2, orig_diffs, tw_w, yerr=orig_cis, capsize=3, color="#2563eb", edgecolor="black", linewidth=0.5, label="Original Cloud")
    ax.bar(xt + tw_w / 2, cap_diffs, tw_w, yerr=cap_cis, capsize=3, color="#7c3aed", edgecolor="black", linewidth=0.5, label=f"Free-flow cap ({FREEFLOW_HEADWAY_CAP_S} s)")
    ax.set_xticks(xt)
    ax.set_xticklabels(["Low Merge\n(120 veh/h)", "High Merge\n(480 veh/h)"])
    ax.set_ylabel("Throughput gain vs. All-Human (veh/h)")
    ax.set_title("C. Part 4: Free-Flow Headway Cap Tweak (10% AV)", fontsize=10.2, fontweight="bold")
    ax.grid(axis="y", alpha=0.25)
    ax.legend(fontsize=7.8, loc="upper left")

    fig.suptitle(
        "Phase 5E Parts 3 & 4: US-101-Matched Realistic Bottleneck & Free-Flow Headway Tweak",
        fontsize=12.0, fontweight="bold", y=0.99,
    )
    plt.tight_layout(rect=[0, 0, 1, 0.94])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=180)
    plt.close(fig)


def run_all(
    seeds: Tuple[int, ...] = SEEDS,
    workers: int = 0,
    out_dir: Path = RESULTS_DIR,
) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    t0 = time.time()
    out_dir.mkdir(parents=True, exist_ok=True)
    n_workers = workers if workers > 0 else None

    # --- Part 3a + 3b: Calibration sweep (all-human, 30 seeds) ---
    calib_specs = [
        ("1lane_1500", 1500.0),
        ("1lane_1600", 1600.0),
        ("1lane_1750", 1750.0),
        ("2lane_1650", TWO_LANE_PER_LANE_INFLOW),
    ]
    calib_jobs = [(k, q, s) for k, q in calib_specs for s in seeds]
    if workers == 1:
        calib_rows = [_run_calib_job(j) for j in calib_jobs]
    else:
        with ProcessPoolExecutor(max_workers=n_workers, initializer=_init_worker) as pool:
            calib_rows = list(pool.map(_run_calib_job, calib_jobs))
    df_cal = pd.DataFrame(calib_rows)
    assert int(df_cal["collisions"].sum()) == 0, "Non-zero collisions in Part 3 calibration!"

    calib_summary: Dict[str, Any] = {}
    for k, q in calib_specs:
        g = df_cal[df_cal["setup"] == k]
        calib_summary[k] = {
            "n_lanes": int(g["n_lanes"].iloc[0]),
            "inflow_per_lane_veh_h": q,
            "n_seeds": int(len(g)),
            "queue_growth_560m_kmh": _stat_dict(g["queue_growth_560m_kmh"].to_numpy(dtype=float)),
            "queue_growth_3km_kmh": _stat_dict(g["queue_growth_3km_kmh"].to_numpy(dtype=float)),
            "wave_speed_3km_kmh": _stat_dict(g["wave_speed_3km_kmh"].to_numpy(dtype=float)),
            "throughput_veh_h": _stat_dict(g["throughput_veh_h"].to_numpy(dtype=float)),
            "throughput_per_lane_veh_h": _stat_dict(g["throughput_per_lane_veh_h"].to_numpy(dtype=float)),
            "lane_changes": _stat_dict(g["lane_changes"].to_numpy(dtype=float)),
        }

    # Select setup whose 560 m queue growth best matches real US-101 (+0.52 to +1.21 km/h)
    best_setup, best_q = min(
        calib_specs,
        key=lambda spec: abs(calib_summary[spec[0]]["queue_growth_560m_kmh"]["mean"] - US101_QG_MID),
    )
    print(
        f"[Part 3ab] Selected setup: {best_setup} "
        f"(560 m queue growth = {calib_summary[best_setup]['queue_growth_560m_kmh']['mean']:.2f} km/h "
        f"vs US-101 +0.52..+1.21 km/h).",
        flush=True,
    )

    # --- Part 3 Headline comparison on selected setup ---
    head_jobs = [(best_setup, best_q, *cond, s) for cond in HEADLINE_CONDITIONS for s in seeds]
    if workers == 1:
        head_rows = [_run_headline_job(j) for j in head_jobs]
    else:
        with ProcessPoolExecutor(max_workers=n_workers, initializer=_init_worker) as pool:
            head_rows = list(pool.map(_run_headline_job, head_jobs))
    df_head = pd.DataFrame(head_rows).sort_values(["condition", "seed"]).reset_index(drop=True)
    assert int(df_head["collisions"].sum()) == 0, "Non-zero collisions in Part 3 headline!"

    head_metrics = (
        "throughput_veh_h", "throughput_per_lane_veh_h", "travel_time_s", "speed_std_kmh",
        "peak_upstream_drop_kmh", "hard_brake_events", "hard_brake_events_non_shield",
        "min_gap_m", "cloud_window_hit_pct", "lane_changes", "natural_cutins_ahead_of_av",
        "resilient_cutin_detections", "resilient_ignored_merge_events",
    )
    head_aggs: Dict[str, Any] = {}
    for label, _, _, _ in HEADLINE_CONDITIONS:
        g = df_head[df_head["condition"] == label]
        head_aggs[label] = {"n_seeds": int(len(g)), **{m: _stat_dict(g[m].to_numpy(dtype=float)) for m in head_metrics}}

    df_hu = df_head[df_head["condition"] == "human"]
    head_paired: Dict[str, Any] = {}
    for label, _, _, _ in HEADLINE_CONDITIONS:
        if label == "human":
            continue
        g = df_head[df_head["condition"] == label]
        head_paired[label] = {}
        for m in ("throughput_veh_h", "throughput_per_lane_veh_h", "travel_time_s", "speed_std_kmh", "peak_upstream_drop_kmh", "hard_brake_events", "hard_brake_events_non_shield"):
            mg = {int(s): float(v) for s, v in zip(g["seed"], g[m])}
            mh = {int(s): float(v) for s, v in zip(df_hu["seed"], df_hu[m])}
            d = paired_diff_ci95(mg, mh)
            head_paired[label][m] = {
                "mean_diff": round(d["mean_diff"], 3),
                "ci95": round(d["ci95_half"], 3),
                "ci95_low": round(d["ci95_low"], 3),
                "ci95_high": round(d["ci95_high"], 3),
                "significant": bool(d["ci95_low"] > 0.0 or d["ci95_high"] < 0.0),
            }

    headline_summary = {
        "selected_setup": best_setup,
        "selected_inflow_per_lane_veh_h": best_q,
        "ramp_inflow_veh_h": RAMP_HIGH_VEH_H,
        "n_seeds": len(seeds),
        "n_runs": int(len(df_head)),
        "total_collisions": 0,
        "aggregates": head_aggs,
        "paired_vs_human": head_paired,
    }

    # --- Part 4: Low-merge free-flow headway cap tweak ---
    tweak_jobs = [
        (mr, rq, var, s)
        for mr, rq in (("low", RAMP_LOW_VEH_H), ("high", RAMP_HIGH_VEH_H))
        for var in ("human", "cloud_original", "cloud_headway_cap")
        for s in seeds
    ]
    if workers == 1:
        tweak_rows = [_run_tweak_job(j) for j in tweak_jobs]
    else:
        with ProcessPoolExecutor(max_workers=n_workers, initializer=_init_worker) as pool:
            tweak_rows = list(pool.map(_run_tweak_job, tweak_jobs))
    df_tw = pd.DataFrame(tweak_rows)
    assert int(df_tw["collisions"].sum()) == 0, "Non-zero collisions in Part 4!"

    tweak_summary: Dict[str, Any] = {
        "milestone": "5E Part 4",
        "tweak_description": f"Cloud Look-Ahead freeflow_headway_cap_s={FREEFLOW_HEADWAY_CAP_S} s when v_downstream >= 18.0 m/s",
        "n_seeds": len(seeds),
        "total_collisions": 0,
    }
    for mr in ("low", "high"):
        sub = df_tw[df_tw["merge_rate"] == mr]
        hu = sub[sub["variant"] == "human"]
        orig = sub[sub["variant"] == "cloud_original"]
        cap = sub[sub["variant"] == "cloud_headway_cap"]
        pvh = {}
        for name, g in (("cloud_original", orig), ("cloud_headway_cap", cap)):
            d = paired_diff_ci95(
                {int(s): float(v) for s, v in zip(g["seed"], g["throughput_veh_h"])},
                {int(s): float(v) for s, v in zip(hu["seed"], hu["throughput_veh_h"])},
            )
            pvh[name] = {
                "mean_diff": round(d["mean_diff"], 3),
                "ci95": round(d["ci95_half"], 3),
                "ci95_low": round(d["ci95_low"], 3),
                "ci95_high": round(d["ci95_high"], 3),
                "significant": bool(d["ci95_low"] > 0.0 or d["ci95_high"] < 0.0),
            }
        d_cap_orig = paired_diff_ci95(
            {int(s): float(v) for s, v in zip(cap["seed"], cap["throughput_veh_h"])},
            {int(s): float(v) for s, v in zip(orig["seed"], orig["throughput_veh_h"])},
        )
        tweak_summary[mr] = {
            "aggregates": {
                v: {
                    "throughput_veh_h": _stat_dict(sub[sub["variant"] == v]["throughput_veh_h"].to_numpy(dtype=float)),
                    "travel_time_s": _stat_dict(sub[sub["variant"] == v]["travel_time_s"].to_numpy(dtype=float)),
                    "hard_brake_events": _stat_dict(sub[sub["variant"] == v]["hard_brake_events"].to_numpy(dtype=float)),
                    "av_freeflow_headway_s": _stat_dict(sub[sub["variant"] == v]["av_freeflow_headway_s"].to_numpy(dtype=float)),
                }
                for v in ("human", "cloud_original", "cloud_headway_cap")
            },
            "paired_vs_human": pvh,
            "paired_cap_vs_original": {
                "mean_diff": round(d_cap_orig["mean_diff"], 3),
                "ci95": round(d_cap_orig["ci95_half"], 3),
                "significant": bool(d_cap_orig["ci95_low"] > 0.0 or d_cap_orig["ci95_high"] < 0.0),
            },
        }

    realistic_summary = {
        "milestone": "5E Part 3",
        "us101_target_queue_growth_kmh": [US101_QG_LOW, US101_QG_HIGH],
        "n_seeds": len(seeds),
        "seeds": list(seeds),
        "total_collisions": 0,
        "elapsed_s": round(time.time() - t0, 2),
        "calibration_sweep": calib_summary,
        "headline_comparison": headline_summary,
    }

    df_head.to_csv(out_dir / "realistic_bottleneck_headline.csv", index=False)
    (out_dir / "realistic_bottleneck.json").write_text(json.dumps(realistic_summary, indent=2))
    (out_dir / "low_merge_tweak.json").write_text(json.dumps(tweak_summary, indent=2))
    _plot_figure(calib_summary, headline_summary, tweak_summary, out_dir / "realistic_bottleneck_comparison.png")
    print(f"[Parts 3&4] Completed all runs in {realistic_summary['elapsed_s']:.1f}s (0 collisions).", flush=True)
    return realistic_summary, tweak_summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Phase 5E Parts 3 & 4: Realistic bottleneck & low-merge tweak")
    parser.add_argument("--workers", type=int, default=0)
    args = parser.parse_args()
    run_all(workers=args.workers)


if __name__ == "__main__":
    main()
