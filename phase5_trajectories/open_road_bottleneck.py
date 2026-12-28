"""Phase 5 Part 3C-EXT: 5 km open-road on-ramp bottleneck test & safety-shield audit.

Gives AV controllers a fair open-road test with a genuine growing stop-and-go
bottleneck (unlike Part 3C's short 20-car platoon behind a real leader):

* Road: straight single-lane open road, 5,000 m (5 km), with a 600 m exit
  buffer past 5,000 m so downstream traffic remains visible to AVs near the
  exit. No ring, no wrap-around.
* On-ramp merge at x = 3,000 m injecting calibrated human drivers at three fixed
  rates: low (120 veh/h), medium (300 veh/h), and high (480 veh/h). At high
  merge rate, all-human traffic reliably breaks down into a stop-and-go
  bottleneck propagating upstream of 3 km.
* Traffic: constant main-line inflow (1,750 veh/h; 100+ active calibrated human
  drivers on the 5 km road at all times, ~290 main-line arrivals over 600 s),
  drawing whole (v0, T, s0, a_max, b) rows from results/phase5/idm_calibrated.json.
* Run: 600 s total, first 120 s warm-up not scored, [120, 600] s scored (480 s).
* AVs: 0%, 5%, and 10% penetration among main-line vehicles, spaced evenly,
  paired across 30 seeds (42..71) with identical driver parameter draws and
  per-vehicle acceleration noise.
* Controllers: FollowerStopper, Cloud Look-Ahead (tau = 0 s and 2 s), and
  Resilient Cloud (tau = 2 s).
* Safety-shield audit: audits apply_safety_shield override rates (per car per
  minute, split human vs AV) and shield-triggered vs non-shield hard brakes
  across BOTH Part 3C (open_road_replay.py) and Part 3C-EXT (this bottleneck).

Usage
-----
    python phase5_trajectories/open_road_bottleneck.py
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase2_sim.controllers import (  # noqa: E402
    ControllerConfig,
    cloud_lookahead_accel,
    follower_stopper_accel,
)
from phase2_sim.highway_env import (  # noqa: E402
    MPS_TO_KMH,
    DriverParams,
    apply_safety_shield,
    idm_accel,
    load_calibrated_driver_bank,
)
from phase3_resilient.controllers import AVObservation, ResilientCloudController  # noqa: E402
from phase5_trajectories import open_road_replay as orr  # noqa: E402
from phase5_trajectories.wave_validation import summarize_ci  # noqa: E402

DT_S = 0.1
CAR_LENGTH_M = 5.0
ROAD_LENGTH_M = 5000.0
EXIT_BUFFER_M = 600.0
EXIT_X_M = ROAD_LENGTH_M + EXIT_BUFFER_M
MERGE_X_M = 3000.0
DETECTOR_X_M = 3500.0
TOTAL_S = 600.0
WARMUP_S = 120.0
SCORED_S = TOTAL_S - WARMUP_S
HUMAN_NOISE_STD = 0.08
HARD_BRAKE_THRESHOLD = -2.0
A_EMERGENCY_MIN = -6.0
A_MAX_PHYS = 2.5
U_EMA_TAU_S = 25.0
IDM_V0_MPS = 30.0
IDM_DELTA = 4.0

MAINLINE_INFLOW_VEH_H = 1750.0
MERGE_RATES: Tuple[Tuple[str, float], ...] = (
    ("low", 120.0),
    ("medium", 300.0),
    ("high", 480.0),
)

# (label, av_penetration, controller_key, tau_cloud_s)
CONDITIONS: Tuple[Tuple[str, float, str, Optional[float]], ...] = (
    ("human", 0.0, "human", None),
    ("follower_stopper", 0.05, "follower_stopper", None),
    ("cloud_lookahead_tau0", 0.05, "cloud_lookahead", 0.0),
    ("cloud_lookahead_tau2", 0.05, "cloud_lookahead", 2.0),
    ("resilient_cloud_tau2", 0.05, "resilient_cloud", 2.0),
    ("follower_stopper", 0.10, "follower_stopper", None),
    ("cloud_lookahead_tau0", 0.10, "cloud_lookahead", 0.0),
    ("cloud_lookahead_tau2", 0.10, "cloud_lookahead", 2.0),
    ("resilient_cloud_tau2", 0.10, "resilient_cloud", 2.0),
)

UPSTREAM_ZONES: Tuple[Tuple[str, float, float], ...] = (
    ("z1_1000_1500", 1000.0, 1500.0),
    ("z2_1500_2000", 1500.0, 2000.0),
    ("z3_2000_2500", 2000.0, 2500.0),
    ("z4_2500_2950", 2500.0, 2950.0),
)

SEEDS: Tuple[int, ...] = tuple(range(42, 72))  # 30 paired seeds

RESULTS_JSON = REPO_ROOT / "results" / "phase5" / "open_road_bottleneck.json"
RESULTS_CSV = REPO_ROOT / "results" / "phase5" / "open_road_bottleneck.csv"
SHIELD_JSON = REPO_ROOT / "results" / "phase5" / "safety_shield_audit.json"
SHIELD_CSV = REPO_ROOT / "results" / "phase5" / "safety_shield_audit.csv"
FIG_BOTTLENECK = HERE / "figures" / "open_road_bottleneck.png"
FIG_SHIELD = HERE / "figures" / "safety_shield_audit.png"


@dataclass(frozen=True)
class BottleneckConfig:
    road_length_m: float = ROAD_LENGTH_M
    exit_buffer_m: float = EXIT_BUFFER_M
    merge_x_m: float = MERGE_X_M
    detector_x_m: float = DETECTOR_X_M
    total_s: float = TOTAL_S
    warmup_s: float = WARMUP_S
    dt_s: float = DT_S
    mainline_inflow_veh_h: float = MAINLINE_INFLOW_VEH_H
    ramp_inflow_veh_h: float = 300.0
    human_noise_std: float = HUMAN_NOISE_STD


@dataclass
class BottleneckResult:
    merge_rate_label: str
    ramp_inflow_veh_h: float
    condition: str
    penetration: float
    controller: str
    tau_cloud_s: Optional[float]
    seed: int
    metrics: Dict[str, float]


def equilibrium_inflow_speed(q_veh_h: float, bank: Optional[np.ndarray] = None) -> float:
    """Free-flow branch equilibrium speed (m/s) for the median calibrated driver."""
    if bank is None:
        bank = load_calibrated_driver_bank()
    med = np.median(bank, axis=0)
    v0, T, s0 = float(med[0]), float(med[1]), float(med[2])
    best_v = 22.0
    best_err = float("inf")
    for v in np.linspace(16.0, v0 - 0.5, 600):
        s = (s0 + v * T) / np.sqrt(max(1e-9, 1.0 - (v / v0) ** IDM_DELTA))
        q = (1000.0 / (s + CAR_LENGTH_M)) * v * 3.6
        err = abs(q - q_veh_h)
        if err < best_err:
            best_err = err
            best_v = float(v)
    return best_v


def is_av_mainline_slot(main_idx: int, penetration: float) -> bool:
    """Deterministic even spacing of AVs among main-line vehicles."""
    if penetration <= 0.0:
        return False
    stride = max(1, int(round(1.0 / penetration)))
    return (main_idx % stride) == (stride // 2)


def simulate_bottleneck(
    cfg: BottleneckConfig,
    seed: int,
    condition: str = "human",
    penetration: float = 0.0,
    controller: str = "human",
    tau_cloud_s: Optional[float] = None,
    merge_rate_label: str = "medium",
    bank: Optional[np.ndarray] = None,
    ctrl_cfg: Optional[ControllerConfig] = None,
) -> BottleneckResult:
    """Run one 5 km straight-road bottleneck simulation with exact paired RNG."""
    if bank is None:
        bank = load_calibrated_driver_bank()
    if ctrl_cfg is None:
        ctrl_cfg = ControllerConfig()

    dt = cfg.dt_s
    n_steps = int(round(cfg.total_s / dt))
    warmup_steps = int(round(cfg.warmup_s / dt))
    scored_s = cfg.total_s - cfg.warmup_s
    exit_x = cfg.road_length_m + cfg.exit_buffer_m

    # Paired RNG streams: identical driver draws & noise table per seed across all conditions
    max_main = int(cfg.mainline_inflow_veh_h * cfg.total_s / 3600.0) + 250
    max_ramp = int(max(cfg.ramp_inflow_veh_h, 1.0) * cfg.total_s / 3600.0) + 150
    max_vehicles = max_main + max_ramp

    rng_main = np.random.default_rng(seed * 1000 + 1)
    rng_ramp = np.random.default_rng(seed * 1000 + 2)
    rng_noise = np.random.default_rng(seed * 1000 + 3)

    main_bank_rows = bank[rng_main.integers(0, len(bank), size=max_main)]
    ramp_bank_rows = bank[rng_ramp.integers(0, len(bank), size=max_ramp)]
    noise_table = (
        rng_noise.normal(0.0, cfg.human_noise_std, size=(n_steps, max_vehicles)).astype(np.float32)
        if cfg.human_noise_std > 0.0
        else None
    )

    # Pre-populate the 5 km + exit-buffer corridor at smooth inflow equilibrium
    v_in = equilibrium_inflow_speed(cfg.mainline_inflow_veh_h, bank)
    spacing = v_in * 3600.0 / cfg.mainline_inflow_veh_h
    init_x = np.sort(np.arange(spacing, exit_x, spacing))
    n0 = len(init_x)

    # Assign consecutive main_idx = 0..n0-1 from downstream to upstream so newly
    # entering main-line cars continue seamlessly with n0, n0+1, ...
    main_idx_init = np.arange(n0 - 1, -1, -1, dtype=int)
    rows0 = main_bank_rows[main_idx_init]

    x = init_x.copy()
    v = np.full(n0, v_in, dtype=float)
    v0 = rows0[:, 0].copy()
    T = rows0[:, 1].copy()
    s0 = rows0[:, 2].copy()
    amax = rows0[:, 3].copy()
    b = rows0[:, 4].copy()
    vid = main_idx_init.copy()
    is_av = np.array(
        [
            (controller != "human") and is_av_mainline_slot(int(mi), penetration)
            for mi in main_idx_init
        ],
        dtype=bool,
    )
    u_ema = np.full(n0, v_in, dtype=float)
    t_enter = np.full(n0, -1.0, dtype=float)  # pre-populated cars excluded from 5 km TT
    was_hard = np.zeros(n0, dtype=bool)

    next_main_idx = n0
    next_ramp_idx = 0

    dt_main = 3600.0 / cfg.mainline_inflow_veh_h
    next_main_t = dt_main
    main_queue = 0
    max_main_queue = 0

    dt_ramp = 3600.0 / cfg.ramp_inflow_veh_h if cfg.ramp_inflow_veh_h > 0.0 else 1e12
    next_ramp_t = dt_ramp
    ramp_queue = 0
    max_ramp_queue = 0
    ramp_merged_scored = 0

    ema_alpha = dt / max(U_EMA_TAU_S, dt)
    delay_steps = int(round((0.0 if tau_cloud_s is None else float(tau_cloud_s)) / dt))
    hist_buf: deque[Tuple[np.ndarray, np.ndarray]] = deque(maxlen=delay_steps + 1)
    hist_buf.append((x.copy(), v.copy()))

    resilient = ResilientCloudController() if controller == "resilient_cloud" else None

    # Scored accumulators
    det_crossings = 0
    travel_times: List[float] = []
    collisions = 0
    min_gap = float("inf")

    hard_brakes = 0
    hard_brakes_shield = 0
    hard_brakes_non_shield = 0
    hard_brakes_human = 0
    hard_brakes_av = 0
    hard_brakes_human_non_shield = 0
    hard_brakes_av_non_shield = 0

    shield_overrides_human = 0
    shield_overrides_av = 0
    human_car_steps = 0
    av_car_steps = 0

    cloud_checks = 0
    cloud_hits = 0

    corridor_speed_samples: List[np.ndarray] = []
    zone_speed_samples: Dict[str, List[np.ndarray]] = {z[0]: [] for z in UPSTREAM_ZONES}
    upstream_all_samples: List[np.ndarray] = []
    active_counts: List[int] = []
    active_av_counts: List[int] = []

    for step in range(n_steps):
        t = step * dt
        scored = step >= warmup_steps

        # 1. Process deterministic upstream and on-ramp arrivals
        while t >= next_main_t - 1e-9:
            main_queue += 1
            next_main_t += dt_main
        while t >= next_ramp_t - 1e-9:
            ramp_queue += 1
            next_ramp_t += dt_ramp
        max_main_queue = max(max_main_queue, main_queue)
        max_ramp_queue = max(max_ramp_queue, ramp_queue)

        # Release queued main-line vehicle at x = 0 if entry gap is safe
        if main_queue > 0 and next_main_idx < max_main:
            entry_ok = (len(x) == 0) or ((x[0] - CAR_LENGTH_M) >= max(6.0, 0.35 * v_in))
            if entry_ok:
                v_ent = v_in if len(x) == 0 else min(v_in, float(v[0]))
                row = main_bank_rows[next_main_idx]
                av_flag = (controller != "human") and is_av_mainline_slot(next_main_idx, penetration)
                x = np.r_[0.0, x]
                v = np.r_[v_ent, v]
                v0 = np.r_[row[0], v0]
                T = np.r_[row[1], T]
                s0 = np.r_[row[2], s0]
                amax = np.r_[row[3], amax]
                b = np.r_[row[4], b]
                vid = np.r_[next_main_idx, vid]
                is_av = np.r_[av_flag, is_av]
                u_ema = np.r_[v_ent, u_ema]
                t_enter = np.r_[t, t_enter]
                was_hard = np.r_[False, was_hard]
                next_main_idx += 1
                main_queue -= 1

        # Attempt on-ramp merge at x = merge_x_m (always a calibrated human driver)
        if ramp_queue > 0 and next_ramp_idx < max_ramp:
            idx_after = int(np.searchsorted(x, cfg.merge_x_m, side="left"))
            g_front = (x[idx_after] - CAR_LENGTH_M - cfg.merge_x_m) if idx_after < len(x) else 1e6
            v_lead_m = float(v[idx_after]) if idx_after < len(x) else v_in
            g_rear = (cfg.merge_x_m - CAR_LENGTH_M - x[idx_after - 1]) if idx_after > 0 else 1e6
            v_lag_m = float(v[idx_after - 1]) if idx_after > 0 else v_in

            v_merge = min(v_lead_m, 0.85 * v_lag_m, 18.0)
            v_merge = max(min(v_lead_m, 2.0), v_merge)
            req_front = max(5.0, 0.35 * v_merge)
            req_rear = max(5.0, 0.35 * v_lag_m)

            if g_front >= req_front and g_rear >= req_rear:
                row = ramp_bank_rows[next_ramp_idx]
                ramp_vid = max_main + next_ramp_idx
                x = np.insert(x, idx_after, cfg.merge_x_m)
                v = np.insert(v, idx_after, v_merge)
                v0 = np.insert(v0, idx_after, row[0])
                T = np.insert(T, idx_after, row[1])
                s0 = np.insert(s0, idx_after, row[2])
                amax = np.insert(amax, idx_after, row[3])
                b = np.insert(b, idx_after, row[4])
                vid = np.insert(vid, idx_after, ramp_vid)
                is_av = np.insert(is_av, idx_after, False)
                u_ema = np.insert(u_ema, idx_after, v_merge)
                t_enter = np.insert(t_enter, idx_after, -1.0)
                was_hard = np.insert(was_hard, idx_after, False)
                next_ramp_idx += 1
                ramp_queue -= 1
                if scored:
                    ramp_merged_scored += 1

        n = len(x)
        if n == 0:
            continue

        # 2. Front gaps & leader speeds (open road: NO wrap-around)
        gap = np.empty(n, dtype=float)
        v_lead = np.empty(n, dtype=float)
        gap[:-1] = x[1:] - CAR_LENGTH_M - x[:-1]
        v_lead[:-1] = v[1:]
        gap[-1] = 1e6
        v_lead[-1] = IDM_V0_MPS

        in_corridor = (x >= 0.0) & (x <= cfg.road_length_m)
        if scored and np.any(in_corridor):
            g_c = gap[in_corridor]
            gmin = float(g_c.min())
            if gmin < min_gap:
                min_gap = gmin
            if gmin <= 0.0:
                collisions += int(np.sum(g_c <= 0.0))

        # Local reference speed EMA (adapts smoothly to free flow and congestion)
        u_ema = np.clip((1.0 - ema_alpha) * u_ema + ema_alpha * v_lead, 4.0, IDM_V0_MPS)

        # 3. Compute accelerations: calibrated IDM for humans, AV controller for AVs
        params = DriverParams(v0=v0, T=T, s0=s0, a_max=amax, b=b, delta=IDM_DELTA)
        a = idm_accel(v, gap, v_lead, params)
        if noise_table is not None:
            a = a + noise_table[step, vid]

        av_idx = np.where(is_av)[0]
        if len(av_idx) > 0 and controller != "human":
            if controller == "follower_stopper":
                a[av_idx] = follower_stopper_accel(
                    v[av_idx], gap[av_idx], v_lead[av_idx], u_ema[av_idx], ctrl_cfg
                )
            elif controller in ("cloud_lookahead", "resilient_cloud"):
                xd, vd = hist_buf[0]  # delayed by delay_steps
                v_down = np.empty(len(av_idx), dtype=float)
                for j, i in enumerate(av_idx):
                    dist = xd - x[i]  # open road: plain distance ahead
                    mask = (dist >= ctrl_cfg.cloud_lookahead_min_m) & (
                        dist <= ctrl_cfg.cloud_lookahead_max_m
                    )
                    if scored and in_corridor[i]:
                        cloud_checks += 1
                    if np.any(mask):
                        v_down[j] = float(np.mean(vd[mask]))
                        if scored and in_corridor[i]:
                            cloud_hits += 1
                    else:
                        v_down[j] = u_ema[i]
                if controller == "cloud_lookahead":
                    a[av_idx] = cloud_lookahead_accel(
                        v[av_idx], gap[av_idx], v_lead[av_idx], u_ema[av_idx], v_down, ctrl_cfg
                    )
                else:
                    obs = AVObservation(
                        t=t,
                        dt=dt,
                        ids=vid[av_idx],
                        v=v[av_idx],
                        gap_front=gap[av_idx],
                        v_lead=v_lead[av_idx],
                        u_local=u_ema[av_idx],
                        v_down=v_down,
                        ctrl_cfg=ctrl_cfg,
                    )
                    a[av_idx] = resilient(obs)
            else:
                raise ValueError(f"Unknown controller {controller!r}")

        # 4. Shared safety shield + audit accounting
        a_raw = a
        a = apply_safety_shield(a, v, gap, v_lead, dt, A_EMERGENCY_MIN, A_MAX_PHYS)

        if scored:
            human_c = (~is_av) & in_corridor
            av_c = is_av & in_corridor
            human_car_steps += int(np.sum(human_c))
            av_car_steps += int(np.sum(av_c))

            # Pure safety-shield braking override (excluding +A_MAX_PHYS accel cap)
            shield_override = a < np.minimum(a_raw, A_MAX_PHYS) - 1e-9
            shield_overrides_human += int(np.sum(shield_override & human_c))
            shield_overrides_av += int(np.sum(shield_override & av_c))

            is_hb = (a < HARD_BRAKE_THRESHOLD) & in_corridor
            hb_onset = is_hb & ~was_hard
            hard_brakes += int(np.sum(hb_onset))
            hard_brakes_shield += int(np.sum(hb_onset & shield_override))
            hard_brakes_non_shield += int(np.sum(hb_onset & ~shield_override))
            hard_brakes_human += int(np.sum(hb_onset & human_c))
            hard_brakes_av += int(np.sum(hb_onset & av_c))
            hard_brakes_human_non_shield += int(np.sum(hb_onset & ~shield_override & human_c))
            hard_brakes_av_non_shield += int(np.sum(hb_onset & ~shield_override & av_c))
            was_hard = is_hb
        else:
            was_hard = (a < HARD_BRAKE_THRESHOLD) & in_corridor

        # 5. Trapezoidal integration (open road: NO modulo)
        v_next = np.maximum(0.0, v + a * dt)
        x_next = x + 0.5 * (v + v_next) * dt

        # 6. Fixed-detector throughput & 5 km travel-time measurements
        if scored:
            det_crossings += int(np.sum((x < cfg.detector_x_m) & (x_next >= cfg.detector_x_m)))
            crossed_end = (x < cfg.road_length_m) & (x_next >= cfg.road_length_m) & (t_enter >= 0.0)
            if np.any(crossed_end):
                frac = (cfg.road_length_m - x[crossed_end]) / np.maximum(
                    x_next[crossed_end] - x[crossed_end], 1e-9
                )
                t_cross = t + frac * dt
                travel_times.extend((t_cross - t_enter[crossed_end]).tolist())

            # Sample speeds every 1.0 s (every 10 steps) for speed std & upstream wave zones
            if step % 10 == 0:
                in_c_next = (x_next >= 0.0) & (x_next <= cfg.road_length_m)
                active_counts.append(int(np.sum(in_c_next)))
                active_av_counts.append(int(np.sum(in_c_next & is_av)))
                v_kmh = v_next * MPS_TO_KMH
                if np.any(in_c_next):
                    corridor_speed_samples.append(v_kmh[in_c_next])
                up_mask = (x_next >= 1000.0) & (x_next < 2950.0)
                if np.any(up_mask):
                    upstream_all_samples.append(v_kmh[up_mask])
                for zname, lo, hi in UPSTREAM_ZONES:
                    zm = (x_next >= lo) & (x_next < hi)
                    if np.any(zm):
                        zone_speed_samples[zname].append(v_kmh[zm])

        # 7. Remove exited cars beyond exit_x
        keep = x_next <= exit_x
        x = x_next[keep]
        v = v_next[keep]
        v0 = v0[keep]
        T = T[keep]
        s0 = s0[keep]
        amax = amax[keep]
        b = b[keep]
        vid = vid[keep]
        is_av = is_av[keep]
        u_ema = u_ema[keep]
        t_enter = t_enter[keep]
        was_hard = was_hard[keep]

        hist_buf.append((x.copy(), v.copy()))

    # Aggregate run metrics
    throughput_veh_h = det_crossings / (scored_s / 3600.0)
    mean_tt_s = float(np.mean(travel_times)) if travel_times else float("nan")

    all_v = np.concatenate(corridor_speed_samples) if corridor_speed_samples else np.array([0.0])
    speed_mean_kmh = float(np.mean(all_v))
    speed_std_kmh = float(np.std(all_v))

    up_v = np.concatenate(upstream_all_samples) if upstream_all_samples else np.array([0.0])
    upstream_drop_kmh = float(np.percentile(up_v, 90) - np.percentile(up_v, 10))
    upstream_std_kmh = float(np.std(up_v))

    zone_metrics: Dict[str, float] = {}
    for zname, _, _ in UPSTREAM_ZONES:
        zv = np.concatenate(zone_speed_samples[zname]) if zone_speed_samples[zname] else np.array([0.0])
        zone_metrics[f"{zname}_drop_kmh"] = float(np.percentile(zv, 90) - np.percentile(zv, 10))
        zone_metrics[f"{zname}_std_kmh"] = float(np.std(zv))
        zone_metrics[f"{zname}_p10_kmh"] = float(np.percentile(zv, 10))

    # Peak upstream wave drop across the 4 zones (captures full wave even when Zone 4 is solidly queued)
    peak_upstream_drop_kmh = max(zone_metrics[f"{z[0]}_drop_kmh"] for z in UPSTREAM_ZONES)
    # Wave amplitude growth from upstream free-flow entry (Zone 1) to peak downstream-approaching wave
    wave_amp_growth_kmh = peak_upstream_drop_kmh - zone_metrics["z1_1000_1500_drop_kmh"]

    human_car_min = human_car_steps * dt / 60.0
    av_car_min = av_car_steps * dt / 60.0
    total_car_min = human_car_min + av_car_min

    metrics: Dict[str, float] = {
        "throughput_veh_h": float(throughput_veh_h),
        "detector_crossings": float(det_crossings),
        "travel_time_s": mean_tt_s,
        "completed_trips": float(len(travel_times)),
        "mean_speed_kmh": speed_mean_kmh,
        "speed_std_kmh": speed_std_kmh,
        "upstream_wave_drop_kmh": upstream_drop_kmh,
        "upstream_wave_std_kmh": upstream_std_kmh,
        "peak_upstream_drop_kmh": float(peak_upstream_drop_kmh),
        "wave_amp_growth_kmh": float(wave_amp_growth_kmh),
        "hard_brake_events": float(hard_brakes),
        "hard_brake_events_shield": float(hard_brakes_shield),
        "hard_brake_events_non_shield": float(hard_brakes_non_shield),
        "hard_brake_events_human": float(hard_brakes_human),
        "hard_brake_events_av": float(hard_brakes_av),
        "hard_brake_events_human_non_shield": float(hard_brakes_human_non_shield),
        "hard_brake_events_av_non_shield": float(hard_brakes_av_non_shield),
        "collisions": float(collisions),
        "min_gap_m": float(min_gap),
        "mean_active_cars": float(np.mean(active_counts)) if active_counts else 0.0,
        "mean_active_avs": float(np.mean(active_av_counts)) if active_av_counts else 0.0,
        "ramp_merged_scored": float(ramp_merged_scored),
        "max_main_queue": float(max_main_queue),
        "max_ramp_queue": float(max_ramp_queue),
        "cloud_window_hit_fraction": (
            float(cloud_hits / cloud_checks) if cloud_checks > 0 else float("nan")
        ),
        "cloud_checks": float(cloud_checks),
        "resilient_cutin_detections": (
            float(resilient.cutin_detections) if resilient is not None else 0.0
        ),
        "shield_overrides_total": float(shield_overrides_human + shield_overrides_av),
        "shield_overrides_human": float(shield_overrides_human),
        "shield_overrides_av": float(shield_overrides_av),
        "shield_override_rate_per_car_min": (
            float((shield_overrides_human + shield_overrides_av) / total_car_min)
            if total_car_min > 0.0
            else float("nan")
        ),
        "shield_override_rate_human_per_car_min": (
            float(shield_overrides_human / human_car_min) if human_car_min > 0.0 else float("nan")
        ),
        "shield_override_rate_av_per_car_min": (
            float(shield_overrides_av / av_car_min) if av_car_min > 0.0 else float("nan")
        ),
    }
    metrics.update(zone_metrics)

    return BottleneckResult(
        merge_rate_label=merge_rate_label,
        ramp_inflow_veh_h=cfg.ramp_inflow_veh_h,
        condition=condition,
        penetration=penetration,
        controller=controller,
        tau_cloud_s=tau_cloud_s,
        seed=seed,
        metrics=metrics,
    )


# ------------------------------------------------------------------ parallel workers
def _init_bottleneck_worker() -> None:
    load_calibrated_driver_bank()


def _run_bottleneck_job(job: Tuple[str, float, int, int]) -> Dict[str, Any]:
    rate_label, ramp_q, ci, seed = job
    name, pen, ctrl, tau = CONDITIONS[ci]
    cfg = BottleneckConfig(ramp_inflow_veh_h=ramp_q)
    res = simulate_bottleneck(
        cfg=cfg,
        seed=seed,
        condition=name,
        penetration=pen,
        controller=ctrl,
        tau_cloud_s=tau,
        merge_rate_label=rate_label,
    )
    row: Dict[str, Any] = {
        "merge_rate": rate_label,
        "ramp_inflow_veh_h": ramp_q,
        "condition": name,
        "penetration": pen,
        "penetration_pct": int(round(pen * 100)),
        "controller": ctrl,
        "tau_cloud_s": tau,
        "seed": seed,
    }
    row.update(res.metrics)
    return row


_REPLAY_LEADERS: Dict[str, Any] = {}


def _init_3c_worker(leaders: list) -> None:
    _REPLAY_LEADERS["leaders"] = leaders
    load_calibrated_driver_bank()


def _run_3c_shield_job(job: Tuple[int, int, int]) -> Dict[str, Any]:
    li, draw, ci = job
    leader = _REPLAY_LEADERS["leaders"][li]
    name, n_av, ctrl, tau = orr.CONDITIONS[ci]
    seed = orr.SEED_BASE + 100 * li + draw
    res = orr.simulate_platoon(
        leader, seed, name, n_av, ctrl, tau, driver_params="calibrated", record=False
    )
    row: Dict[str, Any] = {
        "leader_index": li,
        "leader": leader.key,
        "draw": draw,
        "seed": seed,
        "condition": name,
        "n_av": res.n_av,
        "tau_cloud_s": tau,
    }
    for k in (
        "hard_brake_events",
        "hard_brake_events_shield",
        "hard_brake_events_non_shield",
        "hard_brake_events_human",
        "hard_brake_events_av",
        "hard_brake_events_human_non_shield",
        "hard_brake_events_av_non_shield",
        "shield_overrides_total",
        "shield_overrides_human",
        "shield_overrides_av",
        "shield_override_rate_per_car_min",
        "shield_override_rate_human_per_car_min",
        "shield_override_rate_av_per_car_min",
        "collisions",
        "min_gap_m",
    ):
        row[k] = res.metrics[k]
    return row


# ------------------------------------------------------------------ summarization
BOTTLENECK_SUMMARY_METRICS = (
    "throughput_veh_h",
    "travel_time_s",
    "mean_speed_kmh",
    "speed_std_kmh",
    "upstream_wave_drop_kmh",
    "upstream_wave_std_kmh",
    "peak_upstream_drop_kmh",
    "wave_amp_growth_kmh",
    "z1_1000_1500_drop_kmh",
    "z2_1500_2000_drop_kmh",
    "z3_2000_2500_drop_kmh",
    "z4_2500_2950_drop_kmh",
    "hard_brake_events",
    "hard_brake_events_shield",
    "hard_brake_events_non_shield",
    "collisions",
    "min_gap_m",
    "mean_active_cars",
    "cloud_window_hit_fraction",
    "resilient_cutin_detections",
    "shield_override_rate_per_car_min",
    "shield_override_rate_human_per_car_min",
    "shield_override_rate_av_per_car_min",
)

BOTTLENECK_PAIRED_METRICS = (
    "throughput_veh_h",
    "travel_time_s",
    "speed_std_kmh",
    "upstream_wave_drop_kmh",
    "peak_upstream_drop_kmh",
    "wave_amp_growth_kmh",
    "hard_brake_events",
    "hard_brake_events_non_shield",
    "min_gap_m",
)


def summarize_bottleneck(df: pd.DataFrame) -> Dict[str, Any]:
    """Summarize 3C-EXT results by merge rate and condition, with paired diffs vs human."""
    by_rate: Dict[str, Any] = {}
    for rate_label, ramp_q in MERGE_RATES:
        sub_rate = df[df["merge_rate"] == rate_label]
        human_df = sub_rate[
            (sub_rate["condition"] == "human") & (sub_rate["penetration_pct"] == 0)
        ].set_index("seed")

        cond_list = []
        for name, pen, ctrl, tau in CONDITIONS:
            pct = int(round(pen * 100))
            sub = sub_rate[
                (sub_rate["condition"] == name) & (sub_rate["penetration_pct"] == pct)
            ].set_index("seed")
            entry: Dict[str, Any] = {
                "merge_rate": rate_label,
                "ramp_inflow_veh_h": ramp_q,
                "condition": name,
                "penetration_pct": pct,
                "controller": ctrl,
                "tau_cloud_s": tau,
                "n_seeds": int(len(sub)),
                "metrics": {},
                "paired_vs_human": {},
            }
            for m in BOTTLENECK_SUMMARY_METRICS:
                vals = sub[m].dropna().to_numpy(dtype=float)
                entry["metrics"][m] = summarize_ci(vals) if len(vals) > 0 else {"mean": None, "ci95_half": None, "n": 0}
            if name != "human":
                common = sub.index.intersection(human_df.index)
                for m in BOTTLENECK_PAIRED_METRICS:
                    diff = (sub.loc[common, m] - human_df.loc[common, m]).dropna().to_numpy(dtype=float)
                    entry["paired_vs_human"][m] = summarize_ci(diff) if len(diff) > 0 else {"mean": None, "ci95_half": None, "n": 0}
            cond_list.append(entry)
        by_rate[rate_label] = cond_list
    return by_rate


def summarize_3c_shield_audit(df3c: pd.DataFrame) -> List[Dict[str, Any]]:
    """Summarize 3C safety-shield audit with paired diffs vs human for total & non-shield HB."""
    human = df3c[(df3c["condition"] == "human") & (df3c["n_av"] == 0)].set_index(
        ["leader_index", "draw"]
    )
    out = []
    for name, n_av, ctrl, tau in orr.CONDITIONS:
        sub = df3c[(df3c["condition"] == name) & (df3c["n_av"] == n_av)].set_index(
            ["leader_index", "draw"]
        )
        entry: Dict[str, Any] = {
            "scenario": "3C_open_road_replay",
            "condition": name,
            "n_av": n_av,
            "tau_cloud_s": tau,
            "n_replays": int(len(sub)),
            "metrics": {},
            "paired_vs_human": {},
        }
        for m in (
            "shield_override_rate_per_car_min",
            "shield_override_rate_human_per_car_min",
            "shield_override_rate_av_per_car_min",
            "hard_brake_events",
            "hard_brake_events_shield",
            "hard_brake_events_non_shield",
            "hard_brake_events_human",
            "hard_brake_events_av",
            "min_gap_m",
            "collisions",
        ):
            vals = sub[m].dropna().to_numpy(dtype=float)
            entry["metrics"][m] = summarize_ci(vals) if len(vals) > 0 else {"mean": None, "ci95_half": None, "n": 0}
        if name != "human":
            common = sub.index.intersection(human.index)
            for m in ("hard_brake_events", "hard_brake_events_non_shield", "hard_brake_events_shield"):
                diff = (sub.loc[common, m] - human.loc[common, m]).dropna().to_numpy(dtype=float)
                entry["paired_vs_human"][m] = summarize_ci(diff)
        out.append(entry)
    return out


# ------------------------------------------------------------------ plotting
def plot_bottleneck_figure(summary: Dict[str, Any], out_path: Path) -> None:
    """Create 2x2 publication-quality figure for the 5 km open-road bottleneck test."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(13.5, 9.2), dpi=180)
    rates = ["low", "medium", "high"]
    rate_labels = ["Low (120 veh/h)", "Medium (300 veh/h)", "High (480 veh/h)"]
    x = np.arange(len(rates))

    series_spec = [
        ("human", 0, "All-Human (0% AV)", "#222222", "o", "-"),
        ("follower_stopper", 10, "FollowerStopper (10% AV)", "#1f77b4", "s", "-"),
        ("cloud_lookahead_tau0", 10, "Cloud Look-Ahead tau=0s (10%)", "#2ca02c", "^", "-"),
        ("cloud_lookahead_tau2", 10, "Cloud Look-Ahead tau=2s (10%)", "#ff7f0e", "D", "--"),
        ("resilient_cloud_tau2", 10, "Resilient Cloud tau=2s (10%)", "#d62728", "v", "-."),
    ]
    offsets = np.linspace(-0.22, 0.22, len(series_spec))

    panels = [
        (axes[0, 0], "throughput_veh_h", "Throughput Past Merge (veh/h)", "Fixed Detector at x = 3.5 km (Not density x speed)"),
        (axes[0, 1], "travel_time_s", "5 km Travel Time (s)", "Mean Main-Line Travel Time (x = 0 to 5 km)"),
        (axes[1, 0], "peak_upstream_drop_kmh", "Peak Upstream Wave Drop (p90 - p10, km/h)", "Stop-and-Go Wave Amplitude Upstream of 3 km Merge"),
        (axes[1, 1], "hard_brake_events", "Hard-Brake Events per Run (a < -2 m/s²)", "Total Hard Brakes (480 s Scored Window)"),
    ]

    for ax, metric, ylabel, title in panels:
        for idx, (cond, pct, label, color, marker, ls) in enumerate(series_spec):
            means, cis = [], []
            for r in rates:
                entry = next(
                    e for e in summary[r] if e["condition"] == cond and e["penetration_pct"] == pct
                )
                means.append(entry["metrics"][metric]["mean"])
                cis.append(entry["metrics"][metric]["ci95_half"])
            ax.errorbar(
                x + offsets[idx],
                means,
                yerr=cis,
                label=label,
                color=color,
                marker=marker,
                linestyle=ls,
                linewidth=1.8,
                markersize=6.0,
                capsize=3.5,
            )
        ax.set_xticks(x)
        ax.set_xticklabels(rate_labels, fontsize=9.5)
        ax.set_ylabel(ylabel, fontsize=9.5)
        ax.set_title(title, fontsize=10.5, fontweight="bold", pad=8)
        ax.grid(True, linestyle=":", alpha=0.5)

    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(
        handles,
        labels,
        loc="upper center",
        bbox_to_anchor=(0.5, 0.98),
        ncol=3,
        frameon=True,
        fontsize=9.0,
    )
    fig.suptitle(
        "Phase 5 Part 3C-EXT: 5 km Open-Road On-Ramp Bottleneck (Calibrated Drivers, 30 Paired Seeds, 95% CI)",
        fontsize=12.0,
        fontweight="bold",
        y=1.02,
    )
    fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.91])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def plot_shield_audit_figure(
    audit_3c: List[Dict[str, Any]],
    bottleneck_summary: Dict[str, Any],
    out_path: Path,
) -> None:
    """Create 2x2 figure showing Human vs AV shield override rates & total vs non-shield hard brakes."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(14.0, 9.2), dpi=180)

    # Panel A & B: Part 3C (0 AV + 2-AV conditions)
    c3_spec = [
        ("human", 0, "All-Human"),
        ("follower_stopper", 2, "FS (2 AV)"),
        ("cloud_lookahead_tau0", 2, "Cloud 0s (2 AV)"),
        ("cloud_lookahead_tau2", 2, "Cloud 2s (2 AV)"),
        ("resilient_cloud_tau2", 2, "Resilient (2 AV)"),
    ]
    x3 = np.arange(len(c3_spec))
    w = 0.34

    h_rates, a_rates, h_ci, a_ci = [], [], [], []
    tot_hb, ns_hb, tot_ci, ns_ci = [], [], [], []
    for cond, nav, _ in c3_spec:
        e = next(r for r in audit_3c if r["condition"] == cond and r["n_av"] == nav)
        h_rates.append(e["metrics"]["shield_override_rate_human_per_car_min"]["mean"])
        h_ci.append(e["metrics"]["shield_override_rate_human_per_car_min"]["ci95_half"])
        av_m = e["metrics"]["shield_override_rate_av_per_car_min"]["mean"]
        a_rates.append(0.0 if (av_m is None or np.isnan(av_m)) else av_m)
        av_c = e["metrics"]["shield_override_rate_av_per_car_min"]["ci95_half"]
        a_ci.append(0.0 if (av_c is None or np.isnan(av_c)) else av_c)
        tot_hb.append(e["metrics"]["hard_brake_events"]["mean"])
        tot_ci.append(e["metrics"]["hard_brake_events"]["ci95_half"])
        ns_hb.append(e["metrics"]["hard_brake_events_non_shield"]["mean"])
        ns_ci.append(e["metrics"]["hard_brake_events_non_shield"]["ci95_half"])

    ax = axes[0, 0]
    ax.bar(x3 - w / 2, h_rates, w, yerr=h_ci, capsize=3, label="Human cars", color="#4c78a8")
    ax.bar(x3 + w / 2, a_rates, w, yerr=a_ci, capsize=3, label="AV cars", color="#f58518")
    ax.set_xticks(x3)
    ax.set_xticklabels([s[2] for s in c3_spec], fontsize=8.8, rotation=12, ha="right")
    ax.set_ylabel("Shield Overrides / Car / Min", fontsize=9.5)
    ax.set_title("Part 3C (20-Car Replay): Shield Override Rate", fontsize=10.5, fontweight="bold")
    ax.legend(fontsize=8.5)
    ax.grid(True, axis="y", linestyle=":", alpha=0.5)

    ax = axes[0, 1]
    ax.bar(x3 - w / 2, tot_hb, w, yerr=tot_ci, capsize=3, label="Total hard brakes", color="#e45756")
    ax.bar(x3 + w / 2, ns_hb, w, yerr=ns_ci, capsize=3, label="Non-shield hard brakes", color="#72b7b2")
    ax.set_xticks(x3)
    ax.set_xticklabels([s[2] for s in c3_spec], fontsize=8.8, rotation=12, ha="right")
    ax.set_ylabel("Hard-Brake Events / Replay", fontsize=9.5)
    ax.set_title("Part 3C: Total vs Non-Shield Hard Brakes", fontsize=10.5, fontweight="bold")
    ax.legend(fontsize=8.5)
    ax.grid(True, axis="y", linestyle=":", alpha=0.5)

    # Panel C & D: Part 3C-EXT High Merge Rate (0% + 10% AV conditions)
    ce_spec = [
        ("human", 0, "All-Human"),
        ("follower_stopper", 10, "FS (10%)"),
        ("cloud_lookahead_tau0", 10, "Cloud 0s (10%)"),
        ("cloud_lookahead_tau2", 10, "Cloud 2s (10%)"),
        ("resilient_cloud_tau2", 10, "Resilient (10%)"),
    ]
    xe = np.arange(len(ce_spec))
    eh_r, ea_r, eh_c, ea_c = [], [], [], []
    etot, ens, etot_c, ens_c = [], [], [], []
    high_entries = bottleneck_summary["high"]
    for cond, pct, _ in ce_spec:
        e = next(r for r in high_entries if r["condition"] == cond and r["penetration_pct"] == pct)
        eh_r.append(e["metrics"]["shield_override_rate_human_per_car_min"]["mean"])
        eh_c.append(e["metrics"]["shield_override_rate_human_per_car_min"]["ci95_half"])
        av_m = e["metrics"]["shield_override_rate_av_per_car_min"]["mean"]
        ea_r.append(0.0 if (av_m is None or np.isnan(av_m)) else av_m)
        av_c = e["metrics"]["shield_override_rate_av_per_car_min"]["ci95_half"]
        ea_c.append(0.0 if (av_c is None or np.isnan(av_c)) else av_c)
        etot.append(e["metrics"]["hard_brake_events"]["mean"])
        etot_c.append(e["metrics"]["hard_brake_events"]["ci95_half"])
        ens.append(e["metrics"]["hard_brake_events_non_shield"]["mean"])
        ens_c.append(e["metrics"]["hard_brake_events_non_shield"]["ci95_half"])

    ax = axes[1, 0]
    ax.bar(xe - w / 2, eh_r, w, yerr=eh_c, capsize=3, label="Human cars", color="#4c78a8")
    ax.bar(xe + w / 2, ea_r, w, yerr=ea_c, capsize=3, label="AV cars", color="#f58518")
    ax.set_xticks(xe)
    ax.set_xticklabels([s[2] for s in ce_spec], fontsize=8.8, rotation=12, ha="right")
    ax.set_ylabel("Shield Overrides / Car / Min", fontsize=9.5)
    ax.set_title("Part 3C-EXT (High Bottleneck): Shield Override Rate", fontsize=10.5, fontweight="bold")
    ax.legend(fontsize=8.5)
    ax.grid(True, axis="y", linestyle=":", alpha=0.5)

    ax = axes[1, 1]
    ax.bar(xe - w / 2, etot, w, yerr=etot_c, capsize=3, label="Total hard brakes", color="#e45756")
    ax.bar(xe + w / 2, ens, w, yerr=ens_c, capsize=3, label="Non-shield hard brakes", color="#72b7b2")
    ax.set_xticks(xe)
    ax.set_xticklabels([s[2] for s in ce_spec], fontsize=8.8, rotation=12, ha="right")
    ax.set_ylabel("Hard-Brake Events / Run", fontsize=9.5)
    ax.set_title("Part 3C-EXT (High): Total vs Non-Shield Hard Brakes", fontsize=10.5, fontweight="bold")
    ax.legend(fontsize=8.5)
    ax.grid(True, axis="y", linestyle=":", alpha=0.5)

    fig.suptitle(
        "Safety-Shield Audit: Human vs AV Override Rates & Shield-Excluded Hard Brakes (95% CI)",
        fontsize=12.0,
        fontweight="bold",
        y=0.99,
    )
    fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.95])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


# ------------------------------------------------------------------ CLI main
def main() -> None:
    parser = argparse.ArgumentParser(description="Phase 5 Part 3C-EXT: Open-road bottleneck + shield audit")
    parser.add_argument("--workers", type=int, default=min(7, os.cpu_count() or 4))
    parser.add_argument("--seeds", type=int, default=len(SEEDS), help="Number of paired seeds (default 30)")
    parser.add_argument("--skip-3c-audit", action="store_true", help="Skip 3C replay shield audit")
    parser.add_argument("--from-csv", action="store_true", help="Reuse existing open_road_bottleneck.csv instead of re-simulating")
    args = parser.parse_args()

    t0 = time.perf_counter()
    seeds = tuple(range(42, 42 + args.seeds))
    jobs = [
        (rate_label, ramp_q, ci, seed)
        for rate_label, ramp_q in MERGE_RATES
        for ci in range(len(CONDITIONS))
        for seed in seeds
    ]
    if args.from_csv and RESULTS_CSV.exists():
        df = pd.read_csv(RESULTS_CSV)
        print(f"[3C-EXT] Loaded {len(df)} rows from {RESULTS_CSV} (total collisions={int(df['collisions'].sum())}).")
    else:
        print(f"[3C-EXT] Running {len(jobs)} bottleneck simulations across {args.workers} workers...")
        with ProcessPoolExecutor(max_workers=args.workers, initializer=_init_bottleneck_worker) as pool:
            rows = list(pool.map(_run_bottleneck_job, jobs, chunksize=4))
        df = pd.DataFrame(rows)
        RESULTS_CSV.parent.mkdir(parents=True, exist_ok=True)
        df.to_csv(RESULTS_CSV, index=False)
        t_bn = time.perf_counter() - t0
        print(f"[3C-EXT] Bottleneck sweep finished in {t_bn:.1f} s ({len(df)} runs, total collisions={int(df['collisions'].sum())}).")

    summary = summarize_bottleneck(df)

    # Run 3C safety-shield audit
    audit_3c_summary: List[Dict[str, Any]] = []
    shield_csv_rows: List[Dict[str, Any]] = []
    if not args.skip_3c_audit:
        t1 = time.perf_counter()
        leaders, _ = orr.load_selected_leaders()
        jobs_3c = [
            (li, draw, ci)
            for li in range(len(leaders))
            for draw in range(orr.N_SEEDS)
            for ci in range(len(orr.CONDITIONS))
        ]
        print(f"[Shield Audit] Running {len(jobs_3c)} Part 3C replays across {args.workers} workers...")
        with ProcessPoolExecutor(
            max_workers=args.workers, initializer=_init_3c_worker, initargs=(leaders,)
        ) as pool:
            rows_3c = list(pool.map(_run_3c_shield_job, jobs_3c, chunksize=8))
        df3c = pd.DataFrame(rows_3c)
        audit_3c_summary = summarize_3c_shield_audit(df3c)
        print(f"[Shield Audit] Part 3C audit finished in {time.perf_counter() - t1:.1f} s.")

        for entry in audit_3c_summary:
            m = entry["metrics"]
            p = entry["paired_vs_human"]
            shield_csv_rows.append(
                {
                    "scenario": "3C_open_road_replay",
                    "merge_rate": "n/a",
                    "condition": entry["condition"],
                    "av_level": f"{entry['n_av']} AV",
                    "override_rate_all_per_car_min": m["shield_override_rate_per_car_min"]["mean"],
                    "override_rate_human_per_car_min": m["shield_override_rate_human_per_car_min"]["mean"],
                    "override_rate_av_per_car_min": m["shield_override_rate_av_per_car_min"]["mean"],
                    "hard_brakes_total": m["hard_brake_events"]["mean"],
                    "hard_brakes_shield": m["hard_brake_events_shield"]["mean"],
                    "hard_brakes_non_shield": m["hard_brake_events_non_shield"]["mean"],
                    "delta_total_hb_vs_human": p["hard_brake_events"]["mean"] if p else 0.0,
                    "delta_total_hb_ci95": p["hard_brake_events"]["ci95_half"] if p else 0.0,
                    "delta_non_shield_hb_vs_human": p["hard_brake_events_non_shield"]["mean"] if p else 0.0,
                    "delta_non_shield_hb_ci95": p["hard_brake_events_non_shield"]["ci95_half"] if p else 0.0,
                }
            )

    # Append 3C-EXT rows to shield audit CSV & JSON
    audit_3cext_summary: Dict[str, Any] = {}
    for rate_label, _ in MERGE_RATES:
        audit_3cext_summary[rate_label] = []
        for entry in summary[rate_label]:
            m = entry["metrics"]
            p = entry["paired_vs_human"]
            rec = {
                "scenario": f"3C_EXT_bottleneck_{rate_label}",
                "merge_rate": rate_label,
                "condition": entry["condition"],
                "av_level": f"{entry['penetration_pct']}% AV",
                "override_rate_all_per_car_min": m["shield_override_rate_per_car_min"]["mean"],
                "override_rate_human_per_car_min": m["shield_override_rate_human_per_car_min"]["mean"],
                "override_rate_av_per_car_min": m["shield_override_rate_av_per_car_min"]["mean"],
                "hard_brakes_total": m["hard_brake_events"]["mean"],
                "hard_brakes_shield": m["hard_brake_events_shield"]["mean"],
                "hard_brakes_non_shield": m["hard_brake_events_non_shield"]["mean"],
                "delta_total_hb_vs_human": p["hard_brake_events"]["mean"] if p else 0.0,
                "delta_total_hb_ci95": p["hard_brake_events"]["ci95_half"] if p else 0.0,
                "delta_non_shield_hb_vs_human": p["hard_brake_events_non_shield"]["mean"] if p else 0.0,
                "delta_non_shield_hb_ci95": p["hard_brake_events_non_shield"]["ci95_half"] if p else 0.0,
            }
            shield_csv_rows.append(rec)
            audit_3cext_summary[rate_label].append(
                {
                    "condition": entry["condition"],
                    "penetration_pct": entry["penetration_pct"],
                    "tau_cloud_s": entry["tau_cloud_s"],
                    "shield_override_rate_per_car_min": m["shield_override_rate_per_car_min"],
                    "shield_override_rate_human_per_car_min": m["shield_override_rate_human_per_car_min"],
                    "shield_override_rate_av_per_car_min": m["shield_override_rate_av_per_car_min"],
                    "hard_brake_events": m["hard_brake_events"],
                    "hard_brake_events_shield": m["hard_brake_events_shield"],
                    "hard_brake_events_non_shield": m["hard_brake_events_non_shield"],
                    "paired_vs_human": {
                        k: p[k]
                        for k in ("hard_brake_events", "hard_brake_events_non_shield")
                        if p and k in p
                    },
                }
            )

    payload = {
        "schema_version": 1,
        "experiment": "phase5_part3c_ext_open_road_bottleneck",
        "config": {
            "road_length_m": ROAD_LENGTH_M,
            "exit_buffer_m": EXIT_BUFFER_M,
            "merge_x_m": MERGE_X_M,
            "detector_x_m": DETECTOR_X_M,
            "total_s": TOTAL_S,
            "warmup_s": WARMUP_S,
            "scored_s": SCORED_S,
            "dt_s": DT_S,
            "mainline_inflow_veh_h": MAINLINE_INFLOW_VEH_H,
            "merge_rates_veh_h": {k: v for k, v in MERGE_RATES},
            "n_seeds": len(seeds),
            "seeds": list(seeds),
        },
        "total_runs": int(len(df)),
        "total_collisions": int(df["collisions"].sum()),
        "runtime_s": round(time.perf_counter() - t0, 2),
        "by_merge_rate": summary,
        "safety_shield_audit_3c": audit_3c_summary,
    }
    with open(RESULTS_JSON, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)

    shield_payload = {
        "schema_version": 1,
        "audit": "safety_shield_audit_3c_and_3c_ext",
        "definition": {
            "shield_override": "step where apply_safety_shield reduces acceleration below min(a_raw, A_MAX_PHYS) - 1e-9",
            "override_rate_units": "shield override steps per car per minute in scored window",
            "hard_brake_events": "onset events where final a < -2.0 m/s^2",
            "hard_brake_events_shield": "hard-brake onset events where safety shield overrode the controller on that step",
            "hard_brake_events_non_shield": "hard_brake_events - hard_brake_events_shield (controller/IDM-only hard brakes)",
        },
        "part_3c_open_road_replay": audit_3c_summary,
        "part_3c_ext_open_road_bottleneck": audit_3cext_summary,
    }
    with open(SHIELD_JSON, "w", encoding="utf-8") as f:
        json.dump(shield_payload, f, indent=2)
    pd.DataFrame(shield_csv_rows).to_csv(SHIELD_CSV, index=False)

    # Generate figures
    plot_bottleneck_figure(summary, FIG_BOTTLENECK)
    if audit_3c_summary:
        plot_shield_audit_figure(audit_3c_summary, summary, FIG_SHIELD)

    print(f"[3C-EXT] Wrote {RESULTS_JSON}, {RESULTS_CSV}, {SHIELD_JSON}, {SHIELD_CSV}")
    print(f"[3C-EXT] Wrote figures {FIG_BOTTLENECK}, {FIG_SHIELD}")


if __name__ == "__main__":
    main()
