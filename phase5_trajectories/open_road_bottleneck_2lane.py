"""2-lane open-road on-ramp bottleneck simulator with MOBIL lane changes.

Extends Phase 5's 5 km straight single-lane bottleneck to 2 lanes:
  * Lane 0 (right lane): receives calibrated human on-ramp merges at x = 3,000 m.
  * Lane 1 (left lane): adjacent main-line lane; human drivers change lanes
    naturally via MOBIL (phase4_multilane.mobil) while AVs stay in their lane.
  * Same calibrated US-101 driver bank (results/phase5/idm_calibrated.json),
    same shared safety shield (apply_safety_shield), same 600 s run with 120 s
    warm-up, and fixed downstream detector at x = 3,500 m across both lanes.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

from phase2_sim.controllers import (
    ControllerConfig,
    cloud_lookahead_accel,
    follower_stopper_accel,
)
from phase2_sim.highway_env import (
    MPS_TO_KMH,
    DriverParams,
    apply_safety_shield,
    idm_accel,
    load_calibrated_driver_bank,
)
from phase3_resilient.controllers import AVObservation, ResilientCloudController, ResilientConfig
from phase4_multilane.mobil import MobilParams, mobil_wants_change
from phase5_trajectories.open_road_bottleneck import (
    A_EMERGENCY_MIN,
    A_MAX_PHYS,
    CAR_LENGTH_M,
    DETECTOR_X_M,
    DT_S,
    EXIT_BUFFER_M,
    HARD_BRAKE_THRESHOLD,
    HUMAN_NOISE_STD,
    IDM_DELTA,
    MERGE_X_M,
    ROAD_LENGTH_M,
    TOTAL_S,
    U_EMA_TAU_S,
    UPSTREAM_ZONES,
    WARMUP_S,
    equilibrium_inflow_speed,
    is_av_mainline_slot,
)


@dataclass(frozen=True)
class Bottleneck2LaneConfig:
    road_length_m: float = ROAD_LENGTH_M
    exit_buffer_m: float = EXIT_BUFFER_M
    merge_x_m: float = MERGE_X_M
    detector_x_m: float = DETECTOR_X_M
    total_s: float = TOTAL_S
    warmup_s: float = WARMUP_S
    dt_s: float = DT_S
    mainline_inflow_per_lane_veh_h: float = 1650.0
    ramp_inflow_veh_h: float = 480.0
    human_noise_std: float = HUMAN_NOISE_STD
    mobil_politeness: float = 0.30
    mobil_b_safe: float = 3.0
    mobil_threshold: float = 0.15
    mobil_check_steps: int = 5
    lane_change_cooldown_s: float = 3.0


@dataclass
class Bottleneck2LaneResult:
    condition: str
    penetration: float
    controller: str
    tau_cloud_s: Optional[float]
    seed: int
    metrics: Dict[str, float]
    upstream_samples: Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]] = None


def _idm_scalar(
    v: float, gap: float, v_lead: float, v0: float, T: float, s0: float, amax: float, b: float
) -> float:
    g = max(gap, 0.25)
    s_star = s0 + max(0.0, v * T + v * (v - v_lead) / (2.0 * np.sqrt(amax * b)))
    return float(amax * (1.0 - (v / max(v0, 1.0)) ** IDM_DELTA - (s_star / g) ** 2))


def simulate_bottleneck_2lane(
    cfg: Bottleneck2LaneConfig,
    seed: int,
    condition: str = "human",
    penetration: float = 0.0,
    controller: str = "human",
    tau_cloud_s: Optional[float] = None,
    bank: Optional[np.ndarray] = None,
    ctrl_cfg: Optional[ControllerConfig] = None,
    resilient_cfg: Optional[ResilientConfig] = None,
    record_upstream_grid: bool = False,
    cloud_drop_rate: float = 0.0,
) -> Bottleneck2LaneResult:
    """Run one 5 km 2-lane MOBIL open-road bottleneck simulation with paired RNG."""
    if bank is None:
        bank = load_calibrated_driver_bank()
    if ctrl_cfg is None:
        ctrl_cfg = ControllerConfig()

    dt = cfg.dt_s
    n_steps = int(round(cfg.total_s / dt))
    warmup_steps = int(round(cfg.warmup_s / dt))
    scored_s = cfg.total_s - cfg.warmup_s
    exit_x = cfg.road_length_m + cfg.exit_buffer_m
    mobil_params = MobilParams(
        politeness=cfg.mobil_politeness,
        b_safe=cfg.mobil_b_safe,
        threshold=cfg.mobil_threshold,
    )

    rng_main = np.random.default_rng(seed * 1000 + 11)
    rng_ramp = np.random.default_rng(seed * 1000 + 12)
    rng_noise = np.random.default_rng(seed * 1000 + 13)

    v_in = equilibrium_inflow_speed(cfg.mainline_inflow_per_lane_veh_h, bank)
    spacing = max(12.0, v_in * 3600.0 / cfg.mainline_inflow_per_lane_veh_h)
    init_x_one = np.arange(0.5 * spacing, exit_x, spacing)
    n0_lane = len(init_x_one)

    total_main_est = int(2 * cfg.mainline_inflow_per_lane_veh_h * cfg.total_s / 3600.0) + 2 * n0_lane + 200
    total_ramp_est = int(cfg.ramp_inflow_veh_h * cfg.total_s / 3600.0) + 150
    main_bank_rows = bank[rng_main.integers(0, len(bank), size=total_main_est)]
    ramp_bank_rows = bank[rng_ramp.integers(0, len(bank), size=total_ramp_est)]
    noise_table = rng_noise.normal(0.0, cfg.human_noise_std, size=(total_main_est + total_ramp_est, n_steps)).astype(
        np.float32
    )

    # Pre-populate both lanes identically at equilibrium spacing
    x_list, lane_list, vid_list, av_list = [], [], [], []
    row_list = []
    next_main_idx = 0
    for ln in (0, 1):
        for k in range(n0_lane):
            # Downstream-most car gets lowest index, matching 1-lane convention
            xk = float(init_x_one[n0_lane - 1 - k])
            x_list.append(xk)
            lane_list.append(ln)
            vid_list.append(next_main_idx)
            av_list.append((controller != "human") and is_av_mainline_slot(next_main_idx, penetration))
            row_list.append(main_bank_rows[next_main_idx])
            next_main_idx += 1

    x = np.array(x_list, dtype=float)
    lane = np.array(lane_list, dtype=np.int8)
    v = np.full(len(x), v_in, dtype=float)
    rows_arr = np.array(row_list, dtype=float)
    v0 = rows_arr[:, 0].copy()
    T = rows_arr[:, 1].copy()
    s0 = rows_arr[:, 2].copy()
    amax = rows_arr[:, 3].copy()
    b = rows_arr[:, 4].copy()
    vid = np.array(vid_list, dtype=np.int64)
    is_av = np.array(av_list, dtype=bool)
    u_ema = np.full(len(x), v_in, dtype=float)
    t_enter = np.full(len(x), -1.0, dtype=float)
    was_hard = np.zeros(len(x), dtype=bool)
    lc_cooldown = np.zeros(len(x), dtype=float)

    next_ramp_idx = 0
    dt_main_lane = 3600.0 / cfg.mainline_inflow_per_lane_veh_h
    next_main_t = [dt_main_lane * 0.5, dt_main_lane]  # staggered by half-headway across lanes
    main_queue = [0, 0]

    dt_ramp = 3600.0 / cfg.ramp_inflow_veh_h if cfg.ramp_inflow_veh_h > 0.0 else 1e12
    next_ramp_t = dt_ramp
    ramp_queue = 0

    ema_alpha = dt / max(U_EMA_TAU_S, dt)
    delay_steps = int(round((0.0 if tau_cloud_s is None else float(tau_cloud_s)) / dt))
    hist_buf: deque[Tuple[np.ndarray, np.ndarray, np.ndarray]] = deque(maxlen=delay_steps + 1)
    hist_buf.append((x.copy(), v.copy(), lane.copy()))

    if controller == "resilient_cloud":
        r_cfg = (
            resilient_cfg
            if resilient_cfg is not None
            else ResilientConfig(
                alert_duration_s=10.0,
                merge_ignore_x_m=cfg.merge_x_m,
                merge_ignore_half_width_m=100.0,
            )
        )
        resilient = ResilientCloudController(r_cfg)
    else:
        resilient = None

    if not (0.0 <= cloud_drop_rate < 1.0):
        raise ValueError(f"cloud_drop_rate must be in [0, 1), got {cloud_drop_rate}")
    rng_drop = np.random.default_rng(seed * 1000 + 14) if cloud_drop_rate > 0.0 else None
    last_cloud_vdown: Dict[int, float] = {}
    cloud_dropped_this_tick: Dict[int, bool] = {}
    cloud_update_ticks = 0
    cloud_update_drops = 0

    # Scored accumulators
    det_crossings = 0
    det_crossings_lane = [0, 0]
    travel_times: List[float] = []
    collisions = 0
    min_gap = float("inf")
    hard_brakes = 0
    hard_brakes_shield = 0
    hard_brakes_non_shield = 0
    lane_changes_scored = 0
    natural_cutins_ahead_of_av = 0
    ramp_merged_scored = 0
    cloud_checks = 0
    cloud_hits = 0

    corridor_speed_samples: List[np.ndarray] = []
    zone_speed_samples: Dict[str, List[np.ndarray]] = {z[0]: [] for z in UPSTREAM_ZONES}
    upstream_all_samples: List[np.ndarray] = []
    up_grid_t: List[np.ndarray] = []
    up_grid_x: List[np.ndarray] = []
    up_grid_v: List[np.ndarray] = []

    for step in range(n_steps):
        t = step * dt
        scored = step >= warmup_steps
        lc_cooldown = np.maximum(0.0, lc_cooldown - dt)

        # 1. Main-line arrivals for each lane
        for ln in (0, 1):
            while t >= next_main_t[ln] - 1e-9:
                main_queue[ln] += 1
                next_main_t[ln] += dt_main_lane
            if main_queue[ln] > 0 and next_main_idx < total_main_est:
                in_ln = np.flatnonzero(lane == ln)
                if len(in_ln) == 0:
                    entry_ok = True
                    v_ent = v_in
                else:
                    min_i = in_ln[int(np.argmin(x[in_ln]))]
                    entry_ok = (x[min_i] - CAR_LENGTH_M) >= max(6.0, 0.35 * v_in)
                    v_ent = min(v_in, float(v[min_i]))
                if entry_ok:
                    row = main_bank_rows[next_main_idx]
                    av_flag = (controller != "human") and is_av_mainline_slot(next_main_idx, penetration)
                    x = np.append(x, 0.0)
                    lane = np.append(lane, np.int8(ln))
                    v = np.append(v, v_ent)
                    v0 = np.append(v0, row[0])
                    T = np.append(T, row[1])
                    s0 = np.append(s0, row[2])
                    amax = np.append(amax, row[3])
                    b = np.append(b, row[4])
                    vid = np.append(vid, next_main_idx)
                    is_av = np.append(is_av, av_flag)
                    u_ema = np.append(u_ema, v_ent)
                    t_enter = np.append(t_enter, t)
                    was_hard = np.append(was_hard, False)
                    lc_cooldown = np.append(lc_cooldown, 0.0)
                    next_main_idx += 1
                    main_queue[ln] -= 1

        # 2. On-ramp arrival into Lane 0 (right lane) at x = merge_x_m
        while t >= next_ramp_t - 1e-9:
            ramp_queue += 1
            next_ramp_t += dt_ramp
        if ramp_queue > 0 and next_ramp_idx < total_ramp_est:
            l0_idx = np.flatnonzero(lane == 0)
            l0_ord = l0_idx[np.argsort(x[l0_idx])]
            l0_x = x[l0_ord]
            pos = int(np.searchsorted(l0_x, cfg.merge_x_m, side="left"))
            g_front = (l0_x[pos] - CAR_LENGTH_M - cfg.merge_x_m) if pos < len(l0_x) else 1e6
            v_lead_m = float(v[l0_ord[pos]]) if pos < len(l0_x) else v_in
            g_rear = (cfg.merge_x_m - CAR_LENGTH_M - l0_x[pos - 1]) if pos > 0 else 1e6
            v_lag_m = float(v[l0_ord[pos - 1]]) if pos > 0 else v_in

            v_merge = min(v_lead_m, 0.85 * v_lag_m, 18.0)
            v_merge = max(min(v_lead_m, 2.0), v_merge)
            req_front = max(5.0, 0.35 * v_merge)
            req_rear = max(5.0, 0.35 * v_lag_m)
            if g_front >= req_front and g_rear >= req_rear:
                row = ramp_bank_rows[next_ramp_idx]
                ramp_vid = total_main_est + next_ramp_idx
                x = np.append(x, cfg.merge_x_m)
                lane = np.append(lane, np.int8(0))
                v = np.append(v, v_merge)
                v0 = np.append(v0, row[0])
                T = np.append(T, row[1])
                s0 = np.append(s0, row[2])
                amax = np.append(amax, row[3])
                b = np.append(b, row[4])
                vid = np.append(vid, ramp_vid)
                is_av = np.append(is_av, False)
                u_ema = np.append(u_ema, v_merge)
                t_enter = np.append(t_enter, -1.0)
                was_hard = np.append(was_hard, False)
                lc_cooldown = np.append(lc_cooldown, cfg.lane_change_cooldown_s)
                next_ramp_idx += 1
                ramp_queue -= 1
                if scored:
                    ramp_merged_scored += 1

        # 3. MOBIL lane changes for human drivers (every mobil_check_steps)
        if step % cfg.mobil_check_steps == 0 and len(x) > 2:
            # Build sorted index arrays per lane
            ord_by_lane = []
            x_by_lane = []
            for ln in (0, 1):
                idx_ln = np.flatnonzero(lane == ln)
                ord_ln = idx_ln[np.argsort(x[idx_ln])]
                ord_by_lane.append(ord_ln)
                x_by_lane.append(x[ord_ln])

            # Evaluate candidates (humans inside [200, road_length - 100] with cooldown == 0)
            candidates = np.flatnonzero(
                (~is_av) & (lc_cooldown <= 0.0) & (x >= 200.0) & (x <= cfg.road_length_m - 100.0)
            )
            # Process in deterministic order (downstream to upstream)
            if len(candidates) > 0:
                candidates = candidates[np.argsort(-x[candidates])]
                changed_any = False
                for i in candidates:
                    cur_ln = int(lane[i])
                    tgt_ln = 1 - cur_ln
                    if changed_any:
                        # Refresh lane orderings only if a change occurred
                        for ln in (0, 1):
                            idx_ln = np.flatnonzero(lane == ln)
                            ord_ln = idx_ln[np.argsort(x[idx_ln])]
                            ord_by_lane[ln] = ord_ln
                            x_by_lane[ln] = x[ord_ln]
                        changed_any = False

                    xi = float(x[i])
                    vi = float(v[i])

                    # Current lane neighbors
                    cur_ord = ord_by_lane[cur_ln]
                    cur_x = x_by_lane[cur_ln]
                    p_cur = int(np.searchsorted(cur_x, xi, side="left"))
                    if p_cur >= len(cur_ord) or cur_ord[p_cur] != i:
                        matches = np.flatnonzero(cur_ord == i)
                        if len(matches) == 0:
                            continue
                        p_cur = int(matches[0])
                    lead_cur = int(cur_ord[p_cur + 1]) if (p_cur + 1) < len(cur_ord) else -1
                    foll_cur = int(cur_ord[p_cur - 1]) if p_cur > 0 else -1

                    # Target lane neighbors
                    tgt_ord = ord_by_lane[tgt_ln]
                    tgt_x = x_by_lane[tgt_ln]
                    p_tgt = int(np.searchsorted(tgt_x, xi, side="left"))
                    lead_tgt = int(tgt_ord[p_tgt]) if p_tgt < len(tgt_ord) else -1
                    foll_tgt = int(tgt_ord[p_tgt - 1]) if p_tgt > 0 else -1

                    g_front_new = (float(x[lead_tgt]) - CAR_LENGTH_M - xi) if lead_tgt >= 0 else 1e6
                    g_rear_new = (xi - CAR_LENGTH_M - float(x[foll_tgt])) if foll_tgt >= 0 else 1e6
                    v_foll_new = float(v[foll_tgt]) if foll_tgt >= 0 else 0.0
                    if g_front_new < max(4.5, 0.35 * vi) or g_rear_new < max(4.5, 0.35 * v_foll_new):
                        continue

                    g_front_cur = (float(x[lead_cur]) - CAR_LENGTH_M - xi) if lead_cur >= 0 else 1e6
                    v_lead_cur = float(v[lead_cur]) if lead_cur >= 0 else float(v0[i])
                    v_lead_new = float(v[lead_tgt]) if lead_tgt >= 0 else float(v0[i])

                    a_self_now = _idm_scalar(vi, g_front_cur, v_lead_cur, float(v0[i]), float(T[i]), float(s0[i]), float(amax[i]), float(b[i]))
                    a_self_new = _idm_scalar(vi, g_front_new, v_lead_new, float(v0[i]), float(T[i]), float(s0[i]), float(amax[i]), float(b[i]))

                    if foll_tgt >= 0:
                        vf = float(v[foll_tgt])
                        g_nf_now = (float(x[lead_tgt]) - CAR_LENGTH_M - float(x[foll_tgt])) if lead_tgt >= 0 else 1e6
                        vl_nf_now = float(v[lead_tgt]) if lead_tgt >= 0 else float(v0[foll_tgt])
                        a_nf_now = _idm_scalar(vf, g_nf_now, vl_nf_now, float(v0[foll_tgt]), float(T[foll_tgt]), float(s0[foll_tgt]), float(amax[foll_tgt]), float(b[foll_tgt]))
                        a_nf_after = _idm_scalar(vf, g_rear_new, vi, float(v0[foll_tgt]), float(T[foll_tgt]), float(s0[foll_tgt]), float(amax[foll_tgt]), float(b[foll_tgt]))
                    else:
                        a_nf_now = 0.0
                        a_nf_after = 0.0

                    if foll_cur >= 0:
                        vo = float(v[foll_cur])
                        g_of_now = xi - CAR_LENGTH_M - float(x[foll_cur])
                        g_of_after = (float(x[lead_cur]) - CAR_LENGTH_M - float(x[foll_cur])) if lead_cur >= 0 else 1e6
                        vl_of_after = float(v[lead_cur]) if lead_cur >= 0 else float(v0[foll_cur])
                        a_of_now = _idm_scalar(vo, g_of_now, vi, float(v0[foll_cur]), float(T[foll_cur]), float(s0[foll_cur]), float(amax[foll_cur]), float(b[foll_cur]))
                        a_of_after = _idm_scalar(vo, g_of_after, vl_of_after, float(v0[foll_cur]), float(T[foll_cur]), float(s0[foll_cur]), float(amax[foll_cur]), float(b[foll_cur]))
                    else:
                        a_of_now = 0.0
                        a_of_after = 0.0

                    if mobil_wants_change(a_self_now, a_self_new, a_nf_now, a_nf_after, a_of_now, a_of_after, mobil_params):
                        lane[i] = np.int8(tgt_ln)
                        lc_cooldown[i] = cfg.lane_change_cooldown_s
                        changed_any = True
                        if scored:
                            lane_changes_scored += 1
                            if foll_tgt >= 0 and bool(is_av[foll_tgt]):
                                natural_cutins_ahead_of_av += 1

        n = len(x)
        if n == 0:
            continue

        # 4. Compute per-lane front gaps, leaders, and leader metadata
        gap = np.full(n, 1e6, dtype=float)
        v_lead = v0.copy()
        leader_x_arr = np.full(n, 1e6, dtype=float)
        leader_is_ramp_arr = np.zeros(n, dtype=bool)
        for ln in (0, 1):
            idx_ln = np.flatnonzero(lane == ln)
            if len(idx_ln) > 1:
                ord_ln = idx_ln[np.argsort(x[idx_ln])]
                foll = ord_ln[:-1]
                lead = ord_ln[1:]
                gap[foll] = x[lead] - x[foll] - CAR_LENGTH_M
                v_lead[foll] = v[lead]
                leader_x_arr[foll] = x[lead]
                leader_is_ramp_arr[foll] = vid[lead] >= total_main_est

        in_corridor = (x >= 0.0) & (x <= cfg.road_length_m)
        if scored:
            scored_gaps = gap[in_corridor & (gap < 1e5)]
            if len(scored_gaps) > 0:
                g_min = float(np.min(scored_gaps))
                if g_min < min_gap:
                    min_gap = g_min
                if g_min <= 0.0:
                    collisions += int(np.sum(scored_gaps <= 0.0))

        # 5. Update local target speed EMA
        u_ema = (1.0 - ema_alpha) * u_ema + ema_alpha * np.minimum(v_lead, v0)

        # 6. Compute longitudinal accelerations
        a = idm_accel(v, np.maximum(gap, 0.1), v_lead, DriverParams(v0=v0, T=T, s0=s0, a_max=amax, b=b, delta=IDM_DELTA))
        hu_idx = np.flatnonzero(~is_av)
        if len(hu_idx) > 0:
            a[hu_idx] += noise_table[vid[hu_idx], step]

        av_idx = np.flatnonzero(is_av)
        if len(av_idx) > 0:
            if controller == "follower_stopper":
                a[av_idx] = follower_stopper_accel(v[av_idx], gap[av_idx], v_lead[av_idx], u_ema[av_idx], ctrl_cfg)
            elif controller in ("cloud_lookahead", "resilient_cloud"):
                x_del, v_del, lane_del = hist_buf[0]
                v_down = np.empty(len(av_idx), dtype=float)
                lo_m = ctrl_cfg.cloud_lookahead_min_m
                hi_m = ctrl_cfg.cloud_lookahead_max_m
                is_broadcast_tick = (step % 10 == 0)
                for k, ai in enumerate(av_idx):
                    dx = x_del - x[ai]
                    m_same = (lane_del == lane[ai]) & (dx >= lo_m) & (dx <= hi_m)
                    if scored and in_corridor[ai]:
                        cloud_checks += 1
                    if np.any(m_same):
                        fresh_v = float(np.mean(v_del[m_same]))
                        if scored and in_corridor[ai]:
                            cloud_hits += 1
                    else:
                        fresh_v = float(u_ema[ai])

                    if rng_drop is not None:
                        av_id = int(vid[ai])
                        if is_broadcast_tick or av_id not in cloud_dropped_this_tick:
                            dropped = bool(rng_drop.random() < cloud_drop_rate)
                            cloud_dropped_this_tick[av_id] = dropped
                            if scored and in_corridor[ai]:
                                cloud_update_ticks += 1
                                if dropped:
                                    cloud_update_drops += 1
                            if not dropped:
                                last_cloud_vdown[av_id] = fresh_v
                        if cloud_dropped_this_tick[av_id]:
                            v_down[k] = last_cloud_vdown.get(av_id, float(u_ema[ai]))
                        else:
                            v_down[k] = fresh_v
                            last_cloud_vdown[av_id] = fresh_v
                    else:
                        v_down[k] = fresh_v
                if controller == "cloud_lookahead":
                    a[av_idx] = cloud_lookahead_accel(
                        v[av_idx], gap[av_idx], v_lead[av_idx], u_ema[av_idx], v_down, ctrl_cfg
                    )
                else:
                    assert resilient is not None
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
                        leader_x=leader_x_arr[av_idx],
                        leader_is_ramp=leader_is_ramp_arr[av_idx],
                    )
                    a[av_idx] = resilient(obs)
            else:
                raise ValueError(f"Unknown controller {controller!r}")

        # 7. Shared safety shield
        a_raw = a
        a = apply_safety_shield(a, v, gap, v_lead, dt, A_EMERGENCY_MIN, A_MAX_PHYS)
        if scored:
            shield_override = a < np.minimum(a_raw, A_MAX_PHYS) - 1e-9
            is_hb = (a < HARD_BRAKE_THRESHOLD) & in_corridor
            hb_onset = is_hb & (~was_hard)
            hard_brakes += int(np.sum(hb_onset))
            hard_brakes_shield += int(np.sum(hb_onset & shield_override))
            hard_brakes_non_shield += int(np.sum(hb_onset & (~shield_override)))
            was_hard = is_hb
        else:
            was_hard = (a < HARD_BRAKE_THRESHOLD) & in_corridor

        # 8. Integrate
        v_next = np.maximum(0.0, v + a * dt)
        x_next = x + 0.5 * (v + v_next) * dt

        if scored:
            crossed_det = (x < cfg.detector_x_m) & (x_next >= cfg.detector_x_m)
            det_crossings += int(np.sum(crossed_det))
            det_crossings_lane[0] += int(np.sum(crossed_det & (lane == 0)))
            det_crossings_lane[1] += int(np.sum(crossed_det & (lane == 1)))

            crossed_end = (x < cfg.road_length_m) & (x_next >= cfg.road_length_m) & (t_enter >= 0.0)
            if np.any(crossed_end):
                frac = (cfg.road_length_m - x[crossed_end]) / np.maximum(
                    x_next[crossed_end] - x[crossed_end], 1e-9
                )
                travel_times.extend((t + frac * dt - t_enter[crossed_end]).tolist())

            if step % 10 == 0:
                in_c_next = (x_next >= 0.0) & (x_next <= cfg.road_length_m)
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
                if record_upstream_grid:
                    ug_mask = (x_next >= 0.0) & (x_next <= cfg.merge_x_m)
                    if np.any(ug_mask):
                        up_grid_t.append(np.full(int(np.sum(ug_mask)), t, dtype=np.float32))
                        up_grid_x.append(x_next[ug_mask].astype(np.float32))
                        up_grid_v.append(v_next[ug_mask].astype(np.float32))

        keep = x_next < exit_x
        x = x_next[keep]
        lane = lane[keep]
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
        lc_cooldown = lc_cooldown[keep]

        hist_buf.append((x.copy(), v.copy(), lane.copy()))

    throughput_veh_h = det_crossings / (scored_s / 3600.0)
    all_v = np.concatenate(corridor_speed_samples) if corridor_speed_samples else np.array([0.0])
    zone_drops = []
    for zname, _, _ in UPSTREAM_ZONES:
        zv = np.concatenate(zone_speed_samples[zname]) if zone_speed_samples[zname] else np.array([0.0])
        zone_drops.append(float(np.percentile(zv, 90) - np.percentile(zv, 10)))

    metrics: Dict[str, float] = {
        "throughput_veh_h": float(throughput_veh_h),
        "throughput_per_lane_veh_h": float(throughput_veh_h / 2.0),
        "throughput_lane0_veh_h": float(det_crossings_lane[0] / (scored_s / 3600.0)),
        "throughput_lane1_veh_h": float(det_crossings_lane[1] / (scored_s / 3600.0)),
        "travel_time_s": float(np.mean(travel_times)) if travel_times else float("nan"),
        "mean_speed_kmh": float(np.mean(all_v)),
        "speed_std_kmh": float(np.std(all_v)),
        "peak_upstream_drop_kmh": float(max(zone_drops)) if zone_drops else 0.0,
        "hard_brake_events": float(hard_brakes),
        "hard_brake_events_shield": float(hard_brakes_shield),
        "hard_brake_events_non_shield": float(hard_brakes_non_shield),
        "lane_changes": float(lane_changes_scored),
        "natural_cutins_ahead_of_av": float(natural_cutins_ahead_of_av),
        "ramp_merged_scored": float(ramp_merged_scored),
        "collisions": float(collisions),
        "min_gap_m": float(min_gap),
        "cloud_window_hit_fraction": float(cloud_hits / cloud_checks) if cloud_checks > 0 else float("nan"),
        "cloud_updates_dropped_fraction": (
            float(cloud_update_drops / cloud_update_ticks)
            if cloud_update_ticks > 0
            else (0.0 if cloud_drop_rate == 0.0 else float("nan"))
        ),
        "resilient_cutin_detections": float(resilient.cutin_detections) if resilient is not None else 0.0,
        "resilient_ignored_merge_events": float(resilient.ignored_merge_events) if resilient is not None else 0.0,
    }
    up_samples = (
        (np.concatenate(up_grid_t), np.concatenate(up_grid_x), np.concatenate(up_grid_v))
        if (record_upstream_grid and up_grid_t)
        else None
    )
    return Bottleneck2LaneResult(
        condition=condition,
        penetration=penetration,
        controller=controller,
        tau_cloud_s=tau_cloud_s,
        seed=seed,
        metrics=metrics,
        upstream_samples=up_samples,
    )
