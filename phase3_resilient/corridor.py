"""Phase 3 simulation driver: the Phase 2 corridor loop with pluggable AV controllers.

The physics, driver sampling, initial conditions, noise, delayed cloud telemetry,
stochastic cut-in model, safety shield, and metric accumulation mirror
`phase2_sim.highway_env.run_simulation` exactly, and the helper functions are
imported from it directly. The only additions are:

- dispatch for Phase 3 controllers (``resilient_cloud`` and ``gap_ceiling_cloud``)
  through a callable ``av_controller``, and
- persistent per-vehicle IDs so a stateful controller can remember its own gap
  history across the array re-sort that follows every cut-in.

With a Phase 2 controller name the driver reproduces ``run_simulation``
bit-for-bit (checked in ``test_phase3.py``).
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Callable, Dict, Optional

import numpy as np

from phase2_sim.controllers import (
    CONTROLLER_NAMES,
    ControllerConfig,
    bilateral_accel,
    cloud_lookahead_accel,
    follower_stopper_accel,
)
from phase2_sim.highway_env import (
    MPS_TO_KMH,
    CorridorConfig,
    SimResult,
    _attempt_cutin,
    _compute_downstream_speeds,
    apply_safety_shield,
    equilibrium_speed,
    estimate_backward_wave_speed_kmh,
    idm_accel,
    sample_driver_params,
)

PHASE3_CONTROLLERS = ("resilient_cloud", "gap_ceiling_cloud")
ALL_CONTROLLERS = tuple(CONTROLLER_NAMES) + PHASE3_CONTROLLERS


@dataclass
class AVObservation:
    """Everything an AV controller may observe at one time step (no future info)."""

    t: float
    dt: float
    ids: np.ndarray          # persistent vehicle IDs of the AVs (aligned with arrays below)
    v: np.ndarray
    gap_front: np.ndarray
    v_lead: np.ndarray
    u_local: np.ndarray      # local reference speed EMA (same as Phase 2)
    v_down: np.ndarray       # delayed downstream mean speed, 250-550 m ahead
    ctrl_cfg: ControllerConfig
    leader_x: Optional[np.ndarray] = None        # leader longitudinal position (m), if available
    leader_is_ramp: Optional[np.ndarray] = None  # True if leader entered from an on-ramp


AVController = Callable[[AVObservation], np.ndarray]


def run_corridor(
    cfg: CorridorConfig,
    controller: str = "human",
    penetration_rate: float = 0.0,
    tau_cloud_s: float = 2.0,
    ctrl_cfg: Optional[ControllerConfig] = None,
    av_controller: Optional[AVController] = None,
    cutin_rate_multiplier: float = 1.0,
    record_trajectories: bool = False,
    record_stride: int = 10,
) -> SimResult:
    """Run the Phase 2 corridor with either a Phase 2 or a Phase 3 AV controller.

    ``cutin_rate_multiplier`` scales the Poisson cut-in hazard (1.0 = Phase 2 default).
    """
    if controller not in ALL_CONTROLLERS and av_controller is None:
        raise ValueError(f"Unknown controller {controller!r}; expected one of {ALL_CONTROLLERS}")
    if not (0.0 <= penetration_rate <= 1.0):
        raise ValueError(f"penetration_rate must be in [0, 1], got {penetration_rate}")
    if tau_cloud_s < 0.0:
        raise ValueError(f"tau_cloud_s must be >= 0, got {tau_cloud_s}")
    if cutin_rate_multiplier < 0.0:
        raise ValueError("cutin_rate_multiplier must be >= 0")

    if cutin_rate_multiplier != 1.0:
        cfg = replace(cfg, cutin_rate_per_s=cfg.cutin_rate_per_s * cutin_rate_multiplier)

    ctrl_cfg = ctrl_cfg or ControllerConfig()
    rng = np.random.default_rng(cfg.seed)
    n = cfg.n_cars
    lead = (np.arange(n) + 1) % n
    follow = (np.arange(n) - 1) % n

    params = sample_driver_params(cfg, rng)
    v_eq = equilibrium_speed(cfg)

    x = np.linspace(0.0, cfg.road_length_m, n, endpoint=False)
    v = np.full(n, v_eq, dtype=float)
    v[0:3] = np.maximum(v[0:3] - cfg.perturb_drop_mps, 1.0)

    is_av = np.zeros(n, dtype=bool)
    n_av = 0 if controller == "human" else int(round(penetration_rate * n))
    if n_av > 0:
        av_positions = np.linspace(0, n, n_av, endpoint=False).astype(int)
        is_av[av_positions] = True
    ids = np.arange(n)

    u_ema = np.full(n, v_eq, dtype=float)
    ema_alpha = cfg.dt / max(cfg.u_ema_tau_s, cfg.dt)
    cooldown = np.zeros(n, dtype=float)

    delay_steps = int(round(tau_cloud_s / cfg.dt))
    buf_len = delay_steps + 1
    x_buf = np.broadcast_to(x, (buf_len, n)).copy()
    v_buf = np.broadcast_to(v, (buf_len, n)).copy()
    buf_ptr = 0

    n_steps = int(round(cfg.duration_s / cfg.dt))
    activate_steps = int(round(cfg.av_activate_s / cfg.dt))
    warmup_steps = int(round(cfg.warmup_s / cfg.dt))

    meas_steps = 0
    speed_sum = 0.0
    speed_sq_sum = 0.0
    per_step_std_sum = 0.0
    pos_power_sum = 0.0
    accel_sq_sum = 0.0
    hard_brake_events = 0
    was_hard_braking = np.zeros(n, dtype=bool)
    min_gap_m = float("inf")
    collisions = 0
    cutin_count = 0

    t_list, x_list, v_list, av_list = [], [], [], []

    for step in range(n_steps):
        t_now = step * cfg.dt
        av_active = (step >= activate_steps) and (n_av > 0) and (controller != "human")

        x_buf[buf_ptr] = x
        v_buf[buf_ptr] = v
        delayed_ptr = (buf_ptr - delay_steps) % buf_len
        x_delayed = x_buf[delayed_ptr]
        v_delayed = v_buf[delayed_ptr]
        buf_ptr = (buf_ptr + 1) % buf_len

        gap_front = (x[lead] - x) % cfg.road_length_m - cfg.car_length_m
        gap_rear = (x - x[follow]) % cfg.road_length_m - cfg.car_length_m
        v_lead = v[lead]
        v_follow = v[follow]

        step_min_gap = float(np.min(gap_front))
        if step_min_gap < min_gap_m:
            min_gap_m = step_min_gap
        if step_min_gap <= 0.0:
            collisions += int(np.sum(gap_front <= 0.0))

        u_ema = np.clip((1.0 - ema_alpha) * u_ema + ema_alpha * v_lead, 0.85 * v_eq, 1.10 * v_eq)

        a = idm_accel(v, gap_front, v_lead, params)
        if cfg.human_noise_std > 0.0:
            a = a + rng.normal(0.0, cfg.human_noise_std, n)

        if av_active:
            av_idx = np.where(is_av)[0]
            if controller == "follower_stopper":
                a[av_idx] = follower_stopper_accel(
                    v[av_idx], gap_front[av_idx], v_lead[av_idx], u_ema[av_idx], ctrl_cfg
                )
            elif controller == "bilateral":
                a[av_idx] = bilateral_accel(
                    v[av_idx],
                    gap_front[av_idx],
                    gap_rear[av_idx],
                    v_lead[av_idx],
                    v_follow[av_idx],
                    u_ema[av_idx],
                    ctrl_cfg,
                )
            elif controller == "cloud_lookahead" and av_controller is None:
                v_down = _compute_downstream_speeds(
                    x_now=x,
                    x_delayed=x_delayed,
                    v_delayed=v_delayed,
                    av_indices=av_idx,
                    road_length_m=cfg.road_length_m,
                    min_ahead_m=ctrl_cfg.cloud_lookahead_min_m,
                    max_ahead_m=ctrl_cfg.cloud_lookahead_max_m,
                    fallback_v=u_ema[av_idx],
                )
                a[av_idx] = cloud_lookahead_accel(
                    v[av_idx],
                    gap_front[av_idx],
                    v_lead[av_idx],
                    u_ema[av_idx],
                    v_down,
                    ctrl_cfg,
                )
            else:
                if av_controller is None:
                    raise ValueError(f"controller {controller!r} requires an av_controller callable")
                v_down = _compute_downstream_speeds(
                    x_now=x,
                    x_delayed=x_delayed,
                    v_delayed=v_delayed,
                    av_indices=av_idx,
                    road_length_m=cfg.road_length_m,
                    min_ahead_m=ctrl_cfg.cloud_lookahead_min_m,
                    max_ahead_m=ctrl_cfg.cloud_lookahead_max_m,
                    fallback_v=u_ema[av_idx],
                )
                obs = AVObservation(
                    t=t_now,
                    dt=cfg.dt,
                    ids=ids[av_idx],
                    v=v[av_idx],
                    gap_front=gap_front[av_idx],
                    v_lead=v_lead[av_idx],
                    u_local=u_ema[av_idx],
                    v_down=v_down,
                    ctrl_cfg=ctrl_cfg,
                )
                a[av_idx] = av_controller(obs)

        a = apply_safety_shield(
            a, v, gap_front, v_lead, cfg.dt, cfg.a_emergency_min, cfg.a_max_phys
        )

        if step >= warmup_steps:
            meas_steps += 1
            speed_sum += float(np.mean(v))
            speed_sq_sum += float(np.mean(v * v))
            per_step_std_sum += float(np.std(v))
            pos_power_sum += float(np.mean(np.maximum(0.0, v * a)))
            accel_sq_sum += float(np.mean(a * a))

            is_hb = a < cfg.hard_brake_threshold
            hard_brake_events += int(np.sum(is_hb & (~was_hard_braking)))
            was_hard_braking = is_hb

        if record_trajectories and (step % record_stride == 0):
            t_list.append(t_now)
            x_list.append(x.copy())
            v_list.append(v.copy())
            av_list.append(is_av.copy())

        v_next = np.maximum(0.0, v + a * cfg.dt)
        x = (x + 0.5 * (v + v_next) * cfg.dt) % cfg.road_length_m
        v = v_next
        cooldown = np.maximum(0.0, cooldown - cfg.dt)

        if cfg.cutins_enabled and av_active:
            gap_after = (x[lead] - x) % cfg.road_length_m - cfg.car_length_m
            x_before = x
            x, v, is_av, params, u_ema, cooldown, did_cutin = _attempt_cutin(
                x, v, is_av, params, u_ema, cooldown, gap_after, cfg, rng
            )
            if did_cutin:
                ids = _reorder_ids(ids, x_before, x)
            if did_cutin and step >= warmup_steps:
                cutin_count += did_cutin
            if did_cutin:
                was_hard_braking[:] = False

    mean_v_mps = speed_sum / max(meas_steps, 1)
    var_v_mps2 = max(0.0, speed_sq_sum / max(meas_steps, 1) - mean_v_mps * mean_v_mps)
    speed_std_kmh = float(np.sqrt(var_v_mps2) * MPS_TO_KMH)
    spatial_std_kmh = float((per_step_std_sum / max(meas_steps, 1)) * MPS_TO_KMH)
    mean_speed_kmh = float(mean_v_mps * MPS_TO_KMH)

    density_veh_per_m = n / cfg.road_length_m
    throughput_vph = float(density_veh_per_m * mean_v_mps * 3600.0)

    rms_accel = float(np.sqrt(accel_sq_sum / max(meas_steps, 1)))
    mean_pos_power = float(pos_power_sum / max(meas_steps, 1))

    metrics: Dict[str, float] = {
        "mean_speed_kmh": mean_speed_kmh,
        "speed_std_kmh": speed_std_kmh,
        "throughput_vph": throughput_vph,
        "hard_brake_events": float(hard_brake_events),
        "min_gap_m": float(min_gap_m),
        "collisions": float(collisions),
        "rms_accel_mps2": rms_accel,
        "pos_power_w_per_kg": mean_pos_power,
        "cutin_events": float(cutin_count),
        "n_av": float(n_av),
        "eq_speed_kmh": float(v_eq * MPS_TO_KMH),
    }
    metrics["spatial_std_kmh"] = spatial_std_kmh

    t_arr = np.asarray(t_list) if record_trajectories else None
    x_arr = np.asarray(x_list) if record_trajectories else None
    v_arr = np.asarray(v_list) if record_trajectories else None
    av_arr = np.asarray(av_list) if record_trajectories else None

    if record_trajectories and t_arr is not None:
        mask_w = t_arr >= cfg.warmup_s
        metrics["wave_speed_kmh"] = estimate_backward_wave_speed_kmh(
            t_arr[mask_w], x_arr[mask_w], v_arr[mask_w], cfg.road_length_m
        )

    return SimResult(
        controller=controller,
        penetration_rate=penetration_rate,
        tau_cloud_s=tau_cloud_s,
        cutins_enabled=cfg.cutins_enabled,
        seed=cfg.seed,
        metrics=metrics,
        t_hist=t_arr,
        x_hist=x_arr,
        v_hist=v_arr,
        is_av_hist=av_arr,
    )


def _reorder_ids(ids: np.ndarray, x_before: np.ndarray, x_after: np.ndarray) -> np.ndarray:
    """Carry persistent IDs through the positional re-sort done by a cut-in.

    ``_attempt_cutin`` relocates exactly one donor vehicle and then sorts every
    array by position. Every other vehicle keeps its position, so each sorted
    slot is matched back to its pre-sort vehicle by position; the single
    relocated donor takes the one unmatched ID.
    """
    n = len(ids)
    new_ids = np.full(n, -1, dtype=ids.dtype)
    used = np.zeros(n, dtype=bool)
    lookup: Dict[float, list] = {}
    for i in range(n):
        lookup.setdefault(round(float(x_before[i]), 6), []).append(i)
    unmatched_new = []
    for k in range(n):
        cands = lookup.get(round(float(x_after[k]), 6), [])
        j = next((c for c in cands if not used[c]), None)
        if j is None:
            unmatched_new.append(k)
        else:
            new_ids[k] = ids[j]
            used[j] = True
    leftover_old = [j for j in range(n) if not used[j]]
    for k, j in zip(unmatched_new, leftover_old):
        new_ids[k] = ids[j]
    return new_ids
