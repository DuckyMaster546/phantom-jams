"""Phase 3 adversarial corridor: spoofed slowdown alerts in the cloud look-ahead feed.

This is the Phase 3 corridor loop (phase3_resilient.corridor.run_corridor) with
one addition: some vehicles lie to the cloud. The physics, driver sampling,
initial conditions, noise, delayed cloud telemetry, cut-in model, safety shield,
and metric accumulation are copied unchanged, so with no attackers and the
"mean" aggregation the driver reproduces the Phase 3 driver exactly (checked in
tests/test_phase3_adversarial.py).

Attack (AttackConfig):
- n_attackers connected vehicles (1-5) send the cloud a fake slow speed
  (spoof_speed_mps) instead of their real speed. They are picked from evenly
  spaced slots around the loop, and self-driving cars are never attackers.
- mode="constant": the fake report is sent the whole time.
- mode="glitch": the fake report is sent in bursts (glitch_on_s on,
  glitch_off_s off), like a faulty sensor.
- brake_check: each attacker also brakes for real (brake_decel) for
  brake_duration_s every brake_period_s, starting at a staggered time.

Aggregation (aggregation), applied to the reports in each AV's 250-550 m
look-ahead window:
- "mean": the plain average used by Phase 2/3 Cloud Look-Ahead (undefended).
- "median": the spatial median of the reports.
- "consensus": the defense. Each report is compared with the median of the
  reports in its window. A report more than consensus_tol_mps below that
  median counts as a slowdown vote. The slowdown is accepted only if at least
  consensus_k reports vote for it; otherwise the flagged reports are dropped
  and the average of the rest is used. One lying car casts one vote, so it
  cannot pull the advisory down by itself.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional, Tuple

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
    apply_safety_shield,
    equilibrium_speed,
    idm_accel,
    sample_driver_params,
)
from phase3_resilient.corridor import AVController, AVObservation, PHASE3_CONTROLLERS, _reorder_ids

def _median(values: np.ndarray) -> float:
    """Median of a small 1-D array (same value as numpy.median, less call overhead)."""
    s = sorted(float(x) for x in values)
    n = len(s)
    mid = n // 2
    return s[mid] if n % 2 else 0.5 * (s[mid - 1] + s[mid])


AGGREGATIONS = ("mean", "median", "consensus")
ATTACK_MODES = ("constant", "glitch")


@dataclass(frozen=True)
class AttackConfig:
    """Spoofed slowdown alert settings. n_attackers = 0 means no attack."""

    n_attackers: int = 0
    spoof_speed_mps: float = 0.0
    mode: str = "constant"
    glitch_on_s: float = 10.0
    glitch_off_s: float = 20.0
    brake_check: bool = False
    brake_decel: float = -3.0
    brake_duration_s: float = 3.0
    brake_period_s: float = 30.0
    start_s: float = 120.0  # attacks begin when the AVs switch on


@dataclass(frozen=True)
class DefenseConfig:
    """k-of-n consensus settings for the "consensus" aggregation."""

    consensus_k: int = 3
    consensus_tol_mps: float = 3.0


def choose_attackers(n: int, is_av: np.ndarray, n_attackers: int) -> np.ndarray:
    """Boolean mask of attacker vehicles: evenly spaced slots, skipping AVs."""
    mask = np.zeros(n, dtype=bool)
    if n_attackers <= 0:
        return mask
    slots = np.linspace(0, n, n_attackers, endpoint=False).astype(int)
    for s in slots:
        j = int(s)
        for _ in range(n):
            if not is_av[j] and not mask[j]:
                mask[j] = True
                break
            j = (j + 1) % n
    return mask


def attacker_spoofing(att: AttackConfig, t: float) -> bool:
    """True when attackers send the fake slow speed at time t."""
    if att.n_attackers <= 0 or t < att.start_s:
        return False
    if att.mode == "constant":
        return True
    if att.mode == "glitch":
        period = att.glitch_on_s + att.glitch_off_s
        return ((t - att.start_s) % period) < att.glitch_on_s
    raise ValueError(f"Unknown attack mode {att.mode!r}; expected one of {ATTACK_MODES}")


def attacker_braking(att: AttackConfig, t: float, k: int, n_attackers: int) -> bool:
    """True when attacker k is brake-checking at time t."""
    if not att.brake_check or att.n_attackers <= 0 or t < att.start_s:
        return False
    offset = k * att.brake_period_s / max(n_attackers, 1)
    return ((t - att.start_s - offset) % att.brake_period_s) < att.brake_duration_s


def aggregate_reports(
    reports: np.ndarray,
    aggregation: str,
    defense: DefenseConfig,
) -> Tuple[float, int]:
    """Combine the speed reports in one look-ahead window.

    Returns (advisory_speed, n_reports_rejected).
    """
    if aggregation == "mean":
        return float(np.mean(reports)), 0
    if aggregation == "median":
        return _median(reports), 0
    if aggregation == "consensus":
        med = _median(reports)
        votes = reports < med - defense.consensus_tol_mps
        n_votes = int(np.sum(votes))
        if n_votes == 0 or n_votes >= defense.consensus_k or n_votes == len(reports):
            return float(np.mean(reports)), 0
        kept = reports[~votes]
        return float(np.mean(kept)), n_votes
    raise ValueError(f"Unknown aggregation {aggregation!r}; expected one of {AGGREGATIONS}")


def downstream_advisories(
    x_now: np.ndarray,
    x_delayed: np.ndarray,
    v_reported: np.ndarray,
    av_indices: np.ndarray,
    road_length_m: float,
    min_ahead_m: float,
    max_ahead_m: float,
    fallback_v: np.ndarray,
    aggregation: str,
    defense: DefenseConfig,
) -> Tuple[np.ndarray, int, int]:
    """Look-ahead advisory for each AV from the (possibly spoofed) delayed reports.

    Returns (advisories, n_windows, n_windows_with_rejection).
    """
    out = np.empty(len(av_indices), dtype=float)
    n_windows = 0
    n_rejected_windows = 0
    for idx_pos, av_i in enumerate(av_indices):
        dist = (x_delayed - x_now[av_i]) % road_length_m
        mask = (dist >= min_ahead_m) & (dist <= max_ahead_m)
        if np.any(mask):
            val, rej = aggregate_reports(v_reported[mask], aggregation, defense)
            out[idx_pos] = val
            n_windows += 1
            n_rejected_windows += int(rej > 0)
        else:
            out[idx_pos] = float(fallback_v[idx_pos])
    return out, n_windows, n_rejected_windows


def run_adversarial_corridor(
    cfg: CorridorConfig,
    controller: str = "cloud_lookahead",
    penetration_rate: float = 0.05,
    tau_cloud_s: float = 2.0,
    attack: Optional[AttackConfig] = None,
    aggregation: str = "mean",
    defense: Optional[DefenseConfig] = None,
    ctrl_cfg: Optional[ControllerConfig] = None,
    av_controller: Optional[AVController] = None,
    record_trajectories: bool = False,
    record_stride: int = 10,
) -> SimResult:
    """Run the Phase 3 corridor with spoofed cloud reports and a chosen aggregation."""
    attack = attack or AttackConfig()
    defense = defense or DefenseConfig()
    if aggregation not in AGGREGATIONS:
        raise ValueError(f"Unknown aggregation {aggregation!r}; expected one of {AGGREGATIONS}")
    if attack.mode not in ATTACK_MODES:
        raise ValueError(f"Unknown attack mode {attack.mode!r}; expected one of {ATTACK_MODES}")
    if attack.n_attackers < 0:
        raise ValueError("n_attackers must be >= 0")
    all_controllers = tuple(CONTROLLER_NAMES) + PHASE3_CONTROLLERS
    if controller not in all_controllers and av_controller is None:
        raise ValueError(f"Unknown controller {controller!r}; expected one of {all_controllers}")
    if not (0.0 <= penetration_rate <= 1.0):
        raise ValueError(f"penetration_rate must be in [0, 1], got {penetration_rate}")
    if tau_cloud_s < 0.0:
        raise ValueError(f"tau_cloud_s must be >= 0, got {tau_cloud_s}")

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
    is_attacker = choose_attackers(n, is_av, attack.n_attackers)
    # Brake-check stagger by attacker rank, keyed by persistent vehicle ID so it
    # survives the array re-sort that follows a cut-in.
    attacker_rank = {int(ids[i]): k for k, i in enumerate(np.where(is_attacker)[0])}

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
    windows_total = 0
    windows_rejected = 0
    advisory_sum = 0.0
    advisory_count = 0
    brake_check_steps = 0

    t_list, x_list, v_list, av_list = [], [], [], []

    for step in range(n_steps):
        t_now = step * cfg.dt
        av_active = (step >= activate_steps) and (n_av > 0) and (controller != "human")

        # Cloud telemetry: attackers may replace their reported speed with a fake slow one.
        v_report = v
        if attacker_spoofing(attack, t_now):
            v_report = np.where(is_attacker, attack.spoof_speed_mps, v)
        x_buf[buf_ptr] = x
        v_buf[buf_ptr] = v_report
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

        if attack.brake_check and attack.n_attackers > 0:
            braking = np.zeros(n, dtype=bool)
            for i in np.where(is_attacker)[0]:
                braking[i] = attacker_braking(attack, t_now, attacker_rank[int(ids[i])], attack.n_attackers)
            if np.any(braking):
                a[braking] = np.minimum(a[braking], attack.brake_decel)
                if step >= warmup_steps:
                    brake_check_steps += int(np.sum(braking))

        if av_active:
            av_idx = np.where(is_av)[0]
            if controller == "follower_stopper":
                a[av_idx] = follower_stopper_accel(
                    v[av_idx], gap_front[av_idx], v_lead[av_idx], u_ema[av_idx], ctrl_cfg
                )
            elif controller == "bilateral":
                a[av_idx] = bilateral_accel(
                    v[av_idx], gap_front[av_idx], gap_rear[av_idx], v_lead[av_idx],
                    v_follow[av_idx], u_ema[av_idx], ctrl_cfg,
                )
            elif controller == "cloud_lookahead" and av_controller is None:
                v_down, nw, nr = downstream_advisories(
                    x, x_delayed, v_delayed, av_idx, cfg.road_length_m,
                    ctrl_cfg.cloud_lookahead_min_m, ctrl_cfg.cloud_lookahead_max_m,
                    u_ema[av_idx], aggregation, defense,
                )
                if step >= warmup_steps:
                    windows_total += nw
                    windows_rejected += nr
                    advisory_sum += float(np.sum(v_down))
                    advisory_count += len(v_down)
                a[av_idx] = cloud_lookahead_accel(
                    v[av_idx], gap_front[av_idx], v_lead[av_idx], u_ema[av_idx], v_down, ctrl_cfg
                )
            else:
                if av_controller is None:
                    raise ValueError(f"controller {controller!r} requires an av_controller callable")
                v_down, nw, nr = downstream_advisories(
                    x, x_delayed, v_delayed, av_idx, cfg.road_length_m,
                    ctrl_cfg.cloud_lookahead_min_m, ctrl_cfg.cloud_lookahead_max_m,
                    u_ema[av_idx], aggregation, defense,
                )
                if step >= warmup_steps:
                    windows_total += nw
                    windows_rejected += nr
                    advisory_sum += float(np.sum(v_down))
                    advisory_count += len(v_down)
                obs = AVObservation(
                    t=t_now, dt=cfg.dt, ids=ids[av_idx], v=v[av_idx],
                    gap_front=gap_front[av_idx], v_lead=v_lead[av_idx],
                    u_local=u_ema[av_idx], v_down=v_down, ctrl_cfg=ctrl_cfg,
                )
                a[av_idx] = av_controller(obs)

        a = apply_safety_shield(a, v, gap_front, v_lead, cfg.dt, cfg.a_emergency_min, cfg.a_max_phys)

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
                new_ids = _reorder_ids(ids, x_before, x)
                # Carry attacker flags through the re-sort by persistent ID.
                att_ids = set(int(i) for i in ids[is_attacker])
                ids = new_ids
                is_attacker = np.array([int(i) in att_ids for i in ids], dtype=bool)
            if did_cutin and step >= warmup_steps:
                cutin_count += did_cutin
            if did_cutin:
                was_hard_braking[:] = False

    mean_v_mps = speed_sum / max(meas_steps, 1)
    var_v_mps2 = max(0.0, speed_sq_sum / max(meas_steps, 1) - mean_v_mps * mean_v_mps)
    speed_std_kmh = float(np.sqrt(var_v_mps2) * MPS_TO_KMH)
    spatial_std_kmh = float((per_step_std_sum / max(meas_steps, 1)) * MPS_TO_KMH)
    mean_speed_kmh = float(mean_v_mps * MPS_TO_KMH)
    throughput_vph = float((n / cfg.road_length_m) * mean_v_mps * 3600.0)

    metrics: Dict[str, float] = {
        "mean_speed_kmh": mean_speed_kmh,
        "speed_std_kmh": speed_std_kmh,
        "spatial_std_kmh": spatial_std_kmh,
        "throughput_vph": throughput_vph,
        "hard_brake_events": float(hard_brake_events),
        "min_gap_m": float(min_gap_m),
        "collisions": float(collisions),
        "rms_accel_mps2": float(np.sqrt(accel_sq_sum / max(meas_steps, 1))),
        "pos_power_w_per_kg": float(pos_power_sum / max(meas_steps, 1)),
        "cutin_events": float(cutin_count),
        "n_av": float(n_av),
        "n_attackers": float(int(np.sum(is_attacker))),
        "eq_speed_kmh": float(v_eq * MPS_TO_KMH),
        "mean_advisory_kmh": float(advisory_sum / advisory_count * MPS_TO_KMH) if advisory_count else float("nan"),
        "rejection_window_share": float(windows_rejected / windows_total) if windows_total else 0.0,
        "brake_check_steps": float(brake_check_steps),
    }

    return SimResult(
        controller=controller,
        penetration_rate=penetration_rate,
        tau_cloud_s=tau_cloud_s,
        cutins_enabled=cfg.cutins_enabled,
        seed=cfg.seed,
        metrics=metrics,
        t_hist=np.asarray(t_list) if record_trajectories else None,
        x_hist=np.asarray(x_list) if record_trajectories else None,
        v_hist=np.asarray(v_list) if record_trajectories else None,
        is_av_hist=np.asarray(av_list) if record_trajectories else None,
    )
