"""Autonomous vehicle (AV) longitudinal controllers for Phase 2 benchmarks.

Implements three AV control strategies alongside the human IDM baseline:
1. FollowerStopper (local-only, Stern et al. 2018): uses only front gap and
   leader speed to command a smooth target velocity across stopping,
   adaptation, and safe zones.
2. Bilateral Control (local-only, Horn & Wang 2018): uses both front and rear
   gaps and relative speeds to symmetrically damp speed perturbations, with a
   speed-dependent front-gap safety blend so tailgating human followers cannot
   push an AV into its leader.
3. Cloud Look-Ahead (delayed downstream advisory): augments local
   FollowerStopper control with a downstream traffic speed estimate sampled
   300-600 m ahead and delayed by `tau_cloud` seconds.
"""

from __future__ import annotations

from dataclasses import dataclass
import numpy as np


CONTROLLER_NAMES = (
    "human",
    "follower_stopper",
    "bilateral",
    "cloud_lookahead",
)


@dataclass(frozen=True)
class ControllerConfig:
    """Shared and controller-specific gains (tuned once, held fixed across sweeps)."""

    # Acceleration comfort bounds for AVs (m/s^2); emergency braking can exceed this.
    a_min_comfort: float = -3.0
    a_max_comfort: float = 1.5

    # FollowerStopper parameters (Stern et al. 2018), scaled for highway speeds (~10-13 m/s)
    fs_dx1_0: float = 4.5    # stopping zone intercept (m)
    fs_dx2_0: float = 8.5   # adaptation zone intercept (m)
    fs_dx3_0: float = 14.0   # safe / free-flow zone intercept (m)
    fs_d1: float = 1.5       # deceleration scale for stopping boundary (m/s^2)
    fs_d2: float = 1.0       # deceleration scale for adaptation boundary (m/s^2)
    fs_d3: float = 0.5       # deceleration scale for safe boundary (m/s^2)
    fs_kp: float = 0.55      # velocity tracking gain (1/s)

    # Bilateral Control parameters (Horn & Wang 2018), stabilized for mixed traffic
    bil_k_gap: float = 0.06    # gap-centering gain (1/s^2)
    bil_k_speed: float = 0.55  # symmetric speed-damping gain (1/s)
    bil_k_eq: float = 0.14     # gentle pull toward local reference speed (1/s)
    bil_safe_time_headway: float = 1.1  # front safety blend threshold (s)
    bil_safe_min_gap: float = 6.0       # minimum front safety blend gap (m)

    # Cloud Look-Ahead parameters
    cloud_lookahead_min_m: float = 250.0   # start of downstream sensing window (m)
    cloud_lookahead_max_m: float = 550.0   # end of downstream sensing window (m)
    cloud_alpha: float = 0.70              # weight on downstream advisory vs local U
    cloud_anticipation_gain: float = 0.30  # proactive deceleration gain when v > v_down
    freeflow_headway_cap_s: float | None = None  # optional free-flow headway cap (s)
    freeflow_vdown_min_mps: float = 18.0   # downstream speed threshold for free flow (m/s)


def follower_stopper_accel(
    v: np.ndarray,
    gap_front: np.ndarray,
    v_lead: np.ndarray,
    u_target: np.ndarray,
    cfg: ControllerConfig,
) -> np.ndarray:
    """Compute FollowerStopper accelerations (Stern et al. 2018).

    Only uses local front radar measurements (gap_front, v_lead) and own speed v.
    """
    dv_minus = np.minimum(v_lead - v, 0.0)
    dv_sq = dv_minus * dv_minus

    dx1 = cfg.fs_dx1_0 + 0.5 * dv_sq / cfg.fs_d1
    dx2 = cfg.fs_dx2_0 + 0.5 * dv_sq / cfg.fs_d2
    dx3 = cfg.fs_dx3_0 + 0.5 * dv_sq / cfg.fs_d3

    v_safe = np.minimum(np.maximum(v_lead, 0.0), u_target)

    v_cmd = np.empty_like(v)
    z0 = gap_front <= dx1
    z1 = (gap_front > dx1) & (gap_front <= dx2)
    z2 = (gap_front > dx2) & (gap_front <= dx3)
    z3 = gap_front > dx3

    v_cmd[z0] = 0.0
    v_cmd[z1] = v_safe[z1] * (gap_front[z1] - dx1[z1]) / np.maximum(dx2[z1] - dx1[z1], 1e-6)
    v_cmd[z2] = v_safe[z2] + (u_target[z2] - v_safe[z2]) * (
        (gap_front[z2] - dx2[z2]) / np.maximum(dx3[z2] - dx2[z2], 1e-6)
    )
    v_cmd[z3] = u_target[z3]

    a = cfg.fs_kp * (v_cmd - v)
    return np.clip(a, cfg.a_min_comfort, cfg.a_max_comfort)


def bilateral_accel(
    v: np.ndarray,
    gap_front: np.ndarray,
    gap_rear: np.ndarray,
    v_lead: np.ndarray,
    v_follow: np.ndarray,
    u_target: np.ndarray,
    cfg: ControllerConfig,
) -> np.ndarray:
    """Compute Horn & Wang (2018) bilateral control accelerations.

    Uses both front and rear gaps and relative speeds. A speed-dependent front
    safety blend guarantees that an aggressive human follower behind the AV
    cannot push the AV into its leader.
    """
    gap_diff = np.clip(gap_front - gap_rear, -20.0, 20.0)
    a_bil = (
        cfg.bil_k_gap * gap_diff
        + cfg.bil_k_speed * (v_lead - 2.0 * v + v_follow)
        + cfg.bil_k_eq * (u_target - v)
    )
    a_bil = np.clip(a_bil, cfg.a_min_comfort, cfg.a_max_comfort)

    # Speed-dependent front-gap safety blend
    a_fs = follower_stopper_accel(v, gap_front, v_lead, u_target, cfg)
    safe_thresh = np.maximum(cfg.bil_safe_min_gap, cfg.bil_safe_time_headway * v)
    tight = gap_front < safe_thresh
    if np.any(tight):
        w = np.clip(gap_front[tight] / np.maximum(safe_thresh[tight], 1e-6), 0.0, 1.0)
        a_bil[tight] = np.minimum(a_bil[tight], w * a_bil[tight] + (1.0 - w) * a_fs[tight])

    return a_bil


def cloud_lookahead_accel(
    v: np.ndarray,
    gap_front: np.ndarray,
    v_lead: np.ndarray,
    u_target: np.ndarray,
    v_downstream: np.ndarray,
    cfg: ControllerConfig,
) -> np.ndarray:
    """Compute Cloud Look-Ahead accelerations using delayed downstream speeds.

    Blends the AV's local target speed `u_target` with the delayed downstream
    speed advisory `v_downstream` sampled 250-550 m ahead. When downstream
    traffic is slower than the AV, the AV proactively eases off before hitting
    the shockwave; local FollowerStopper boundaries still enforce safe spacing.
    """
    u_eff = (1.0 - cfg.cloud_alpha) * u_target + cfg.cloud_alpha * np.minimum(
        v_downstream, u_target * 1.15
    )
    u_eff = np.maximum(u_eff, 1.0)

    a_base = follower_stopper_accel(v, gap_front, v_lead, u_eff, cfg)

    speed_excess = np.maximum(v - v_downstream, 0.0)
    a_anticipate = -cfg.cloud_anticipation_gain * speed_excess
    a = np.where(speed_excess > 0.4, np.minimum(a_base, 0.45 * a_base + 0.55 * a_anticipate), a_base)

    if cfg.freeflow_headway_cap_s is not None:
        headway_s = gap_front / np.maximum(v, 1.0)
        in_freeflow = (
            (v_downstream >= cfg.freeflow_vdown_min_mps)
            & (v_lead >= 10.0)
            & (headway_s > cfg.freeflow_headway_cap_s)
        )
        if np.any(in_freeflow):
            v_close = np.minimum(v_lead + 1.5, u_target * 1.05)
            a_close = 0.35 * (v_close - v)
            a = np.where(in_freeflow & (a_close > a), a_close, a)

    return np.clip(a, cfg.a_min_comfort, cfg.a_max_comfort)
