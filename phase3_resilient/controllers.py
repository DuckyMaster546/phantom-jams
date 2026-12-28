"""Cut-in-resilient AV controllers for Phase 3.

* ``ResilientCloudController`` (``resilient_cloud``) - Adaptive Cut-In-Aware Cloud
  Controller. Every AV starts in plain Cloud Look-Ahead mode, so with no cut-ins
  it behaves exactly like Phase 2 Cloud Look-Ahead and keeps its large jam-damping
  buffer gap. Each AV watches its own front gap; a sudden one-step drop
  (``prev_gap - gap > 4.0 m``) means a vehicle appeared in front, i.e. a cut-in.
  The detection is local and causal: it uses no simulator threshold and no future
  information. The detecting AV raises a fleet-wide cloud alert, and from then on
  every AV follows a cut-in-resilient IDM regime (shorter headway, so the front
  gap no longer invites repeated cut-ins) whose desired speed is the AV's local
  reference speed.
* ``GapCeilingCloudController`` (``gap_ceiling_cloud``) - ablation baseline:
  Cloud Look-Ahead plus a static 24 m gap ceiling that speeds the AV up whenever
  its front gap exceeds 24 m and the leader is moving. It shrinks the buffer gap
  all the time, including when there are no cut-ins.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional

import numpy as np

from phase2_sim.controllers import cloud_lookahead_accel

from .corridor import AVObservation


@dataclass(frozen=True)
class ResilientConfig:
    """Fixed parameters of the adaptive cut-in-aware controller."""

    cutin_drop_m: float = 4.0        # one-step front-gap drop that signals a cut-in (m)
    fleet_alert: bool = True         # broadcast the cut-in alert to every AV via the cloud
    idm_time_headway_s: float = 1.4  # T of the post-alert IDM regime (s)
    idm_standstill_m: float = 2.5    # s0 of the post-alert IDM regime (m)
    idm_accel: float = 0.8           # a of the post-alert IDM regime (m/s^2)
    idm_decel: float = 1.6           # b of the post-alert IDM regime (m/s^2)
    a_min: float = -3.0
    a_max: float = 1.5
    alert_duration_s: Optional[float] = None  # None = permanent latch; else expire after N s without detection
    merge_ignore_x_m: Optional[float] = None  # if set, ignore ramp-merge gap drops near this x (m)
    merge_ignore_half_width_m: float = 100.0  # half-width around merge_ignore_x_m (m)


class ResilientCloudController:
    """Adaptive Cut-In-Aware Cloud Controller (stateful; one instance per run)."""

    name = "resilient_cloud"

    def __init__(self, cfg: Optional[ResilientConfig] = None) -> None:
        self.cfg = cfg or ResilientConfig()
        self.prev_gap: Dict[int, float] = {}
        self.switched_ids: set[int] = set()
        self.last_detect_t: Dict[int, float] = {}
        self.fleet_alerted = False
        self.cutin_detections = 0
        self.ignored_merge_events = 0
        self.first_alert_t: Optional[float] = None
        self.last_alert_t: Optional[float] = None

    def _is_ignored_ramp_merge(self, obs: AVObservation, k: int) -> bool:
        c = self.cfg
        if c.merge_ignore_x_m is None or obs.leader_x is None:
            return False
        in_zone = abs(float(obs.leader_x[k]) - c.merge_ignore_x_m) <= c.merge_ignore_half_width_m
        if not in_zone:
            return False
        if obs.leader_is_ramp is not None:
            return bool(obs.leader_is_ramp[k])
        return True

    def _update_detections(self, obs: AVObservation) -> np.ndarray:
        """Return a boolean mask of AVs that are in the cut-in-resilient regime."""
        c = self.cfg
        if (
            c.alert_duration_s is not None
            and self.fleet_alerted
            and self.last_alert_t is not None
            and (obs.t - self.last_alert_t) >= c.alert_duration_s - 1e-9
        ):
            self.fleet_alerted = False

        active = np.zeros(len(obs.ids), dtype=bool)
        for k, raw_id in enumerate(obs.ids):
            vid = int(raw_id)
            prev = self.prev_gap.get(vid)
            if prev is not None and prev - obs.gap_front[k] > c.cutin_drop_m:
                if self._is_ignored_ramp_merge(obs, k):
                    self.ignored_merge_events += 1
                else:
                    self.cutin_detections += 1
                    self.switched_ids.add(vid)
                    self.last_detect_t[vid] = obs.t
                    self.last_alert_t = obs.t
                    if not self.fleet_alerted:
                        self.fleet_alerted = True
                        if self.first_alert_t is None:
                            self.first_alert_t = obs.t
            self.prev_gap[vid] = float(obs.gap_front[k])
            if c.fleet_alert:
                active[k] = self.fleet_alerted
            elif c.alert_duration_s is None:
                active[k] = vid in self.switched_ids
            else:
                dt_last = self.last_detect_t.get(vid)
                active[k] = dt_last is not None and (obs.t - dt_last) < c.alert_duration_s - 1e-9
        if c.fleet_alert and self.fleet_alerted:
            active[:] = True
        return active

    def __call__(self, obs: AVObservation) -> np.ndarray:
        c = self.cfg
        a = cloud_lookahead_accel(obs.v, obs.gap_front, obs.v_lead, obs.u_local, obs.v_down, obs.ctrl_cfg)
        active = self._update_detections(obs)
        if not np.any(active):
            return a

        v = obs.v
        gap = np.maximum(obs.gap_front, 0.25)
        v_target = obs.u_local
        s_star = c.idm_standstill_m + np.maximum(
            0.0,
            v * c.idm_time_headway_s
            + v * (v - obs.v_lead) / (2.0 * np.sqrt(c.idm_accel * c.idm_decel)),
        )
        a_idm = c.idm_accel * (1.0 - (v / np.maximum(v_target, 1.0)) ** 4 - (s_star / gap) ** 2)
        return np.where(active, np.clip(a_idm, c.a_min, c.a_max), a)


@dataclass(frozen=True)
class GapCeilingConfig:
    """Fixed parameters of the static gap-ceiling ablation."""

    gap_ceiling_m: float = 24.0
    speed_gain: float = 0.25       # extra speed per metre of excess gap (1/s)
    max_overspeed: float = 2.5     # max speed above the leader while closing (m/s)
    kp: float = 0.5                # speed tracking gain (1/s)
    min_leader_speed: float = 3.0  # never close a gap onto a stopped/slow leader (m/s)


class GapCeilingCloudController:
    """Cloud Look-Ahead with a static 24 m front-gap ceiling (ablation baseline)."""

    name = "gap_ceiling_cloud"

    def __init__(self, cfg: Optional[GapCeilingConfig] = None) -> None:
        self.cfg = cfg or GapCeilingConfig()

    def __call__(self, obs: AVObservation) -> np.ndarray:
        c = self.cfg
        a = cloud_lookahead_accel(obs.v, obs.gap_front, obs.v_lead, obs.u_local, obs.v_down, obs.ctrl_cfg)
        excess = obs.gap_front - c.gap_ceiling_m
        closing = (excess > 0.0) & (obs.v_lead > c.min_leader_speed)
        v_close = obs.v_lead + np.minimum(c.max_overspeed, c.speed_gain * np.maximum(excess, 0.0))
        a_close = c.kp * (v_close - obs.v)
        return np.where(closing & (a_close > a), a_close, a)


def make_controller(name: str):
    """Factory returning a fresh stateful controller instance (or None for Phase 2 names)."""
    if name == "resilient_cloud":
        return ResilientCloudController()
    if name == "gap_ceiling_cloud":
        return GapCeilingCloudController()
    return None
