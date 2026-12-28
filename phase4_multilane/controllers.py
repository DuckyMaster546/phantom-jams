"""Plug Phase 2 and Phase 3 AV controllers into the multi-lane corridor.

Supported names:
- human: every car uses heterogeneous IDM.
- cloud_lookahead: AVs use the Phase 2 cloud look-ahead controller, with the
  downstream speed measured on the AV's own lane from a delayed snapshot.
- resilient_cloud: AVs use the Phase 3 cut-in-resilient controller. A sudden
  drop in the front gap, which is what a MOBIL merge into the AV's gap looks
  like, raises the fleet alert.

The corridor already applies the collision-free safety shield after these
controllers choose accelerations.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np

from phase2_sim.controllers import ControllerConfig, cloud_lookahead_accel
from phase3_resilient.controllers import ResilientCloudController, ResilientConfig
from phase3_resilient.corridor import AVObservation

from .corridor import MultiLaneConfig, MultiLaneResult, MultiLaneSim

MULTILANE_CONTROLLERS = ("human", "cloud_lookahead", "resilient_cloud")


def assign_avs(sim: MultiLaneSim, controller: str, penetration_rate: float) -> None:
    """Mark an evenly spaced subset of main-lane cars as autonomous."""
    if not (0.0 <= penetration_rate <= 1.0):
        raise ValueError("penetration_rate must be in [0, 1]")
    sim.is_av[:] = False
    if controller == "human" or penetration_rate == 0.0:
        return
    main = np.where(sim.lane != sim.ramp_lane)[0]
    n_av = int(round(penetration_rate * len(main)))
    if n_av <= 0:
        return
    chosen = np.linspace(0, len(main), n_av, endpoint=False).astype(int)
    sim.is_av[main[chosen]] = True


class _DelayBuffer:
    """Stores recent positions, speeds, and lanes so cloud data can be delayed."""

    def __init__(self, sim: MultiLaneSim, tau_cloud_s: float) -> None:
        self.delay_steps = int(round(tau_cloud_s / sim.cfg.dt))
        self.buf_len = self.delay_steps + 1
        n = sim.cfg.n_cars
        self.x = np.broadcast_to(sim.x, (self.buf_len, n)).copy()
        self.v = np.broadcast_to(sim.v, (self.buf_len, n)).copy()
        self.lane = np.broadcast_to(sim.lane, (self.buf_len, n)).copy()
        self.ptr = 0

    def push_and_delayed(self, sim: MultiLaneSim):
        self.x[self.ptr] = sim.x
        self.v[self.ptr] = sim.v
        self.lane[self.ptr] = sim.lane
        delayed = (self.ptr - self.delay_steps) % self.buf_len
        out = (self.x[delayed].copy(), self.v[delayed].copy(), self.lane[delayed].copy())
        self.ptr = (self.ptr + 1) % self.buf_len
        return out


def _downstream_speed(
    sim: MultiLaneSim,
    av_i: int,
    x_delayed: np.ndarray,
    v_delayed: np.ndarray,
    lane_delayed: np.ndarray,
    ctrl: ControllerConfig,
) -> float:
    """Mean delayed speed of cars 250-550 m ahead on the AV's current lane."""
    lane = int(sim.lane[av_i])
    dist = (x_delayed - sim.x[av_i]) % sim.cfg.road_length_m
    mask = (
        (lane_delayed == lane)
        & (np.arange(sim.cfg.n_cars) != av_i)
        & (dist >= ctrl.cloud_lookahead_min_m)
        & (dist <= ctrl.cloud_lookahead_max_m)
    )
    if np.any(mask):
        return float(np.mean(v_delayed[mask]))
    return float(sim.v[av_i])


class MultiLaneAVHook:
    """Acceleration hook used by MultiLaneSim for one controller."""

    def __init__(
        self,
        controller: str,
        tau_cloud_s: float = 2.0,
        ctrl_cfg: Optional[ControllerConfig] = None,
        resilient_cfg: Optional[ResilientConfig] = None,
    ) -> None:
        if controller not in MULTILANE_CONTROLLERS:
            raise ValueError(f"Unknown controller {controller!r}; expected one of {MULTILANE_CONTROLLERS}")
        self.controller = controller
        self.tau_cloud_s = tau_cloud_s
        self.ctrl_cfg = ctrl_cfg or ControllerConfig()
        self.resilient = (
            ResilientCloudController(resilient_cfg) if controller == "resilient_cloud" else None
        )
        self.buffer: Optional[_DelayBuffer] = None
        self.u_ema: Optional[np.ndarray] = None

    def __call__(self, sim: MultiLaneSim, a: np.ndarray) -> np.ndarray:
        if self.controller == "human":
            return a
        av_idx = np.where(sim.is_av)[0]
        if len(av_idx) == 0:
            return a

        if self.buffer is None:
            self.buffer = _DelayBuffer(sim, self.tau_cloud_s)
            self.u_ema = sim.v.copy()
        assert self.u_ema is not None
        x_delayed, v_delayed, lane_delayed = self.buffer.push_and_delayed(sim)

        gap, v_lead, _lead = sim.current_gaps()
        alpha = sim.cfg.dt / max(25.0, sim.cfg.dt)
        self.u_ema = (1.0 - alpha) * self.u_ema + alpha * v_lead

        v_down = np.array([
            _downstream_speed(sim, int(i), x_delayed, v_delayed, lane_delayed, self.ctrl_cfg)
            for i in av_idx
        ])

        if self.controller == "cloud_lookahead":
            a[av_idx] = cloud_lookahead_accel(
                sim.v[av_idx],
                gap[av_idx],
                v_lead[av_idx],
                self.u_ema[av_idx],
                v_down,
                self.ctrl_cfg,
            )
            return a

        obs = AVObservation(
            t=float(sim.t),
            dt=float(sim.cfg.dt),
            ids=sim.ids[av_idx],
            v=sim.v[av_idx],
            gap_front=gap[av_idx],
            v_lead=v_lead[av_idx],
            u_local=self.u_ema[av_idx],
            v_down=v_down,
            ctrl_cfg=self.ctrl_cfg,
        )
        a[av_idx] = self.resilient(obs)
        return a


@dataclass
class ControlledRun:
    result: MultiLaneResult
    controller: str
    penetration_rate: float
    n_av: int


def run_controlled_multilane(
    cfg: Optional[MultiLaneConfig] = None,
    controller: str = "human",
    penetration_rate: float = 0.1,
    tau_cloud_s: float = 2.0,
) -> MultiLaneResult:
    """Run the multi-lane corridor with a pluggable AV controller."""
    if controller not in MULTILANE_CONTROLLERS:
        raise ValueError(f"Unknown controller {controller!r}; expected one of {MULTILANE_CONTROLLERS}")
    cfg = cfg or MultiLaneConfig()
    hook = None if controller == "human" else MultiLaneAVHook(controller, tau_cloud_s=tau_cloud_s)
    sim = MultiLaneSim(cfg, controller=controller, accel_hook=hook)
    assign_avs(sim, controller, penetration_rate)
    result = sim.run()
    result.metrics["n_av"] = float(np.sum(sim.is_av))
    result.metrics["penetration_rate"] = float(penetration_rate)
    if hook is not None and hook.resilient is not None:
        result.metrics["cutin_detections"] = float(hook.resilient.cutin_detections)
        result.metrics["fleet_alerted"] = float(hook.resilient.fleet_alerted)
    return result
