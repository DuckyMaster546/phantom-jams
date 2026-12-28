"""Phase 5 Part 3C: open-road platoon replay behind real NGSIM US-101 leaders.

A real smoothed US-101 passenger-car trajectory is replayed as car 0 (the
leader) on a straight, open road. Twenty simulated followers drive behind it.
There is no ring and no wrap-around: every gap is a plain front-to-back
distance, and nothing ahead of the leader exists.

Followers
---------
* Human followers use the zero-delay IDM of ``phase2_sim/highway_env.py`` with
  whole per-driver (v0, T, s0, a_max, b) rows drawn from the calibrated bank
  ``results/phase5/idm_calibrated.json``, the same mild acceleration noise
  (0.08 m/s^2), the same safety shield, and the same integration step.
* AV followers reuse the exact controller functions from
  ``phase2_sim/controllers.py`` (FollowerStopper, Cloud Look-Ahead) and
  ``phase3_resilient/controllers.py`` (Resilient Cloud), with the same local
  reference-speed EMA (25 s) and the same 250-550 m downstream window.

Usage
-----
    python phase5_trajectories/open_road_replay.py
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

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
from phase5_trajectories import loader as ngsim  # noqa: E402
from phase5_trajectories.wave_validation import summarize_ci  # noqa: E402

DT_S = 0.1
CAR_LENGTH_M = 5.0
N_FOLLOWERS = 20
PREROLL_S = 10.0
HUMAN_NOISE_STD = 0.08
HARD_BRAKE_THRESHOLD = -2.0  # m/s^2, same as CorridorConfig.hard_brake_threshold
A_EMERGENCY_MIN = -6.0
A_MAX_PHYS = 2.5
U_EMA_TAU_S = 25.0
IDM_V0_MPS = 30.0
IDM_DELTA = 4.0

# Leader selection rule (fixed before looking at any replay result)
SELECT_PERIODS = (2, 3)
SELECT_LANES = (1, 2, 3, 4, 5)
MIN_DURATION_S = 50.0
MAX_MIN_SPEED_KMH = 15.0
MIN_SWING_KMH = 35.0
MAX_ABS_ACCEL_MPS2 = 4.0

AV_SLOTS = {0: (), 1: (5,), 2: (5, 12)}
DEFAULT_HUMAN_CI = -1  # extra job code: all-human old default drivers
CONDITIONS = (
    ("human", 0, "human", None),
    ("follower_stopper", 1, "follower_stopper", None),
    ("cloud_lookahead_tau0", 1, "cloud_lookahead", 0.0),
    ("cloud_lookahead_tau2", 1, "cloud_lookahead", 2.0),
    ("resilient_cloud_tau2", 1, "resilient_cloud", 2.0),
    ("follower_stopper", 2, "follower_stopper", None),
    ("cloud_lookahead_tau0", 2, "cloud_lookahead", 0.0),
    ("cloud_lookahead_tau2", 2, "cloud_lookahead", 2.0),
    ("resilient_cloud_tau2", 2, "resilient_cloud", 2.0),
)
N_SEEDS = 10
SEED_BASE = 1000

RESULTS_JSON = REPO_ROOT / "results" / "phase5" / "open_road_replay.json"
RESULTS_CSV = REPO_ROOT / "results" / "phase5" / "open_road_replay.csv"
FIGURE_PATH = HERE / "figures" / "open_road_replay.png"


# ------------------------------------------------------------------ leaders
@dataclass
class Leader:
    period: int
    vehicle_id: int
    lane: int
    start_time_ms: int
    t: np.ndarray
    x: np.ndarray  # smoothed front-bumper position (m)
    v: np.ndarray  # smoothed speed (m/s)
    a: np.ndarray  # smoothed acceleration (m/s^2)
    length_m: float

    @property
    def key(self) -> str:
        return f"p{self.period}_v{self.vehicle_id}_lane{self.lane}"

    def summary(self) -> dict:
        vk = self.v * MPS_TO_KMH
        return {
            "period": int(self.period),
            "vehicle_id": int(self.vehicle_id),
            "lane": int(self.lane),
            "duration_s": float(self.t[-1] - self.t[0]),
            "n_frames": int(len(self.t)),
            "min_speed_kmh": float(vk.min()),
            "max_speed_kmh": float(vk.max()),
            "speed_swing_kmh": float(vk.max() - vk.min()),
            "speed_std_kmh": float(vk.std()),
            "speed_drop_p90_p10_kmh": float(np.percentile(vk, 90) - np.percentile(vk, 10)),
            "start_speed_kmh": float(vk[0]),
            "min_accel_mps2": float(self.a.min()),
            "max_accel_mps2": float(self.a.max()),
            "length_m": float(self.length_m),
            "has_nan": bool(np.isnan(self.x).any() or np.isnan(self.v).any() or np.isnan(self.a).any()),
        }


def single_lane_runs(df: pd.DataFrame) -> list[dict]:
    """Split every car trajectory into maximal single-lane runs of consecutive 0.1 s frames."""
    runs = []
    for (p, vid), g in df.groupby(["period", "vehicle_id"], sort=True):
        g = g.sort_values("global_time")
        lanes = g["lane_id"].to_numpy()
        gt = g["global_time"].to_numpy()
        brk = np.r_[True, (lanes[1:] != lanes[:-1]) | (np.diff(gt) != 100)]
        rid = np.cumsum(brk)
        for r in np.unique(rid):
            s = g[rid == r]
            lane = int(s["lane_id"].iloc[0])
            if lane not in SELECT_LANES:
                continue
            v = s["v_smooth_mps"].to_numpy() * MPS_TO_KMH
            a = s["a_smooth_mps2"].to_numpy()
            runs.append(
                {
                    "period": int(p),
                    "vehicle_id": int(vid),
                    "lane": lane,
                    "start_time_ms": int(s["global_time"].iloc[0]),
                    "duration_s": float((s["global_time"].iloc[-1] - s["global_time"].iloc[0]) / 1000.0),
                    "min_speed_kmh": float(np.nanmin(v)),
                    "max_speed_kmh": float(np.nanmax(v)),
                    "speed_swing_kmh": float(np.nanmax(v) - np.nanmin(v)),
                    "min_accel_mps2": float(np.nanmin(a)),
                    "max_accel_mps2": float(np.nanmax(a)),
                    "nan_count": int(np.isnan(v).sum() + np.isnan(a).sum() + s["y_smooth_m"].isna().sum()),
                    "_frame": s,
                }
            )
    return runs


def eligible_runs(runs: list[dict]) -> list[dict]:
    out = []
    for r in runs:
        if r["period"] not in SELECT_PERIODS:
            continue
        if r["duration_s"] < MIN_DURATION_S:
            continue
        if not (r["min_speed_kmh"] < MAX_MIN_SPEED_KMH):
            continue
        if r["speed_swing_kmh"] < MIN_SWING_KMH:
            continue
        if r["nan_count"] > 0:
            continue
        if r["min_accel_mps2"] < -MAX_ABS_ACCEL_MPS2 or r["max_accel_mps2"] > MAX_ABS_ACCEL_MPS2:
            continue
        out.append(r)
    return out


def select_leaders(runs: list[dict]) -> list[dict]:
    """One leader per (period, lane) for periods 2 and 3: the eligible run with the
    largest speed swing (max - min smoothed speed). Ties: longer run, then lower
    vehicle id, then earlier start. A vehicle is used at most once."""
    elig = sorted(
        eligible_runs(runs),
        key=lambda r: (-r["speed_swing_kmh"], -r["duration_s"], r["period"], r["vehicle_id"], r["start_time_ms"]),
    )
    chosen: list[dict] = []
    used: set[tuple[int, int]] = set()
    for period in SELECT_PERIODS:
        for lane in SELECT_LANES:
            for r in elig:
                if r["period"] != period or r["lane"] != lane:
                    continue
                if (period, r["vehicle_id"]) in used:
                    continue
                chosen.append(r)
                used.add((period, r["vehicle_id"]))
                break
    return chosen


def load_selected_leaders(raw_path: Path = ngsim.DEFAULT_RAW) -> tuple[list[Leader], dict]:
    df, _ = ngsim.load_raw(raw_path)
    df = df[df["v_class"] == ngsim.PASSENGER_CAR_CLASS].copy()
    df = ngsim.add_kinematics(df)
    runs = single_lane_runs(df)
    leaders = []
    for r in select_leaders(runs):
        s = r["_frame"]
        t = (s["global_time"].to_numpy() - s["global_time"].iloc[0]) / 1000.0
        leaders.append(
            Leader(
                period=r["period"],
                vehicle_id=r["vehicle_id"],
                lane=r["lane"],
                start_time_ms=r["start_time_ms"],
                t=t.astype(float),
                x=s["y_smooth_m"].to_numpy(dtype=float),
                v=s["v_smooth_mps"].to_numpy(dtype=float),
                a=s["a_smooth_mps2"].to_numpy(dtype=float),
                length_m=float(s["length_m"].iloc[0]),
            )
        )
    info = {
        "single_lane_mainline_runs": len(runs),
        "eligible_runs": len(eligible_runs(runs)),
    }
    return leaders, info


# ------------------------------------------------------------------ platoon
def equilibrium_gap(v: float, T: float, s0: float, v0: float = IDM_V0_MPS, delta: float = IDM_DELTA) -> float:
    """Bumper-to-bumper gap where IDM acceleration is zero at speed v behind a leader at speed v."""
    free = 1.0 - (max(v, 0.0) / v0) ** delta
    if free <= 1e-9:
        return float("inf")
    return float((s0 + max(v, 0.0) * T) / np.sqrt(free))


@dataclass
class PlatoonResult:
    condition: str
    n_av: int
    av_slots: tuple
    seed: int
    leader_key: str
    metrics: dict
    per_car_speed_std_kmh: np.ndarray
    preroll_max_speed_change_mps: float
    per_car_drop_kmh: Optional[np.ndarray] = None
    per_car_swing_kmh: Optional[np.ndarray] = None
    v_hist: Optional[np.ndarray] = None
    x_hist: Optional[np.ndarray] = None
    n_pre: int = 0


def simulate_platoon(
    leader: Leader,
    seed: int,
    condition: str = "human",
    n_av: int = 0,
    controller: str = "human",
    tau_cloud_s: Optional[float] = None,
    bank: Optional[np.ndarray] = None,
    preroll_s: float = PREROLL_S,
    human_noise_std: float = HUMAN_NOISE_STD,
    record: bool = False,
    ctrl_cfg: Optional[ControllerConfig] = None,
    driver_params: str = "calibrated",
) -> PlatoonResult:
    """Replay ``leader`` as car 0 with 20 followers on a straight open road.

    Timeline: ``n_pre`` pre-roll steps where the leader drives at its constant
    starting speed v(0), followed by the recorded leader trajectory (t >= 0).
    Only t >= 0 is scored. Followers start at the IDM equilibrium gap for v(0)
    and their own driver parameters, all at speed v(0).
    """
    ctrl_cfg = ctrl_cfg or ControllerConfig()
    rng = np.random.default_rng(seed)
    n = N_FOLLOWERS
    if driver_params == "calibrated":
        bank = load_calibrated_driver_bank() if bank is None else bank
        drawn = bank[rng.integers(0, len(bank), size=n)]
        params = DriverParams(
            v0=drawn[:, 0].copy(), T=drawn[:, 1].copy(), s0=drawn[:, 2].copy(),
            a_max=drawn[:, 3].copy(), b=drawn[:, 4].copy(), delta=IDM_DELTA,
        )
    elif driver_params == "default":
        # Same old hand-picked distributions as highway_env.sample_driver_params.
        params = DriverParams(
            v0=np.clip(rng.normal(30.0, 2.0, n), 24.0, 36.0),
            T=np.clip(rng.normal(1.00, 0.12, n), 0.72, 1.40),
            s0=np.full(n, 2.0),
            a_max=np.clip(rng.normal(0.65, 0.08, n), 0.48, 0.95),
            b=np.clip(rng.normal(1.60, 0.15, n), 1.20, 2.20),
            delta=IDM_DELTA,
        )
    else:
        raise ValueError(f"unknown driver_params {driver_params!r}")

    slots = AV_SLOTS[n_av] if controller != "human" else ()
    is_av = np.zeros(n, dtype=bool)
    for s in slots:
        is_av[s - 1] = True  # follower array index = platoon slot - 1
    av_idx = np.where(is_av)[0]

    n_pre = int(round(preroll_s / DT_S))
    v_start = float(max(leader.v[0], 0.0))
    pre_x = leader.x[0] - v_start * DT_S * np.arange(n_pre, 0, -1)
    lx = np.concatenate([pre_x, leader.x])
    lv = np.concatenate([np.full(n_pre, v_start), np.maximum(leader.v, 0.0)])
    n_points = len(lx)

    # Followers behind the leader at equilibrium spacing for v(0).
    x = np.zeros(n)
    front_x = lx[0]
    front_len = leader.length_m
    for i in range(n):
        gap_eq = equilibrium_gap(v_start, params.T[i], params.s0[i], params.v0[i])
        x[i] = front_x - front_len - gap_eq
        front_x = x[i]
        front_len = CAR_LENGTH_M
    v = np.full(n, v_start)
    v_init = v.copy()
    lengths_front = np.r_[leader.length_m, np.full(n - 1, CAR_LENGTH_M)]

    u_ema = np.full(n, v_start)
    ema_alpha = DT_S / max(U_EMA_TAU_S, DT_S)
    delay_steps = int(round((0.0 if tau_cloud_s is None else float(tau_cloud_s)) / DT_S))

    hist_x = [np.r_[lx[0], x]]
    hist_v = [np.r_[lv[0], v]]
    resilient = ResilientCloudController() if controller == "resilient_cloud" else None

    av_mask = np.zeros(n, dtype=bool)
    if len(av_idx) > 0 and controller != "human":
        av_mask[av_idx] = True
    human_mask = ~av_mask

    hard_brakes = 0
    hard_brakes_shield = 0
    hard_brakes_non_shield = 0
    hard_brakes_human = 0
    hard_brakes_av = 0
    hard_brakes_human_non_shield = 0
    hard_brakes_av_non_shield = 0
    was_hard = np.zeros(n, dtype=bool)
    min_gap = float("inf")
    collisions = 0
    shield_hits = 0
    shield_overrides_human = 0
    shield_overrides_av = 0
    scored_steps = 0
    cloud_hits = 0
    cloud_checks = 0
    preroll_change = 0.0

    for k in range(n_points - 1):
        scored = k >= n_pre
        front_x_arr = np.r_[lx[k], x[:-1]]
        front_v = np.r_[lv[k], v[:-1]]
        gap = front_x_arr - lengths_front - x  # straight road: no modulo

        if scored:
            gmin = float(gap.min())
            min_gap = min(min_gap, gmin)
            if gmin <= 0.0:
                collisions += int(np.sum(gap <= 0.0))

        u_ema = np.clip((1.0 - ema_alpha) * u_ema + ema_alpha * front_v, 0.85 * IDM_V0_MPS, 1.10 * IDM_V0_MPS)

        a = idm_accel(v, gap, front_v, params)
        if human_noise_std > 0.0:
            a = a + rng.normal(0.0, human_noise_std, n)

        # AVs drive as ordinary calibrated humans during the pre-roll, so every
        # condition starts the scored window from the same smooth equilibrium.
        # The AV controller takes over at t = 0.
        if len(av_idx) > 0 and controller != "human" and k >= n_pre:
            if controller == "follower_stopper":
                a[av_idx] = follower_stopper_accel(v[av_idx], gap[av_idx], front_v[av_idx], u_ema[av_idx], ctrl_cfg)
            elif controller in ("cloud_lookahead", "resilient_cloud"):
                d = max(0, k - delay_steps)
                xd, vd = hist_x[d], hist_v[d]
                v_down = np.empty(len(av_idx))
                for j, i in enumerate(av_idx):
                    dist = xd - x[i]  # straight road: plain distance ahead, no wrap-around
                    mask = (dist >= ctrl_cfg.cloud_lookahead_min_m) & (dist <= ctrl_cfg.cloud_lookahead_max_m)
                    cloud_checks += 1
                    if np.any(mask):
                        v_down[j] = float(np.mean(vd[mask]))
                        cloud_hits += 1
                    else:
                        v_down[j] = u_ema[i]
                if controller == "cloud_lookahead":
                    a[av_idx] = cloud_lookahead_accel(
                        v[av_idx], gap[av_idx], front_v[av_idx], u_ema[av_idx], v_down, ctrl_cfg
                    )
                else:
                    obs = AVObservation(
                        t=(k - n_pre) * DT_S, dt=DT_S, ids=av_idx + 1, v=v[av_idx], gap_front=gap[av_idx],
                        v_lead=front_v[av_idx], u_local=u_ema[av_idx], v_down=v_down, ctrl_cfg=ctrl_cfg,
                    )
                    a[av_idx] = resilient(obs)
            else:
                raise ValueError(f"unknown controller {controller!r}")

        a_raw = a
        a = apply_safety_shield(a, v, gap, front_v, DT_S, A_EMERGENCY_MIN, A_MAX_PHYS)
        if scored:
            scored_steps += 1
            shield_hits += int(np.sum(a < a_raw - 1e-9))
            # True braking override by safety shield (excludes positive-accel cap at A_MAX_PHYS)
            shield_override = a < np.minimum(a_raw, A_MAX_PHYS) - 1e-9
            shield_overrides_human += int(np.sum(shield_override & human_mask))
            shield_overrides_av += int(np.sum(shield_override & av_mask))
            is_hb = a < HARD_BRAKE_THRESHOLD
            hb_onset = is_hb & ~was_hard
            hard_brakes += int(np.sum(hb_onset))
            hard_brakes_shield += int(np.sum(hb_onset & shield_override))
            hard_brakes_non_shield += int(np.sum(hb_onset & ~shield_override))
            hard_brakes_human += int(np.sum(hb_onset & human_mask))
            hard_brakes_av += int(np.sum(hb_onset & av_mask))
            hard_brakes_human_non_shield += int(np.sum(hb_onset & ~shield_override & human_mask))
            hard_brakes_av_non_shield += int(np.sum(hb_onset & ~shield_override & av_mask))
            was_hard = is_hb

        v_next = np.maximum(0.0, v + a * DT_S)
        x = x + 0.5 * (v + v_next) * DT_S  # straight road: no wrap-around
        v = v_next
        if k + 1 <= n_pre:
            preroll_change = max(preroll_change, float(np.max(np.abs(v - v_init))))
        hist_x.append(np.r_[lx[k + 1], x])
        hist_v.append(np.r_[lv[k + 1], v])

    v_all = np.asarray(hist_v)
    x_all = np.asarray(hist_x)
    vs = v_all[n_pre:] * MPS_TO_KMH

    per_car_std = vs.std(axis=0)
    per_car_drop = np.percentile(vs, 90, axis=0) - np.percentile(vs, 10, axis=0)
    lead_std, lead_drop = float(per_car_std[0]), float(per_car_drop[0])

    def ratio(num: float, den: float) -> float:
        return float(num / den) if den > 0 else float("nan")

    metrics = {
        "leader_speed_std_kmh": lead_std,
        "tail_speed_std_kmh": float(per_car_std[-1]),
        "tail5_speed_std_kmh": float(per_car_std[-5:].mean()),
        "amp_std_ratio_tail": ratio(per_car_std[-1], lead_std),
        "amp_std_ratio_tail5": ratio(per_car_std[-5:].mean(), lead_std),
        "leader_speed_drop_kmh": lead_drop,
        "tail_speed_drop_kmh": float(per_car_drop[-1]),
        "amp_drop_ratio_tail": ratio(per_car_drop[-1], lead_drop),
        "amp_drop_ratio_tail5": ratio(per_car_drop[-5:].mean(), lead_drop),
        "platoon_mean_speed_std_kmh": float(per_car_std[1:].mean()),
        "platoon_mean_speed_kmh": float(vs[:, 1:].mean()),
        "hard_brake_events": float(hard_brakes),
        "collisions": float(collisions),
        "min_gap_m": float(min_gap),
        "safety_shield_activations": float(shield_hits),
        "shield_overrides_total": float(shield_overrides_human + shield_overrides_av),
        "shield_overrides_human": float(shield_overrides_human),
        "shield_overrides_av": float(shield_overrides_av),
        "shield_override_rate_per_car_min": float(
            (shield_overrides_human + shield_overrides_av) / max(n * scored_steps * DT_S / 60.0, 1e-9)
        ),
        "shield_override_rate_human_per_car_min": float(
            shield_overrides_human / (int(np.sum(human_mask)) * scored_steps * DT_S / 60.0)
        ) if int(np.sum(human_mask)) > 0 and scored_steps > 0 else float("nan"),
        "shield_override_rate_av_per_car_min": float(
            shield_overrides_av / (int(np.sum(av_mask)) * scored_steps * DT_S / 60.0)
        ) if int(np.sum(av_mask)) > 0 and scored_steps > 0 else float("nan"),
        "hard_brake_events_shield": float(hard_brakes_shield),
        "hard_brake_events_non_shield": float(hard_brakes_non_shield),
        "hard_brake_events_human": float(hard_brakes_human),
        "hard_brake_events_av": float(hard_brakes_av),
        "hard_brake_events_human_non_shield": float(hard_brakes_human_non_shield),
        "hard_brake_events_av_non_shield": float(hard_brakes_av_non_shield),
        "cloud_window_hit_fraction": float(cloud_hits / cloud_checks) if cloud_checks else float("nan"),
        "resilient_cutin_detections": float(resilient.cutin_detections) if resilient is not None else 0.0,
        "scored_duration_s": float((len(vs) - 1) * DT_S),
    }
    return PlatoonResult(
        condition=condition, n_av=len(slots), av_slots=tuple(slots), seed=seed, leader_key=leader.key,
        metrics=metrics, per_car_speed_std_kmh=per_car_std, preroll_max_speed_change_mps=preroll_change,
        per_car_drop_kmh=per_car_drop,
        per_car_swing_kmh=vs.max(axis=0) - vs.min(axis=0),
        v_hist=v_all if record else None, x_hist=x_all if record else None, n_pre=n_pre,
    )


# ------------------------------------------------------------------ benchmark
SUMMARY_METRICS = (
    "amp_std_ratio_tail",
    "amp_std_ratio_tail5",
    "amp_drop_ratio_tail",
    "amp_drop_ratio_tail5",
    "tail_speed_std_kmh",
    "tail5_speed_std_kmh",
    "platoon_mean_speed_std_kmh",
    "platoon_mean_speed_kmh",
    "hard_brake_events",
    "collisions",
    "min_gap_m",
    "safety_shield_activations",
    "cloud_window_hit_fraction",
    "resilient_cutin_detections",
)
PAIRED_METRICS = (
    "amp_std_ratio_tail",
    "amp_std_ratio_tail5",
    "amp_drop_ratio_tail",
    "platoon_mean_speed_std_kmh",
    "hard_brake_events",
)

_LEADERS: dict = {}


def _init_worker(leaders: list[Leader], chains: Optional[list] = None) -> None:
    _LEADERS["leaders"] = leaders
    _LEADERS["chains"] = chains
    load_calibrated_driver_bank()


def _depth_window_profiles(li: int, res: PlatoonResult) -> dict:
    """Simulated car c stats on the same time window used for real depth c."""
    out: dict = {}
    chains = _LEADERS.get("chains")
    if not chains:
        return out
    ch = chains[li]
    v = res.v_hist[res.n_pre :] * MPS_TO_KMH
    for c, (w0, w1) in enumerate(ch["depth_windows_s"]):
        i0, i1 = int(round(w0 * 10)), int(round(w1 * 10))
        st = profile_stats(v[i0 : i1 + 1])
        out[f"depth{c}_speed_std_kmh"] = float(st["std"][c])
        out[f"depth{c}_speed_drop_kmh"] = float(st["drop"][c])
        out[f"depth{c}_speed_swing_kmh"] = float(st["swing"][c])
        out[f"depth{c}_leader_speed_std_kmh"] = float(st["std"][0])
        out[f"depth{c}_leader_speed_drop_kmh"] = float(st["drop"][0])
        out[f"depth{c}_leader_speed_swing_kmh"] = float(st["swing"][0])
    return out


def _run_job(job: tuple) -> dict:
    li, draw, ci = job
    leader = _LEADERS["leaders"][li]
    if ci == DEFAULT_HUMAN_CI:
        name, n_av, ctrl, tau, dp = "default_human", 0, "human", None, "default"
    else:
        name, n_av, ctrl, tau = CONDITIONS[ci]
        dp = "calibrated"
    seed = SEED_BASE + 100 * li + draw
    res = simulate_platoon(leader, seed, name, n_av, ctrl, tau, driver_params=dp, record=True)
    row_extra = _depth_window_profiles(li, res)
    row = {
        "leader_index": li,
        "leader": leader.key,
        "period": leader.period,
        "vehicle_id": leader.vehicle_id,
        "lane": leader.lane,
        "draw": draw,
        "seed": seed,
        "condition": name,
        "n_av": res.n_av,
        "av_slots": "+".join(str(s) for s in res.av_slots),
        "tau_cloud_s": tau,
        "preroll_max_speed_change_mps": res.preroll_max_speed_change_mps,
        "driver_params": dp,
    }
    row.update(res.metrics)
    row.update(row_extra)
    for c in range(N_FOLLOWERS + 1):
        row[f"car{c}_speed_std_kmh"] = float(res.per_car_speed_std_kmh[c])
        row[f"car{c}_speed_drop_kmh"] = float(res.per_car_drop_kmh[c])
        row[f"car{c}_speed_swing_kmh"] = float(res.per_car_swing_kmh[c])
    return row


def condition_label(name: str, n_av: int) -> str:
    if n_av == 0:
        return "All-human (0 AV)"
    pretty = {
        "follower_stopper": "FollowerStopper",
        "cloud_lookahead_tau0": "Cloud Look-Ahead (tau=0 s)",
        "cloud_lookahead_tau2": "Cloud Look-Ahead (tau=2 s)",
        "resilient_cloud_tau2": "Resilient Cloud (tau=2 s)",
    }[name]
    return f"{n_av} AV {pretty}"


def aggregate(df: pd.DataFrame) -> list[dict]:
    """Mean and 95% CI per condition.

    Primary CI ("leader"): average the paired seeds within each leader, then take
    the 95% Student-t CI across the 10 leaders. Also stored: the CI across all
    individual replays ("replay").
    """
    out = []
    base = df[df["condition"] == "human"].set_index(["leader_index", "draw"])
    for name, n_av, ctrl, tau in CONDITIONS:
        sub = df[(df["condition"] == name) & (df["n_av"] == (0 if ctrl == "human" else n_av))]
        row = {
            "condition": name,
            "label": condition_label(name, 0 if ctrl == "human" else n_av),
            "n_av": 0 if ctrl == "human" else n_av,
            "av_slots": list(AV_SLOTS[0 if ctrl == "human" else n_av]),
            "tau_cloud_s": tau,
            "n_replays": int(len(sub)),
            "n_leaders": int(sub["leader_index"].nunique()),
        }
        per_leader = sub.groupby("leader_index")
        for m in SUMMARY_METRICS:
            row[m] = summarize_ci(per_leader[m].mean().tolist())
            row[m + "_replay_ci"] = summarize_ci(sub[m].tolist())
        row["per_car_speed_std_kmh_mean"] = [
            float(per_leader[f"car{c}_speed_std_kmh"].mean().mean()) for c in range(N_FOLLOWERS + 1)
        ]
        row["collisions_total"] = float(sub["collisions"].sum())
        row["replays_with_collision"] = int((sub["collisions"] > 0).sum())
        row["min_gap_over_all_replays_m"] = float(sub["min_gap_m"].min())
        if ctrl != "human":
            s = sub.set_index(["leader_index", "draw"])
            paired = {}
            for m in PAIRED_METRICS:
                diff = (s[m] - base[m]).groupby(level=0).mean()
                paired[m] = summarize_ci(diff.tolist())
                bh = base[m].groupby(level=0).mean()
                paired[m + "_pct_change"] = float(100.0 * diff.mean() / bh.mean()) if bh.mean() != 0 else float("nan")
            row["paired_diff_vs_human"] = paired
        out.append(row)
    return out


def leader_breakdown(df: pd.DataFrame) -> list[dict]:
    rows = []
    for (li, name, n_av), sub in df.groupby(["leader_index", "condition", "n_av"], sort=True):
        rows.append({
            "leader": sub["leader"].iloc[0],
            "condition": name,
            "n_av": int(n_av),
            "amp_std_ratio_tail": float(sub["amp_std_ratio_tail"].mean()),
            "amp_std_ratio_tail5": float(sub["amp_std_ratio_tail5"].mean()),
            "hard_brake_events": float(sub["hard_brake_events"].mean()),
            "collisions": float(sub["collisions"].sum()),
        })
    return rows


# ------------------------------------------------------------------ figure
STYLE = {
    ("human", 0): ("#222222", "-", "o"),
    ("follower_stopper", 1): ("#1f77b4", "-", "s"),
    ("cloud_lookahead_tau0", 1): ("#2ca02c", "-", "^"),
    ("cloud_lookahead_tau2", 1): ("#ff7f0e", "-", "D"),
    ("resilient_cloud_tau2", 1): ("#d62728", "-", "v"),
    ("follower_stopper", 2): ("#1f77b4", "--", "s"),
    ("cloud_lookahead_tau0", 2): ("#2ca02c", "--", "^"),
    ("cloud_lookahead_tau2", 2): ("#ff7f0e", "--", "D"),
    ("resilient_cloud_tau2", 2): ("#d62728", "--", "v"),
}




def verdict_text(at_tail: dict, full: dict) -> dict:
    """Plain verdict computed from the diagnosis numbers (no hand-typed values)."""
    d = at_tail["drop"]
    sd = at_tail["std"]
    ring = 65.2 / 30.6
    cal_ratio = d["calibrated_over_real"]
    mostly_ring = cal_ratio < 1.0 + 0.5 * (ring - 1.0)
    text = (
        f"On the open straight road, at the deepest real follower behind each leader, calibrated IDM followers have "
        f"{cal_ratio:.2f}x the speed-drop amplitude of the real US-101 followers ({d['calibrated_mean_kmh']:.1f} vs "
        f"{d['real_mean_kmh']:.1f} km/h) and {sd['calibrated_over_real']:.2f}x their speed std "
        f"({sd['calibrated_mean_kmh']:.1f} vs {sd['real_mean_kmh']:.1f} km/h). Old default followers have "
        f"{d['default_over_real']:.2f}x the real speed-drop amplitude and {sd['default_over_real']:.2f}x the real speed std. "
        f"On the 3,600 s ring the calibrated speed drop was {ring:.2f}x the real one (65.2 vs 30.6 km/h). "
    )
    if mostly_ring:
        text += (
            "The 2x amplitude overshoot is mostly a ring-geometry effect: on the open road it shrinks to a modest "
            "overshoot. A smaller driver-model part remains, because calibrated followers still swing somewhat more than "
            "real followers, and old default followers swing more than calibrated ones. On the ring, waves keep going "
            "around and passing through the same cars again, so small extra swings can build up over time."
        )
        label = "mostly ring-geometry effect, with a smaller driver-model part"
    else:
        text += (
            "The overshoot persists on the open road, so it is mainly a driver-model effect."
        )
        label = "mainly driver-model effect"
    return {"label": label, "text": text}



def summarize_default_human(df: pd.DataFrame) -> dict:
    sub = df[df["condition"] == "default_human"]
    per_leader = sub.groupby("leader_index")
    row = {"condition": "default_human", "label": "All-human, old default drivers (0 AV)", "n_replays": int(len(sub))}
    for m in SUMMARY_METRICS:
        row[m] = summarize_ci(per_leader[m].mean().tolist())
    for m in ("std", "drop", "swing"):
        row[f"per_car_speed_{m}_kmh_mean"] = [
            float(per_leader[f"car{c}_speed_{m}_kmh"].mean().mean()) for c in range(N_FOLLOWERS + 1)
        ]
    row["collisions_total"] = float(sub["collisions"].sum())
    row["min_gap_over_all_replays_m"] = float(sub["min_gap_m"].min())
    return row


def amplitude_diagnosis(df: pd.DataFrame, chains: list[dict], n_seeds: int) -> dict:
    """Real US-101 followers vs calibrated IDM vs old default IDM amplitude profiles."""
    cal = df[df["condition"] == "human"]
    dfl = df[df["condition"] == "default_human"]
    per_leader = []
    depth_rows: dict[int, list] = {}
    for li, ch in enumerate(chains):
        k = ch["k_followers"]
        ids = ch["follower_ids"]
        entry = {
            "leader": ch["leader"],
            "k_followers": k,
            "follower_ids": ids,
            "stop_reason": ch["stop_reason"],
            "common_window_s": ch["common_window_s"],
            "common_window_duration_s": ch["common_window_duration_s"],
            "depths": [],
        }
        for c in range(k + 1):
            w0, w1 = ch["depth_windows_s"][c]
            times = ch["t0"] + np.arange(int(round(w0 * 10)), int(round(w1 * 10)) + 1) * 100
            chain_ids = [ch["leader_vehicle_id"]] + ids
            real = np.stack(
                [ch["series_by_id"][v].loc[times, "v_smooth_mps"].to_numpy(dtype=float) * MPS_TO_KMH for v in chain_ids[: c + 1]],
                axis=1,
            )
            rs = profile_stats(real)
            d = {
                "depth": c,
                "window_s": [w0, w1],
                "window_duration_s": float(w1 - w0),
            }
            for m in ("std", "drop", "swing"):
                d[f"real_{m}_kmh"] = float(rs[m][c])
                d[f"leader_{m}_kmh"] = float(rs[m][0])
                for label, sub in (("calibrated", cal), ("default", dfl)):
                    s = sub[sub["leader_index"] == li]
                    d[f"{label}_{m}_kmh"] = float(s[f"depth{c}_speed_{m}_kmh"].mean())
            entry["depths"].append(d)
            if c >= 1:
                depth_rows.setdefault(c, []).append((li, d))
        # full-window simulated profiles, cars 0..20
        for label, sub in (("calibrated", cal), ("default", dfl)):
            s = sub[sub["leader_index"] == li]
            for m in ("std", "drop", "swing"):
                entry[f"{label}_full_profile_{m}_kmh"] = [
                    float(s[f"car{c}_speed_{m}_kmh"].mean()) for c in range(N_FOLLOWERS + 1)
                ]
            entry[f"{label}_hard_brake_events"] = float(s["hard_brake_events"].mean())
            entry[f"{label}_collisions"] = float(s["collisions"].sum())
            entry[f"{label}_min_gap_m"] = float(s["min_gap_m"].min())
        per_leader.append(entry)

    with_chain = [e for e in per_leader if e["k_followers"] >= 1]

    def pooled(entries_at_depth: list[dict], m: str) -> dict:
        real = sum(d[f"real_{m}_kmh"] for d in entries_at_depth)
        cal_ = sum(d[f"calibrated_{m}_kmh"] for d in entries_at_depth)
        def_ = sum(d[f"default_{m}_kmh"] for d in entries_at_depth)
        lead = sum(d[f"leader_{m}_kmh"] for d in entries_at_depth)
        return {
            "n_leaders": len(entries_at_depth),
            "real_mean_kmh": real / len(entries_at_depth),
            "calibrated_mean_kmh": cal_ / len(entries_at_depth),
            "default_mean_kmh": def_ / len(entries_at_depth),
            "leader_mean_kmh": lead / len(entries_at_depth),
            "real_over_leader": real / lead,
            "calibrated_over_leader": cal_ / lead,
            "default_over_leader": def_ / lead,
            "calibrated_over_real": cal_ / real,
            "default_over_real": def_ / real,
        }

    by_depth = []
    for c in sorted(depth_rows):
        ds = [d for _, d in depth_rows[c]]
        by_depth.append({"depth": c, **{m: pooled(ds, m) for m in ("std", "drop", "swing")}})

    tail = [e["depths"][e["k_followers"]] for e in with_chain]
    at_tail = {m: pooled(tail, m) for m in ("std", "drop", "swing")}
    # paired across leaders: calibrated / real and default / real at each leader's deepest real follower
    ratios = {}
    for m in ("std", "drop", "swing"):
        ratios[m] = {
            "calibrated_over_real": summarize_ci([d[f"calibrated_{m}_kmh"] / d[f"real_{m}_kmh"] for d in tail]),
            "default_over_real": summarize_ci([d[f"default_{m}_kmh"] / d[f"real_{m}_kmh"] for d in tail]),
        }
    all_depths = [d for c in depth_rows for _, d in depth_rows[c]]
    at_all = {m: pooled(all_depths, m) for m in ("std", "drop", "swing")}

    # Full 20-car tail, full leader window
    full = {}
    for m in ("std", "drop", "swing"):
        vals = {}
        for label in ("calibrated", "default"):
            tail20 = np.array([e[f"{label}_full_profile_{m}_kmh"][N_FOLLOWERS] for e in per_leader])
            lead0 = np.array([e[f"{label}_full_profile_{m}_kmh"][0] for e in per_leader])
            vals[label] = {
                "tail20_mean_kmh": float(tail20.mean()),
                "leader_mean_kmh": float(lead0.mean()),
                "tail20_over_leader": float(tail20.sum() / lead0.sum()),
            }
        vals["default_over_calibrated_tail20"] = float(
            sum(e["default_full_profile_" + m + "_kmh"][N_FOLLOWERS] for e in per_leader)
            / sum(e["calibrated_full_profile_" + m + "_kmh"][N_FOLLOWERS] for e in per_leader)
        )
        full[m] = vals

    return {
        "question": (
            "PR #22 found that on the 3,600 s ring, calibrated drivers overshoot real US-101 wave amplitude by about 2x "
            "(speed drop 65.2 vs 30.6 km/h, speed std 22.9 vs 11.7 km/h). Does that overshoot also appear when the same "
            "drivers follow the same real leaders on an open straight road?"
        ),
        "real_chain_rule": (
            "Behind each selected leader, follow the NGSIM preceding links backward: the next car is the vehicle whose "
            "preceding field is the current car, in the same lane and period, inside the leader's time window. Stop if there "
            "is none, if it is not a passenger car, or if the longest unbroken 0.1 s window shared by the leader and all "
            "chain cars would drop below 30 s. At each depth c, cars 0..c are measured on the window shared by cars 0..c, "
            "and the simulated platoons are measured on that same window."
        ),
        "k_followers_by_leader": {e["leader"]: e["k_followers"] for e in per_leader},
        "per_leader": per_leader,
        "by_depth": by_depth,
        "at_deepest_real_follower": at_tail,
        "at_deepest_real_follower_per_leader_ratios": ratios,
        "pooled_over_all_depths": at_all,
        "full_window_tail20": full,
        "verdict": verdict_text(at_tail, full),
        "ring_reference_pr22": {
            "speed_drop_kmh": {"real_period3": 30.6, "calibrated_long_window": 65.2, "default_long_window": 89.9},
            "speed_std_kmh": {"real_period3": 11.7, "calibrated_long_window": 22.9, "default_long_window": 33.7},
            "note": "Space-time grid metrics from Milestone 3A, long window t in [200, 3600] s.",
        },
    }



def plot_amplitude_diagnosis(ax, diagnosis: dict) -> None:
    """Panel D: speed-drop amplitude by car index, real followers vs calibrated vs old default.

    Solid lines: full leader window, simulated cars 0..20 (mean over leaders).
    Markers: at each real depth c, the mean over leaders that have at least c real
    followers, measured on the window shared by cars 0..c.
    """
    per_leader = diagnosis["per_leader"]
    cars = np.arange(N_FOLLOWERS + 1)
    for label, color, name in (
        ("calibrated", "#1f77b4", "Calibrated IDM followers (sim)"),
        ("default", "#d62728", "Old default IDM followers (sim)"),
    ):
        prof = np.mean([e[f"{label}_full_profile_drop_kmh"] for e in per_leader], axis=0)
        ax.plot(cars, prof, color=color, lw=2.2, label=name + ", full leader window")
    # depth-matched comparison
    depths = [0] + [r["depth"] for r in diagnosis["by_depth"]]
    real_vals, cal_vals, def_vals, ns = [], [], [], []
    for c in depths:
        ds = [e["depths"][c] for e in per_leader if e["k_followers"] >= c]
        real_vals.append(np.mean([d["real_drop_kmh"] for d in ds]))
        cal_vals.append(np.mean([d["calibrated_drop_kmh"] for d in ds]))
        def_vals.append(np.mean([d["default_drop_kmh"] for d in ds]))
        ns.append(len(ds))
    ax.plot(depths, real_vals, color="black", marker="o", ms=6, lw=1.6, label="Real US-101 followers, matched windows")
    ax.plot(depths, cal_vals, color="#1f77b4", marker="s", ms=6, lw=0, ls="none", label="Calibrated IDM, matched windows")
    ax.plot(depths, def_vals, color="#d62728", marker="^", ms=6, lw=0, ls="none", label="Old default IDM, matched windows")
    for c, y, n in zip(depths, real_vals, ns):
        if c in (2, 6, 10) or c == depths[-1]:
            ax.annotate(f"n={n}", (c, y), textcoords="offset points", xytext=(0, -14), ha="center", fontsize=7, color="0.3")
    ax.set_xlabel("Car index (0 = real US-101 leader)")
    ax.set_ylabel("Speed-drop amplitude p90 − p10 (km/h)")
    ax.set_title("(D) Amplitude by car: real followers vs calibrated vs old default", fontsize=11)
    ax.set_xticks(range(0, 21, 2))
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="best", framealpha=0.9)


def make_figure(
    summary: list[dict], n_leaders: int, n_seeds: int, out_path: Path = FIGURE_PATH, diagnosis: Optional[dict] = None
) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(16, 12.5))
    ax_a, ax_b, ax_c, ax_d = axes.ravel()
    cars = np.arange(N_FOLLOWERS + 1)
    for row in summary:
        key = (row["condition"], row["n_av"])
        color, ls, mk = STYLE[key]
        prof = np.asarray(row["per_car_speed_std_kmh_mean"])
        # Cloud and Resilient lines sit almost on top of FollowerStopper; draw them thinner.
        lw = 2.6 if row["condition"] in ("human", "follower_stopper") else 1.4
        ax_a.plot(cars, prof, color=color, ls=ls, marker=mk, ms=4, lw=lw, label=row["label"], alpha=0.9)
    for slot in (5, 12):
        ax_a.axvline(slot, color="0.6", lw=0.8, ls=":")
    ymax = ax_a.get_ylim()[1]
    ax_a.text(5, ymax * 0.98, " AV slot 5", fontsize=8, color="0.35", va="top")
    ax_a.text(12, ymax * 0.98, " AV slot 12", fontsize=8, color="0.35", va="top")
    ax_a.set_xlabel("Car in platoon (0 = real US-101 leader, 20 = last car)")
    ax_a.set_ylabel("Speed std of that car over the replay (km/h)")
    ax_a.set_title("(A) How much each car's speed swings", fontsize=11)
    ax_a.set_xticks(range(0, 21, 2))
    ax_a.grid(alpha=0.3)
    handles, labels_a = ax_a.get_legend_handles_labels()
    fig.legend(handles, labels_a, fontsize=8, loc="lower center", ncol=5, framealpha=0.9, bbox_to_anchor=(0.5, 0.0))

    labels = [r["label"].replace(" (", "\n(").replace(" AV ", " AV\n") for r in summary]
    xpos = np.arange(len(summary))
    colors = [STYLE[(r["condition"], r["n_av"])][0] for r in summary]
    hatches = ["" if r["n_av"] < 2 else "//" for r in summary]

    def bars(ax, metric, ylabel, title):
        means = [r[metric]["mean"] for r in summary]
        errs = [r[metric]["ci95_half"] for r in summary]
        b = ax.bar(xpos, means, yerr=errs, capsize=3, color=colors, alpha=0.85, edgecolor="black", lw=0.5)
        for patch, h in zip(b, hatches):
            patch.set_hatch(h)
        ax.set_xticks(xpos)
        ax.set_xticklabels(labels, rotation=40, ha="right", fontsize=8)
        ax.set_ylabel(ylabel)
        ax.set_title(title, fontsize=11)
        ax.grid(axis="y", alpha=0.3)
        top = max(m + e for m, e in zip(means, errs))
        ax.set_ylim(0, top * 1.18)
        for i, (m, e) in enumerate(zip(means, errs)):
            ax.text(i, m + e + top * 0.02, f"{m:.2f}" if m < 10 else f"{m:.0f}", ha="center", fontsize=8)

    bars(ax_b, "amp_std_ratio_tail5", "Last 5 cars' speed std / leader speed std", "(B) Oscillation reaching the tail")
    ax_b.set_xlabel("Below 1: the tail swings less than the leader (damped)", fontsize=9)
    bars(ax_c, "hard_brake_events", "Hard brakes per replay (a < -2 m/s²)", "(C) Hard braking in the 20 followers")

    fig.suptitle(
        f"Open-road replay: 20 simulated followers behind {n_leaders} real US-101 stop-and-go leaders "
        f"({n_seeds} paired driver draws each). Bars: mean, error bars: 95% CI across leaders.",
        fontsize=11,
    )
    if diagnosis is not None:
        plot_amplitude_diagnosis(ax_d, diagnosis)
    else:
        ax_d.axis("off")

    fig.tight_layout(rect=(0, 0.05, 1, 0.96), h_pad=2.5)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=130)
    plt.close(fig)


# ------------------------------------------------------------------ main
def run_benchmark(n_seeds: int = N_SEEDS, workers: int = 7) -> dict:
    t0 = time.time()
    leaders, info = load_selected_leaders()
    all_df, _ = ngsim.load_raw()
    all_df = ngsim.add_kinematics(all_df)
    chains = [extract_real_follower_chain(all_df, l) for l in leaders]
    jobs = [
        (li, d, ci)
        for li in range(len(leaders))
        for d in range(n_seeds)
        for ci in list(range(len(CONDITIONS))) + [DEFAULT_HUMAN_CI]
    ]
    if workers > 1:
        with ProcessPoolExecutor(max_workers=workers, initializer=_init_worker, initargs=(leaders, chains)) as ex:
            rows = list(ex.map(_run_job, jobs, chunksize=4))
    else:
        _init_worker(leaders, chains)
        rows = [_run_job(j) for j in jobs]
    df = pd.DataFrame(rows)
    summary = aggregate(df)
    default_summary = summarize_default_human(df)
    diagnosis = amplitude_diagnosis(df, chains, n_seeds)
    leader_rows = [dict(l.summary(), leader=l.key) for l in leaders]
    result = {
        "milestone": "Phase 5 Part 3C: open-road platoon replay",
        "setup": {
            "road": "straight open road, no ring, no wrap-around",
            "leader": "car 0 replays the real smoothed NGSIM US-101 trajectory (sEMA T = 1.0 s) at 10 Hz",
            "followers": N_FOLLOWERS,
            "human_model": "zero-delay IDM, whole (v0, T, s0, a_max, b) rows from results/phase5/idm_calibrated.json, v0 = 30 m/s",
            "human_noise_std_mps2": HUMAN_NOISE_STD,
            "safety_shield": "same apply_safety_shield as phase2_sim/highway_env.py",
            "dt_s": DT_S,
            "preroll_s": PREROLL_S,
            "preroll_note": (
                "Before t = 0 the leader drives for 10 s at its constant starting speed v(0). All 20 followers, "
                "including future AVs, drive as calibrated IDM humans and start at the IDM equilibrium gap for v(0). "
                "AV controllers switch on at t = 0. Only t >= 0 is scored."
            ),
            "av_placement": {
                "1 AV (5%)": [5],
                "2 AV (10%)": [5, 12],
                "note": "Slot 1 is directly behind the leader. 1 AV at slot 5 leaves 15 followers behind it; 2 AVs at slots 5 and 12 leave 8 behind the last AV.",
            },
            "cloud_tau_note": "Phase 3 benchmarks use tau_cloud = 2 s by default; tau = 0 s (no delay) is also run.",
            "cloud_window_m": [250.0, 550.0],
            "hard_brake_threshold_mps2": HARD_BRAKE_THRESHOLD,
            "paired_seeds": [SEED_BASE + 100 * li + d for li in range(len(leaders)) for d in range(n_seeds)],
            "n_seeds_per_leader": n_seeds,
            "speed_drop_definition": "p90 - p10 of a car's speed over the scored window (same definition as wave_validation)",
            "ci_note": "Primary 95% CIs: seeds averaged within each leader, then Student-t CI across leaders. *_replay_ci is across all individual replays.",
        },
        "leader_selection": {
            "rule": (
                "Passenger cars (v_Class = 2) only. Split each trajectory into maximal runs that stay in one mainline "
                "lane (1-5) with consecutive 0.1 s frames (no lane change, no time gap). Keep runs in periods 2 and 3 "
                "with duration >= 50 s, minimum smoothed speed < 15 km/h, speed swing (max - min) >= 35 km/h, no NaNs, "
                "and smoothed acceleration within +/-4 m/s^2. For each (period, lane) pick the run with the largest "
                "speed swing (ties: longer run, lower vehicle id, earlier start); a vehicle is used at most once."
            ),
            **info,
            "leaders": leader_rows,
        },
        "summary": summary,
        "default_human_summary": default_summary,
        "amplitude_diagnosis": diagnosis,
        "per_leader": leader_breakdown(df),
        "preroll_max_speed_change_mps": float(df["preroll_max_speed_change_mps"].max()),
        "runtime_s": None,
    }
    RESULTS_JSON.parent.mkdir(parents=True, exist_ok=True)
    df.to_csv(RESULTS_CSV, index=False, float_format="%.6g")
    make_figure(summary, len(leaders), n_seeds, diagnosis=diagnosis)
    result["runtime_s"] = round(time.time() - t0, 1)
    RESULTS_JSON.write_text(json.dumps(result, indent=2) + "\n")
    return result


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Phase 5 Part 3C open-road platoon replay.")
    parser.add_argument("--seeds", type=int, default=N_SEEDS)
    parser.add_argument("--workers", type=int, default=7)
    args = parser.parse_args(argv)
    result = run_benchmark(args.seeds, args.workers)
    for r in result["summary"]:
        p = r.get("paired_diff_vs_human", {})
        print(
            f"{r['label']:34s} amp_tail5 {r['amp_std_ratio_tail5']['mean']:.3f} "
            f"amp_tail {r['amp_std_ratio_tail']['mean']:.3f} "
            f"drop_tail {r['amp_drop_ratio_tail']['mean']:.3f} "
            f"pstd {r['platoon_mean_speed_std_kmh']['mean']:.2f} "
            f"hb {r['hard_brake_events']['mean']:.1f} coll {r['collisions_total']:.0f} "
            f"mingap {r['min_gap_over_all_replays_m']:.2f} "
            f"cloud_hit {r['cloud_window_hit_fraction']['mean'] if r['cloud_window_hit_fraction']['mean'] is not None else float('nan'):.3f}"
            + (f" | paired amp diff {p['amp_std_ratio_tail5']['mean']:+.3f}" if p else "")
        )
    print("runtime_s", result["runtime_s"])
    return 0



# ------------------------------------------------------------------ real follower chains
MIN_COMMON_WINDOW_S = 30.0


def _longest_contiguous(times: np.ndarray) -> np.ndarray:
    """Longest stretch of 0.1 s-spaced timestamps."""
    times = np.asarray(sorted(times), dtype=np.int64)
    if len(times) <= 1:
        return times
    splits = np.where(np.diff(times) != 100)[0]
    starts = np.r_[0, splits + 1]
    ends = np.r_[splits + 1, len(times)]
    j = int(np.argmax(ends - starts))
    return times[starts[j] : ends[j]]


def extract_real_follower_chain(
    df: pd.DataFrame,
    leader: Leader,
    min_common_s: float = MIN_COMMON_WINDOW_S,
) -> dict:
    """Real chain of consecutive followers behind ``leader`` in the same lane.

    The next car in the chain is the vehicle whose NGSIM ``preceding`` field is
    the current car while it is in the leader's lane, inside the leader's time
    window. The common window is the longest unbroken 0.1 s stretch in which the
    leader and every car of the chain are all tracked in that lane. The chain
    stops when:
    - no such follower exists,
    - the follower is not a passenger car (v_Class != 2), or
    - adding it would make the common window shorter than ``min_common_s``.
    """
    d = df[(df["period"] == leader.period) & (df["lane_id"] == leader.lane)]
    t0 = int(leader.start_time_ms)
    t1 = t0 + 100 * (len(leader.t) - 1)
    by_id = {int(v): g.set_index("global_time") for v, g in d.groupby("vehicle_id")}
    common = np.arange(t0, t1 + 1, 100, dtype=np.int64)
    ids = [int(leader.vehicle_id)]
    windows = [common]
    stop_reason = "reached 20 followers"
    cur = ids[0]
    while len(ids) <= N_FOLLOWERS:
        cand = d[
            (d["preceding"] == cur)
            & (d["global_time"] >= t0)
            & (d["global_time"] <= t1)
            & (~d["vehicle_id"].isin(ids))
        ]
        best = None
        for fid, g in cand.groupby("vehicle_id"):
            run = _longest_contiguous(np.intersect1d(g["global_time"].to_numpy(), common))
            key = (len(run), -int(fid))
            if best is None or key > best[0]:
                best = (key, int(fid), run, int(g["v_class"].iloc[0]))
        if best is None:
            stop_reason = "no follower in the same lane inside the leader window"
            break
        _, fid, run, cls = best
        if cls != ngsim.PASSENGER_CAR_CLASS:
            stop_reason = f"next follower (vehicle {fid}) is not a passenger car"
            break
        if (len(run) - 1) * DT_S < min_common_s:
            stop_reason = f"common window with vehicle {fid} would be shorter than {min_common_s:.0f} s"
            break
        common = run
        ids.append(fid)
        windows.append(run)
        cur = fid

    k = len(ids) - 1
    times = common
    rel_t = (times - t0) / 1000.0
    speeds = np.stack(
        [by_id[v].loc[times, "v_smooth_mps"].to_numpy(dtype=float) * MPS_TO_KMH for v in ids], axis=1
    )
    depth_windows = [
        [float((w[0] - t0) / 1000.0), float((w[-1] - t0) / 1000.0)] for w in windows
    ]
    return {
        "leader": leader.key,
        "leader_vehicle_id": int(leader.vehicle_id),
        "k_followers": k,
        "follower_ids": ids[1:],
        "stop_reason": stop_reason,
        "common_window_s": [float(rel_t[0]), float(rel_t[-1])],
        "common_window_duration_s": float(rel_t[-1] - rel_t[0]),
        "depth_windows_s": depth_windows,
        "rel_t": rel_t,
        "speeds_kmh": speeds,
        "series_by_id": {v: by_id[v] for v in ids},
        "t0": t0,
    }


def profile_stats(speeds_kmh: np.ndarray) -> dict:
    """Per-car speed std, p90-p10 drop, and max-min swing for a (time, car) array."""
    return {
        "std": speeds_kmh.std(axis=0),
        "drop": np.percentile(speeds_kmh, 90, axis=0) - np.percentile(speeds_kmh, 10, axis=0),
        "swing": speeds_kmh.max(axis=0) - speeds_kmh.min(axis=0),
    }

if __name__ == "__main__":
    raise SystemExit(main())
