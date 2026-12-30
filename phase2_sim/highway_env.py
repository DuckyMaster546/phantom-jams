"""Heterogeneous IDM highway corridor simulator with lane cut-ins and cloud latency.

Models N vehicles (default 100) on a L-meter periodic highway corridor (default
2000 m = 2.0 km) with per-driver Intelligent Driver Model (IDM) heterogeneity.
Every run starts with a human-only jam-formation phase (`t < av_activate_s`) so
real backward-moving stop-and-go waves are already rolling before AV controllers
engage — matching the real I-405 setting where AVs enter existing congestion.

Supports:
- Explicit impatient-driver lane cut-ins into enlarged AV buffer gaps
- Delayed downstream telemetry ring buffer for cloud look-ahead control
- Hard physical safety shield that prevents rear-end collisions
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
import json
from pathlib import Path
from typing import Dict, Optional, Tuple
import numpy as np

from .controllers import (
    CONTROLLER_NAMES,
    ControllerConfig,
    bilateral_accel,
    cloud_lookahead_accel,
    follower_stopper_accel,
)

MPS_TO_KMH = 3.6
DRIVER_PARAM_MODES = ("default", "calibrated", "calibrated_v3")
DEFAULT_CALIBRATED_PARAMS_PATH = (
    Path(__file__).resolve().parent.parent / "results" / "phase5" / "idm_calibrated.json"
)
DEFAULT_CALIBRATED_V3_PARAMS_PATH = (
    Path(__file__).resolve().parent.parent / "results" / "phase6_i24" / "idm_calibrated_v3.json"
)


@dataclass(frozen=True)
class CorridorConfig:
    """Configuration for a single highway corridor simulation run."""

    n_cars: int = 100
    road_length_m: float = 2000.0
    car_length_m: float = 5.0
    dt: float = 0.1
    duration_s: float = 420.0
    av_activate_s: float = 120.0  # let stop-and-go waves form before AVs engage
    warmup_s: float = 200.0       # measure steady-state performance over t=[200, 420]s

    # Baseline IDM means (calibrated to produce realistic -12 to -20 km/h waves)
    idm_v0_mean: float = 30.0     # desired free-flow speed (m/s, 108 km/h)
    idm_v0_std: float = 2.0
    idm_T_mean: float = 1.00      # time headway (s)
    idm_T_std: float = 0.12
    idm_s0: float = 2.0           # minimum standstill gap (m)
    idm_a_mean: float = 0.65      # max comfortable acceleration (m/s^2)
    idm_a_std: float = 0.08
    idm_b_mean: float = 1.60      # comfortable deceleration (m/s^2)
    idm_b_std: float = 0.15
    idm_delta: float = 4.0

    # Initial perturbation to break symmetry quickly
    perturb_drop_mps: float = 3.0

    # Mild ongoing human acceleration noise (m/s^2) to represent real imperfect drivers
    human_noise_std: float = 0.08

    # Lane cut-in event parameters (impatient human merges into large AV gap)
    cutins_enabled: bool = False
    cutin_gap_threshold_m: float = 28.0   # AV front gap that invites a cut-in (m)
    cutin_rate_per_s: float = 0.35        # Poisson hazard rate when gap > threshold (1/s)
    cutin_cooldown_s: float = 6.0         # minimum time between cut-ins per AV (s)
    cutin_min_clearance_m: float = 8.0    # minimum bumper clearance on both sides (m)

    # Physical safety limits
    a_emergency_min: float = -6.0
    a_max_phys: float = 2.5
    hard_brake_threshold: float = -2.0

    # Local reference speed EMA time constant for AVs (s)
    u_ema_tau_s: float = 25.0

    seed: int = 42

    # Driver parameter source: "default" (hand-picked) or "calibrated" (NGSIM US-101 empirical bank)
    driver_params: str = "default"
    calibrated_params_path: Optional[str] = None


@dataclass
class DriverParams:
    """Per-vehicle IDM parameter arrays."""

    v0: np.ndarray
    T: np.ndarray
    s0: np.ndarray
    a_max: np.ndarray
    b: np.ndarray
    delta: float


@dataclass
class SimResult:
    """Summary metrics and optional trajectories from one simulation run."""

    controller: str
    penetration_rate: float
    tau_cloud_s: float
    cutins_enabled: bool
    seed: int
    metrics: Dict[str, float]
    t_hist: Optional[np.ndarray] = None
    x_hist: Optional[np.ndarray] = None
    v_hist: Optional[np.ndarray] = None
    is_av_hist: Optional[np.ndarray] = None


@lru_cache(maxsize=4)
def load_calibrated_driver_bank(path: Optional[str] = None) -> np.ndarray:
    """Load fitted per-driver [v0, T, s0, a_max, b] vectors from idm_calibrated.json."""
    p = Path(path) if path is not None else DEFAULT_CALIBRATED_PARAMS_PATH
    if not p.exists():
        raise FileNotFoundError(
            f"Calibrated IDM parameter file not found at {p}. "
            "Run 'python phase5_trajectories/calibrate_idm.py' first."
        )
    data = json.loads(p.read_text())
    bank = np.asarray(data["fitted_drivers"], dtype=float)
    if bank.ndim != 2 or bank.shape[1] != 5 or len(bank) == 0:
        raise ValueError(f"Expected non-empty (M, 5) fitted_drivers array in {p}, got {bank.shape}")
    return bank


def load_calibrated_v3_driver_bank(path: Optional[str] = None) -> Tuple[np.ndarray, np.ndarray]:
    """Load fitted per-driver [v0, T, s0, a_max, b] vectors and lengths (m) from idm_calibrated_v3.json."""
    p = Path(path) if path is not None else DEFAULT_CALIBRATED_V3_PARAMS_PATH
    if not p.exists():
        raise FileNotFoundError(
            f"Calibrated v3 IDM parameter file not found at {p}. "
            "Run Phase 6 Milestone 3 refit first."
        )
    data = json.loads(p.read_text())
    bank = np.asarray(data["fitted_drivers"], dtype=float)
    if bank.ndim != 2 or bank.shape[1] != 5 or len(bank) == 0:
        raise ValueError(f"Expected non-empty (M, 5) fitted_drivers array in {p}, got {bank.shape}")
    if "vehicle_lengths_m" in data and len(data["vehicle_lengths_m"]) == len(bank):
        lengths = np.asarray(data["vehicle_lengths_m"], dtype=float)
    else:
        lengths = np.full(len(bank), float(data.get("mean_car_length_m", 4.503)), dtype=float)
    return bank, lengths


def sample_driver_params(cfg: CorridorConfig, rng: np.random.Generator) -> DriverParams:
    """Draw heterogeneous per-driver IDM parameters."""
    n = cfg.n_cars
    if cfg.driver_params == "default":
        v0 = np.clip(rng.normal(cfg.idm_v0_mean, cfg.idm_v0_std, n), 24.0, 36.0)
        T = np.clip(rng.normal(cfg.idm_T_mean, cfg.idm_T_std, n), 0.72, 1.40)
        s0 = np.full(n, cfg.idm_s0, dtype=float)
        a_max = np.clip(rng.normal(cfg.idm_a_mean, cfg.idm_a_std, n), 0.48, 0.95)
        b = np.clip(rng.normal(cfg.idm_b_mean, cfg.idm_b_std, n), 1.20, 2.20)
        return DriverParams(v0=v0, T=T, s0=s0, a_max=a_max, b=b, delta=cfg.idm_delta)
    if cfg.driver_params == "calibrated":
        bank = load_calibrated_driver_bank(cfg.calibrated_params_path)
        idx = rng.integers(0, len(bank), size=n)
        drawn = bank[idx]
        return DriverParams(
            v0=drawn[:, 0].copy(),
            T=drawn[:, 1].copy(),
            s0=drawn[:, 2].copy(),
            a_max=drawn[:, 3].copy(),
            b=drawn[:, 4].copy(),
            delta=cfg.idm_delta,
        )
    if cfg.driver_params == "calibrated_v3":
        bank, _ = load_calibrated_v3_driver_bank(cfg.calibrated_params_path)
        idx = rng.integers(0, len(bank), size=n)
        drawn = bank[idx]
        return DriverParams(
            v0=drawn[:, 0].copy(),
            T=drawn[:, 1].copy(),
            s0=drawn[:, 2].copy(),
            a_max=drawn[:, 3].copy(),
            b=drawn[:, 4].copy(),
            delta=cfg.idm_delta,
        )
    raise ValueError(f"Unknown driver_params {cfg.driver_params!r}; expected one of {DRIVER_PARAM_MODES}")


def equilibrium_speed(cfg: CorridorConfig) -> float:
    """Solve for homogeneous IDM equilibrium speed at mean corridor spacing."""
    mean_gap = cfg.road_length_m / cfg.n_cars - cfg.car_length_m
    if cfg.driver_params == "calibrated":
        bank = load_calibrated_driver_bank(cfg.calibrated_params_path)
        med = np.median(bank, axis=0)
        v0_ref, T_ref, s0_ref = float(med[0]), float(med[1]), float(med[2])
    elif cfg.driver_params == "calibrated_v3":
        bank, lengths = load_calibrated_v3_driver_bank(cfg.calibrated_params_path)
        med = np.median(bank, axis=0)
        v0_ref, T_ref, s0_ref = float(med[0]), float(med[1]), float(med[2])
        mean_gap = cfg.road_length_m / cfg.n_cars - float(np.mean(lengths))
    elif cfg.driver_params == "default":
        v0_ref, T_ref, s0_ref = cfg.idm_v0_mean, cfg.idm_T_mean, cfg.idm_s0
    else:
        raise ValueError(f"Unknown driver_params {cfg.driver_params!r}; expected one of {DRIVER_PARAM_MODES}")
    lo, hi = 0.0, v0_ref
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        s_star = s0_ref + mid * T_ref
        acc = 1.0 - (mid / v0_ref) ** cfg.idm_delta - (s_star / mean_gap) ** 2
        if acc > 0.0:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def idm_accel(
    v: np.ndarray,
    gap_front: np.ndarray,
    v_lead: np.ndarray,
    p: DriverParams,
) -> np.ndarray:
    """Intelligent Driver Model (Treiber, Hennecke & Helbing 2000)."""
    safe_gap = np.maximum(gap_front, 0.25)
    closing = v - v_lead
    s_star = p.s0 + np.maximum(
        0.0,
        v * p.T + v * closing / (2.0 * np.sqrt(p.a_max * p.b)),
    )
    return p.a_max * (1.0 - (v / p.v0) ** p.delta - (s_star / safe_gap) ** 2)


def apply_safety_shield(
    a: np.ndarray,
    v: np.ndarray,
    gap_front: np.ndarray,
    v_lead: np.ndarray,
    dt: float,
    a_min_emergency: float,
    a_max_phys: float,
) -> np.ndarray:
    """Hard physical safety floor to prevent rear-end collisions."""
    a_out = np.clip(a, a_min_emergency, a_max_phys)

    closing = np.maximum(v - v_lead, 0.0)
    safe_stop_dist = 1.2 + 0.35 * v + (closing * closing) / (2.0 * 4.5)
    danger = gap_front < safe_stop_dist
    if np.any(danger):
        avail = np.maximum(gap_front[danger] - 0.8, 0.15)
        a_req = -(closing[danger] * closing[danger]) / (2.0 * avail) - 0.8 * closing[danger]
        very_close = gap_front[danger] < 2.0
        a_req = np.where(very_close, np.minimum(a_req, -4.5), a_req)
        a_out[danger] = np.minimum(a_out[danger], np.maximum(a_req, a_min_emergency))

    max_v_next = np.maximum((gap_front - 0.3) / dt + v_lead, 0.0)
    a_step_cap = (max_v_next - v) / dt
    a_out = np.minimum(a_out, a_step_cap)

    return np.clip(a_out, a_min_emergency, a_max_phys)


def _compute_downstream_speeds(
    x_now: np.ndarray,
    x_delayed: np.ndarray,
    v_delayed: np.ndarray,
    av_indices: np.ndarray,
    road_length_m: float,
    min_ahead_m: float,
    max_ahead_m: float,
    fallback_v: np.ndarray,
) -> np.ndarray:
    """Mean speed of vehicles in [min_ahead_m, max_ahead_m] downstream of each AV
    using the delayed telemetry snapshot `(x_delayed, v_delayed)`."""
    out = np.empty(len(av_indices), dtype=float)
    for idx_pos, av_i in enumerate(av_indices):
        dist = (x_delayed - x_now[av_i]) % road_length_m
        mask = (dist >= min_ahead_m) & (dist <= max_ahead_m)
        if np.any(mask):
            out[idx_pos] = float(np.mean(v_delayed[mask]))
        else:
            out[idx_pos] = float(fallback_v[idx_pos])
    return out


def _attempt_cutin(
    x: np.ndarray,
    v: np.ndarray,
    is_av: np.ndarray,
    params: DriverParams,
    u_ema: np.ndarray,
    cooldown: np.ndarray,
    gap_front: np.ndarray,
    cfg: CorridorConfig,
    rng: np.random.Generator,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, DriverParams, np.ndarray, np.ndarray, int]:
    """Execute stochastic lane cut-ins when an AV opens a gap > cutin_gap_threshold_m.

    To conserve vehicle count and corridor density without artificially relieving
    an existing jam elsewhere in the lane, a human vehicle from a *free-flowing*
    non-AV-adjacent spot is relocated into the AV's front gap at a disruptive
    merge speed (80% of the slower of AV/leader speed), forcing the AV to brake
    and absorb the cut-in disturbance.
    """
    n = cfg.n_cars
    lead = (np.arange(n) + 1) % n
    follow = (np.arange(n) - 1) % n

    av_candidates = np.where(
        is_av
        & (cooldown <= 0.0)
        & (gap_front >= cfg.cutin_gap_threshold_m)
    )[0]
    if len(av_candidates) == 0:
        return x, v, is_av, params, u_ema, cooldown, 0

    prob = 1.0 - np.exp(-cfg.cutin_rate_per_s * cfg.dt)
    triggered = av_candidates[rng.random(len(av_candidates)) < prob]
    if len(triggered) == 0:
        return x, v, is_av, params, u_ema, cooldown, 0

    av_i = int(triggered[0])
    g_av = float(gap_front[av_i])
    if g_av < 2.0 * cfg.cutin_min_clearance_m + cfg.car_length_m:
        return x, v, is_av, params, u_ema, cooldown, 0

    # Pick a donor human from a free-flowing non-AV-adjacent location (largest gap)
    # so we don't artificially remove a car from an active stop-and-go jam.
    donor_mask = (~is_av) & (~is_av[lead]) & (~is_av[follow])
    donor_candidates = np.where(donor_mask)[0]
    if len(donor_candidates) == 0:
        return x, v, is_av, params, u_ema, cooldown, 0

    donor_gaps = gap_front[donor_candidates]
    donor_i = int(donor_candidates[int(np.argmax(donor_gaps))])

    # Insert donor ~38% of the way into the AV's front gap (cutting closely in front of AV)
    offset = 0.38 * (g_av + cfg.car_length_m)
    offset = np.clip(
        offset,
        cfg.car_length_m + cfg.cutin_min_clearance_m,
        g_av - cfg.cutin_min_clearance_m,
    )
    new_x = (x[av_i] + offset) % cfg.road_length_m
    lead_i = lead[av_i]
    # Cutting-in vehicle enters slightly slower than surrounding flow, creating a real disturbance
    new_v = float(np.clip(min(v[av_i], v[lead_i]) * 0.80, 1.0, 28.0))

    x[donor_i] = new_x
    v[donor_i] = new_v
    cooldown[av_i] = cfg.cutin_cooldown_s

    # Re-sort all vehicle arrays by ascending position x to maintain circular order
    order = np.argsort(x)
    x = x[order]
    v = v[order]
    is_av = is_av[order]
    u_ema = u_ema[order]
    cooldown = cooldown[order]
    params = DriverParams(
        v0=params.v0[order],
        T=params.T[order],
        s0=params.s0[order],
        a_max=params.a_max[order],
        b=params.b[order],
        delta=params.delta,
    )
    return x, v, is_av, params, u_ema, cooldown, 1


def estimate_backward_wave_speed_kmh(
    t_hist: np.ndarray,
    x_hist: np.ndarray,
    v_hist: np.ndarray,
    road_length_m: float,
    speed_thresh_mps: float = 5.0,
) -> float:
    """Estimate backward-moving jam wave speed (km/h, negative = upstream).

    Bins vehicle speeds onto a fine 2D (time, space) grid (dx = 10 m) and finds
    the upstream spatial shift that maximizes cross-correlation of the slow-traffic
    field over a 15 s lag. Returns NaN if no significant jam exists.
    """
    n_t = len(t_hist)
    if n_t < 30:
        return float("nan")
    dt_sample = float(t_hist[1] - t_hist[0])
    n_bins = int(round(road_length_m / 10.0))  # 10 m spatial resolution
    dx = road_length_m / n_bins

    slow = np.zeros((n_t, n_bins), dtype=float)
    for k in range(n_t):
        bins = (x_hist[k] / dx).astype(int) % n_bins
        counts = np.bincount(bins, minlength=n_bins)
        v_sum = np.bincount(bins, weights=v_hist[k], minlength=n_bins)
        has_car = counts > 0
        mean_v = np.full(n_bins, 20.0)
        mean_v[has_car] = v_sum[has_car] / counts[has_car]
        slow[k] = (mean_v < speed_thresh_mps).astype(float)

    if np.mean(slow) < 0.03:
        return float("nan")

    lag_steps = max(1, int(round(15.0 / dt_sample)))
    if lag_steps >= n_t // 2:
        return float("nan")
    lag_s = lag_steps * dt_sample

    a = slow[:-lag_steps]
    b = slow[lag_steps:]
    best_shift = 0
    best_corr = -1.0
    # Search upstream shifts (-2 to -20 bins, i.e., -20 m to -200 m over 15 s = -4.8 to -48 km/h)
    for shift in range(-20, -1):
        corr = float(np.mean(a * np.roll(b, -shift, axis=1)))
        if corr > best_corr:
            best_corr = corr
            best_shift = shift

    if best_corr <= np.mean(a) * np.mean(b) * 1.15:
        return float("nan")

    wave_mps = (best_shift * dx) / lag_s
    return wave_mps * MPS_TO_KMH


def run_simulation(
    cfg: CorridorConfig,
    controller: str = "human",
    penetration_rate: float = 0.0,
    tau_cloud_s: float = 2.0,
    ctrl_cfg: Optional[ControllerConfig] = None,
    record_trajectories: bool = False,
    record_stride: int = 10,
) -> SimResult:
    """Run one highway corridor simulation and return summary metrics."""
    if controller not in CONTROLLER_NAMES:
        raise ValueError(f"Unknown controller {controller!r}; expected one of {CONTROLLER_NAMES}")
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
    if cfg.driver_params == "calibrated_v3":
        _, len_bank = load_calibrated_v3_driver_bank(cfg.calibrated_params_path)
        car_len_vec: float | np.ndarray = len_bank[rng.integers(0, len(len_bank), size=n)].copy()
        car_len_front: float | np.ndarray = car_len_vec[lead]
        car_len_rear: float | np.ndarray = car_len_vec
    else:
        car_len_front = cfg.car_length_m
        car_len_rear = cfg.car_length_m
    v_eq = equilibrium_speed(cfg)

    x = np.linspace(0.0, cfg.road_length_m, n, endpoint=False)
    v = np.full(n, v_eq, dtype=float)
    v[0:3] = np.maximum(v[0:3] - cfg.perturb_drop_mps, 1.0)

    is_av = np.zeros(n, dtype=bool)
    n_av = 0 if controller == "human" else int(round(penetration_rate * n))
    if n_av > 0:
        av_positions = np.linspace(0, n, n_av, endpoint=False).astype(int)
        is_av[av_positions] = True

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

        gap_front = (x[lead] - x) % cfg.road_length_m - car_len_front
        gap_rear = (x - x[follow]) % cfg.road_length_m - car_len_rear
        v_lead = v[lead]
        v_follow = v[follow]

        step_min_gap = float(np.min(gap_front))
        if step_min_gap < min_gap_m:
            min_gap_m = step_min_gap
        if step_min_gap <= 0.0:
            collisions += int(np.sum(gap_front <= 0.0))

        u_ema = np.clip((1.0 - ema_alpha) * u_ema + ema_alpha * v_lead, 0.85 * v_eq, 1.10 * v_eq)

        # Human IDM + mild acceleration noise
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
            elif controller == "cloud_lookahead":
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
            if cfg.driver_params == "calibrated_v3":
                raise NotImplementedError(
                    "calibrated_v3 per-car lengths are not yet supported with cutins_enabled=True."
                )
            gap_after = (x[lead] - x) % cfg.road_length_m - cfg.car_length_m
            x, v, is_av, params, u_ema, cooldown, did_cutin = _attempt_cutin(
                x, v, is_av, params, u_ema, cooldown, gap_after, cfg, rng
            )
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
        "spatial_std_kmh": spatial_std_kmh,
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
