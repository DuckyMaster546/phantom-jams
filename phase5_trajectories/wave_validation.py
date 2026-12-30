"""Unified traffic wave measurement and Real US-101 vs Simulator validation.

Applies one identical space-time wave-measurement pipeline to both:
1. Real NGSIM US-101 trajectories (smoothed with sEMA T = 1.0 s, mainline
   lanes 1-5 across Periods 1, 2, and 3; 640 m open freeway section).
2. Simulated 1-lane periodic ring-road trajectories (all-human runs with
   both old default IDM and US-101-calibrated IDM across 30 paired seeds).

Method
------
1. Grid binning: all 10 Hz observations are binned onto a uniform 2D
   (dt = 1.0 s, dx = 10.0 m) space-time speed grid, with linear interpolation
   of sparse interior empty cells.
2. Backward wave propagation speed (km/h, negative = upstream): multi-lag
   spatial cross-correlation of detrended speed anomalies A(t, x) over lags
   tau in {10, 15, 20, 25, 30} s, searching candidate speeds c in
   [-35.0, -3.0] km/h at 0.25 km/h resolution via continuous linear
   interpolation in x (periodic wrap for ring roads; valid interior overlap
   for open highway sections).
3. Oscillation period (s): detrended temporal autocorrelation of each
   fixed-position speed series (linear detrend, unbiased normalization),
   averaged across positions weighted by each position's variance. The
   period is the lag of the first prominent positive autocorrelation peak
   after the first zero-crossing, refined with parabolic interpolation, so
   it does not snap to FFT bins. Alongside it we report
   n_cycles = scored_window_s / period_s and flag estimates with fewer than
   3 cycles as low-confidence. DIAGNOSTIC ONLY: on the 2,000 m closed ring
   the period is set by the ring lap time L / |c| divided by the number of
   jams on the ring, so it is never used to claim a real-vs-sim match.
4. Speed-drop amplitude (km/h): p90 - p10 of the space-time speed field,
   alongside mean speed, speed std, and jam fraction (% cells < 20 km/h).

I-24 MOTION status
------------------
I-24 MOTION requires individual account registration and acceptance of a
data-use agreement on i24motion.org, so it is currently blocked pending the
repository owner completing registration. measure_waves() and
evaluate_open_corridor_dataframe() are structured so I-24 MOTION trajectories
can slot in directly without changing any measurement code.

Usage
-----
    python phase5_trajectories/wave_validation.py

Writes:
    results/phase5/wave_validation.json
    results/phase5/wave_validation.csv
    phase5_trajectories/figures/wave_validation_spacetime.png
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from dataclasses import asdict, dataclass
import json
import os
from pathlib import Path
import sys
from typing import Iterable, Sequence

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy import stats

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase2_sim.highway_env import CorridorConfig, run_simulation
from phase5_trajectories.loader import (
    DEFAULT_RAW,
    MAINLINE_LANES,
    SMOOTHING_T_S,
    add_kinematics,
    load_raw,
)

RESULTS_DIR = REPO_ROOT / "results" / "phase5"
JSON_OUT = RESULTS_DIR / "wave_validation.json"
CSV_OUT = RESULTS_DIR / "wave_validation.csv"
FIG_OUT = HERE / "figures" / "wave_validation_spacetime.png"

DEFAULT_DT_S = 1.0
DEFAULT_DX_M = 10.0
DEFAULT_LAGS_S = (10, 15, 20, 25, 30)
DEFAULT_SPEED_RANGE_KMH = (-35.0, -3.0)
DEFAULT_SPEED_STEP_KMH = 0.25
DEFAULT_JAM_THRESH_KMH = 20.0
DEFAULT_CORR_THRESH = 0.30
DEFAULT_AMP_THRESH_KMH = 8.0

US101_X_MIN_M = 40.0
US101_X_MAX_M = 600.0
US101_T_MARGIN_S = 40.0
US101_PERIOD_NAMES = {
    1: "Period 1 (7:50-8:05 AM)",
    2: "Period 2 (8:05-8:20 AM)",
    3: "Period 3 (8:20-8:35 AM)",
}

SIM_SEEDS = tuple(range(42, 72))  # 30 paired seeds matching Phases 2-4
# Long runs so the autocorrelation period estimator sees several cycles:
# 3,600 s total minus 200 s warmup = 3,400 s scored window (a ~655 s ring
# lap gives ~5 cycles). Wave metrics use this long window.
SIM_DURATION_S = 3600.0
SIM_WARMUP_S = 200.0
# Canonical highway_env.py benchmark window (CorridorConfig defaults):
# duration 420 s, warmup 200 s -> 220 s scored. Vehicle-weighted simulator
# metrics (mean speed, speed std, hard brakes) are taken from this window so
# they match PR #20 and the Phase 2-4 benchmarks exactly.
CANONICAL_DURATION_S = 420.0
CANONICAL_WARMUP_S = 200.0
MIN_CONFIDENT_CYCLES = 3.0
EARLY_WINDOW_S = 400.0  # PR #21 scored window (t in [200, 600] s)
SIM_ROAD_LENGTH_M = 2000.0

I24_MOTION_STATUS = {
    "dataset": "I-24 MOTION",
    "status": "access_approved_milestone1_complete",
    "portal": "https://i24motion.org",
    "note": (
        "Access approved. Milestone 1 (phase6_i24/) streams westbound I-24 MOTION "
        "v1.x trajectories directly from zip archives, audits track quality and "
        "camera gaps, builds Edie speed fields, and reuses measure_waves() unmodified."
    ),
}


@dataclass(frozen=True)
class WaveMetrics:
    """Unified wave metrics computed identically on real and simulated grids."""

    wave_detected: bool
    wave_speed_kmh: float          # negative = upstream; NaN if not detected
    raw_wave_speed_kmh: float      # peak-correlation speed even if weak
    wave_corr_peak: float          # mean multi-lag Pearson r at peak speed
    wave_r2: float                 # max(0, wave_corr_peak)^2
    oscillation_period_s: float    # autocorrelation period (s); NaN if none; diagnostic only
    period_cycles: float           # scored_window_s / oscillation_period_s
    period_low_confidence: bool    # True if period_cycles < 3 (or no period found)
    scored_duration_s: float       # length of the scored window (s)
    speed_drop_kmh: float          # p90 - p10 (km/h)
    mean_speed_kmh: float
    speed_std_kmh: float
    p10_speed_kmh: float
    p90_speed_kmh: float
    jam_fraction: float            # fraction of cells with speed < 20 km/h
    grid_coverage: float           # fraction of raw (t, x) bins with >= 1 obs


def bin_trajectories_to_grid(
    t_s: np.ndarray,
    x_m: np.ndarray,
    v_mps: np.ndarray,
    dt_s: float = DEFAULT_DT_S,
    dx_m: float = DEFAULT_DX_M,
    x_min: float | None = None,
    x_max: float | None = None,
    t_min: float | None = None,
    t_max: float | None = None,
) -> tuple[np.ndarray, float]:
    """Bin (t_s, x_m, v_mps) observations onto a uniform 2D speed grid (m/s).

    Empty cells are linearly interpolated along time first, then along space,
    returning both the filled grid of shape (n_t, n_x) and the raw bin
    coverage fraction prior to interpolation.
    """
    t = np.asarray(t_s, dtype=float)
    x = np.asarray(x_m, dtype=float)
    v = np.asarray(v_mps, dtype=float)
    if t.size == 0:
        raise ValueError("Empty trajectory arrays cannot be binned.")

    t0 = float(np.min(t)) if t_min is None else float(t_min)
    t1 = float(np.max(t)) if t_max is None else float(t_max)
    x0 = float(np.min(x)) if x_min is None else float(x_min)
    x1 = float(np.max(x)) if x_max is None else float(x_max)

    nt = int(np.floor((t1 - t0) / dt_s))
    nx = int(np.floor((x1 - x0) / dx_m))
    if nt < 2 or nx < 2:
        raise ValueError(f"Grid too small: nt={nt}, nx={nx}")

    ti = np.floor((t - t0) / dt_s).astype(int)
    xi = np.floor((x - x0) / dx_m).astype(int)
    mask = (ti >= 0) & (ti < nt) & (xi >= 0) & (xi < nx) & np.isfinite(v)
    ti = ti[mask]
    xi = xi[mask]
    vv = v[mask]

    flat = ti * nx + xi
    sums = np.bincount(flat, weights=vv, minlength=nt * nx).reshape(nt, nx)
    cnts = np.bincount(flat, minlength=nt * nx).reshape(nt, nx)

    grid = np.full((nt, nx), np.nan, dtype=float)
    has_obs = cnts > 0
    grid[has_obs] = sums[has_obs] / cnts[has_obs]
    coverage = float(np.mean(has_obs))

    t_idx = np.arange(nt)
    for j in range(nx):
        col = grid[:, j]
        nans = np.isnan(col)
        if np.any(nans) and np.sum(~nans) >= 2:
            col[nans] = np.interp(t_idx[nans], t_idx[~nans], col[~nans])

    x_idx = np.arange(nx)
    for i in range(nt):
        row = grid[i, :]
        nans = np.isnan(row)
        if np.any(nans) and np.sum(~nans) >= 2:
            row[nans] = np.interp(x_idx[nans], x_idx[~nans], row[~nans])

    return grid, coverage


def estimate_oscillation_period_s(
    speed_grid: np.ndarray,
    dt_s: float = DEFAULT_DT_S,
    min_period_s: float = 20.0,
    max_period_fraction: float = 0.75,
    min_peak_height: float = 0.05,
) -> float:
    """Continuous oscillation-period estimate from temporal autocorrelation.

    Each fixed-position speed series is linearly detrended. Its
    autocorrelation is computed with an FFT, normalized by the number of
    overlapping samples (unbiased) and by its lag-0 value, and averaged
    across positions with weights equal to each position's variance.

    The period is the lag of the first prominent positive peak after the
    first zero-crossing of the averaged autocorrelation, refined by
    parabolic interpolation through the peak and its two neighbours. Unlike
    an unpadded periodogram, this does not snap to coarse FFT bins.
    Lags are searched from min_period_s up to max_period_fraction of the
    window. Returns NaN when no positive peak is found.
    """
    grid = np.asarray(speed_grid, dtype=float)
    nt, nx = grid.shape
    cols = []
    for j in range(nx):
        col = grid[:, j]
        good = np.isfinite(col)
        if good.sum() < 4:
            continue
        if not good.all():
            idx = np.arange(nt)
            col = np.interp(idx, idx[good], col[good])
        cols.append(col)
    if not cols:
        return float("nan")
    a = np.asarray(cols).T
    t = np.arange(nt, dtype=float)
    # linear detrend per column
    tc = t - t.mean()
    slope = (tc[:, None] * (a - a.mean(axis=0))).sum(axis=0) / np.sum(tc * tc)
    a = a - a.mean(axis=0) - tc[:, None] * slope
    var = np.var(a, axis=0)
    if float(var.sum()) <= 1e-12:
        return float("nan")
    nfft = 1 << int(np.ceil(np.log2(2 * nt)))
    F = np.fft.rfft(a, n=nfft, axis=0)
    ac = np.fft.irfft(np.abs(F) ** 2, n=nfft, axis=0)[:nt]
    ac = ac / np.arange(nt, 0, -1)[:, None]
    ac0 = np.where(ac[0] > 0, ac[0], 1.0)
    ac = ac / ac0[None, :]
    r = (ac * var).sum(axis=1) / var.sum()

    max_lag = int(min(nt - 2, np.floor(max_period_fraction * nt)))
    z = None
    for k in range(1, max_lag + 1):
        if r[k] <= 0.0:
            z = k
            break
    if z is None:
        return float("nan")
    min_lag = max(2, int(np.ceil(min_period_s / dt_s)))
    for k in range(max(z + 1, min_lag), max_lag + 1):
        if r[k] > r[k - 1] and r[k] >= r[k + 1] and r[k] >= min_peak_height:
            y0, y1, y2 = r[k - 1], r[k], r[k + 1]
            denom = y0 - 2.0 * y1 + y2
            off = 0.5 * (y0 - y2) / denom if denom != 0 else 0.0
            off = float(np.clip(off, -1.0, 1.0))
            return float((k + off) * dt_s)
    return float("nan")


def measure_waves(
    speed_grid_mps: np.ndarray,
    dt_s: float = DEFAULT_DT_S,
    dx_m: float = DEFAULT_DX_M,
    periodic: bool = False,
    speed_range_kmh: tuple[float, float] = DEFAULT_SPEED_RANGE_KMH,
    speed_step_kmh: float = DEFAULT_SPEED_STEP_KMH,
    lags_s: Sequence[int] = DEFAULT_LAGS_S,
    jam_threshold_kmh: float = DEFAULT_JAM_THRESH_KMH,
    corr_threshold: float = DEFAULT_CORR_THRESH,
    amp_threshold_kmh: float = DEFAULT_AMP_THRESH_KMH,
    grid_coverage: float = 1.0,
) -> WaveMetrics:
    """Measure backward wave speed, period, amplitude, and jam fraction.

    .. warning::
        **Biased wave-speed estimator (kept for reproducibility only).**
        ``measure_waves`` subtracts a single global mean and uses linear spatial
        interpolation, which pulls speeds toward 0 km/h in the presence of fixed
        slow zones and biases estimates toward integer-grid-aligned speeds under
        cell noise (9/30 within 1 km/h on synthetic tests; max error 11.25 km/h).
        For unbiased wave speeds, use
        ``phase6_i24.wave_estimator.estimate_wave_speed_integer_lag`` (30/30
        within 1 km/h; max error 0.33 km/h). See
        ``docs/WAVE_SPEED_CORRECTION.md``.

    This single function is applied identically to both real highway speed
    grids (periodic=False) and simulated ring-road grids (periodic=True).
    """
    grid = np.asarray(speed_grid_mps, dtype=float)
    if grid.ndim != 2:
        raise ValueError(f"Expected 2D speed grid, got shape {grid.shape}")
    nt, nx = grid.shape
    if nt < 20 or nx < 10:
        raise ValueError(f"Grid too small for wave measurement: {grid.shape}")

    v_kmh = grid * 3.6
    mean_v = float(np.nanmean(v_kmh))
    std_v = float(np.nanstd(v_kmh))
    p10, p90 = [float(x) for x in np.nanpercentile(v_kmh, [10, 90])]
    amp = p90 - p10
    jam_frac = float(np.nanmean(v_kmh < jam_threshold_kmh))

    anomaly = np.nan_to_num(grid - np.nanmean(grid), nan=0.0)
    c_min, c_max = speed_range_kmh
    n_c = int(round((c_max - c_min) / speed_step_kmh)) + 1
    c_candidates = np.linspace(c_min, c_max, n_c)
    x_idx = np.arange(nx, dtype=float)

    scores = np.full(n_c, np.nan, dtype=float)
    for ci, c_kmh in enumerate(c_candidates):
        c_mps = c_kmh / 3.6
        r_lags: list[float] = []
        for lag_s in lags_s:
            ls = int(round(lag_s / dt_s))
            if ls <= 0 or ls >= nt // 2:
                continue
            shift_bins = (c_mps * lag_s) / dx_m
            a0 = anomaly[:-ls]
            a1 = anomaly[ls:]
            if periodic:
                xs = (x_idx + shift_bins) % nx
                i0 = np.floor(xs).astype(int) % nx
                i1 = (i0 + 1) % nx
                w = xs - np.floor(xs)
                a1s = (1.0 - w) * a1[:, i0] + w * a1[:, i1]
                f0 = a0.ravel()
                f1 = a1s.ravel()
            else:
                xs = x_idx + shift_bins
                valid = (xs >= 0.0) & (xs <= nx - 1.0)
                if int(np.sum(valid)) < 8:
                    continue
                xv = xs[valid]
                i0 = np.floor(xv).astype(int)
                i1 = np.minimum(i0 + 1, nx - 1)
                w = xv - i0
                a1s = (1.0 - w) * a1[:, i0] + w * a1[:, i1]
                f0 = a0[:, valid].ravel()
                f1 = a1s.ravel()
            denom = float(np.sqrt(np.sum(f0 * f0) * np.sum(f1 * f1)))
            if denom > 1e-12:
                r_lags.append(float(np.sum(f0 * f1) / denom))
        if r_lags:
            scores[ci] = float(np.mean(r_lags))

    if np.all(np.isnan(scores)):
        raw_c = float("nan")
        corr_peak = 0.0
    else:
        best_i = int(np.nanargmax(scores))
        raw_c = float(c_candidates[best_i])
        corr_peak = float(scores[best_i])

    wave_r2 = float(max(0.0, corr_peak) ** 2)
    wave_detected = bool(
        np.isfinite(raw_c)
        and (corr_peak >= corr_threshold)
        and (amp >= amp_threshold_kmh)
    )
    wave_c = raw_c if wave_detected else float("nan")

    scored_duration_s = float(nt * dt_s)
    if std_v > 0.5:
        period_s = estimate_oscillation_period_s(grid, dt_s=dt_s)
    else:
        period_s = float("nan")
    if np.isfinite(period_s) and period_s > 0:
        period_cycles = scored_duration_s / period_s
    else:
        period_cycles = float("nan")
    period_low_confidence = bool(
        (not np.isfinite(period_cycles)) or period_cycles < MIN_CONFIDENT_CYCLES
    )

    return WaveMetrics(
        wave_detected=wave_detected,
        wave_speed_kmh=wave_c,
        raw_wave_speed_kmh=raw_c,
        wave_corr_peak=corr_peak,
        wave_r2=wave_r2,
        oscillation_period_s=period_s,
        period_cycles=period_cycles,
        period_low_confidence=period_low_confidence,
        scored_duration_s=scored_duration_s,
        speed_drop_kmh=amp,
        mean_speed_kmh=mean_v,
        speed_std_kmh=std_v,
        p10_speed_kmh=p10,
        p90_speed_kmh=p90,
        jam_fraction=jam_frac,
        grid_coverage=grid_coverage,
    )


def summarize_ci(values: Iterable[float]) -> dict:
    """Compute n, mean, std, 95% Student-t CI, median, and IQR over finite values."""
    arr = np.asarray([v for v in values if v is not None and np.isfinite(v)], dtype=float)
    n = int(arr.size)
    if n == 0:
        return {
            "n": 0,
            "mean": None,
            "std": None,
            "ci95_half": None,
            "ci95_low": None,
            "ci95_high": None,
            "median": None,
            "iqr": [None, None],
        }
    mean = float(np.mean(arr))
    std = float(np.std(arr, ddof=1)) if n > 1 else 0.0
    if n > 1:
        t_crit = float(stats.t.ppf(0.975, df=n - 1))
        half = t_crit * std / np.sqrt(n)
    else:
        half = 0.0
    q25, q50, q75 = [float(x) for x in np.percentile(arr, [25, 50, 75])]
    return {
        "n": n,
        "mean": round(mean, 3),
        "std": round(std, 3),
        "ci95_half": round(float(half), 3),
        "ci95_low": round(float(mean - half), 3),
        "ci95_high": round(float(mean + half), 3),
        "median": round(q50, 3),
        "iqr": [round(q25, 3), round(q75, 3)],
    }


def evaluate_open_corridor_dataframe(
    df: pd.DataFrame,
    lanes: Sequence[int] = MAINLINE_LANES,
    x_min_m: float = US101_X_MIN_M,
    x_max_m: float = US101_X_MAX_M,
    t_margin_s: float = US101_T_MARGIN_S,
    t_col: str = "t_s",
    x_col: str = "y_smooth_m",
    v_col: str = "v_smooth_mps",
    period_col: str = "period",
    lane_col: str = "lane_id",
    frame_col: str = "frame_id",
) -> tuple[list[dict], dict[tuple[int, int], np.ndarray]]:
    """Evaluate wave metrics & density per (period, lane) on open-road trajectories.

    Designed for NGSIM US-101 and ready for I-24 MOTION once available.
    """
    records: list[dict] = []
    grids: dict[tuple[int, int], np.ndarray] = {}
    section_km = (x_max_m - x_min_m) / 1000.0

    for period in sorted(df[period_col].unique()):
        mp = df[(df[period_col] == period) & (df[lane_col].isin(lanes))]
        t0 = float(mp[t_col].min()) + t_margin_s
        t1 = float(mp[t_col].max()) - t_margin_s
        for lane in lanes:
            ml = mp[mp[lane_col] == lane]
            in_sec = ml[
                (ml[x_col] >= x_min_m)
                & (ml[x_col] <= x_max_m)
                & (ml[t_col] >= t0)
                & (ml[t_col] <= t1)
            ]
            per_frame_counts = in_sec.groupby(frame_col).size()
            density_veh_per_km = (
                float(per_frame_counts.mean() / section_km)
                if len(per_frame_counts) > 0
                else float("nan")
            )

            grid, cov = bin_trajectories_to_grid(
                ml[t_col].to_numpy(),
                ml[x_col].to_numpy(),
                ml[v_col].to_numpy(),
                dt_s=DEFAULT_DT_S,
                dx_m=DEFAULT_DX_M,
                x_min=x_min_m,
                x_max=x_max_m,
                t_min=t0,
                t_max=t1,
            )
            wm = measure_waves(grid, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M, periodic=False, grid_coverage=cov)
            grids[(int(period), int(lane))] = grid
            rec = {
                "period": int(period),
                "period_label": US101_PERIOD_NAMES.get(int(period), f"Period {period}"),
                "lane": int(lane),
                "density_veh_per_km": round(density_veh_per_km, 2),
                **asdict(wm),
            }
            records.append(rec)
    return records, grids


def run_one_sim_wave(args: tuple[int, int, str, float, float, float]) -> dict:
    """Run one all-human periodic loop seed and return unified wave metrics."""
    seed, n_cars, driver_params, road_length_m, duration_s, warmup_s = args
    cfg = CorridorConfig(
        n_cars=n_cars,
        road_length_m=road_length_m,
        duration_s=duration_s,
        warmup_s=warmup_s,
        seed=seed,
        driver_params=driver_params,
    )
    res = run_simulation(
        cfg,
        controller="human",
        penetration_rate=0.0,
        record_trajectories=True,
        record_stride=1,  # 10 Hz, identical to NGSIM US-101
    )
    # Canonical vehicle-weighted simulator metrics from highway_env.py on the
    # standard benchmark window (420 s run, scored t in [200, 420] s).
    canon = run_simulation(
        CorridorConfig(
            n_cars=n_cars,
            road_length_m=road_length_m,
            duration_s=CANONICAL_DURATION_S,
            warmup_s=CANONICAL_WARMUP_S,
            seed=seed,
            driver_params=driver_params,
        ),
        controller="human",
        penetration_rate=0.0,
    )
    mask = res.t_hist >= warmup_s
    t_flat = np.repeat(res.t_hist[mask], n_cars)
    x_flat = res.x_hist[mask].ravel()
    v_flat = res.v_hist[mask].ravel()
    grid, cov = bin_trajectories_to_grid(
        t_flat,
        x_flat,
        v_flat,
        dt_s=DEFAULT_DT_S,
        dx_m=DEFAULT_DX_M,
        x_min=0.0,
        x_max=road_length_m,
        t_min=warmup_s,
        t_max=duration_s,
    )
    wm = measure_waves(grid, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M, periodic=True, grid_coverage=cov)
    out = {
        "seed": seed,
        "n_cars": n_cars,
        "density_veh_per_km": round(n_cars / (road_length_m / 1000.0), 2),
        "driver_params": driver_params,
        # Long-window (3,400 s) vehicle-weighted metrics, kept for reference.
        "long_window_vehicle_mean_speed_kmh": float(res.metrics["mean_speed_kmh"]),
        "long_window_hard_brake_events": float(res.metrics["hard_brake_events"]),
        # Canonical vehicle-weighted SimResult metrics (220 s scored window).
        "vehicle_mean_speed_kmh": float(canon.metrics["mean_speed_kmh"]),
        "vehicle_speed_std_kmh": float(canon.metrics["speed_std_kmh"]),
        "hard_brake_events": float(canon.metrics["hard_brake_events"]),
        "collisions": float(max(res.metrics["collisions"], canon.metrics["collisions"])),
        # Space-time grid mean speed (same method as real US-101).
        "grid_mean_speed_kmh": float(wm.mean_speed_kmh),
        **asdict(wm),
    }
    rec = out
    # Early window [200, 600] s = the 400 s window scored in PR #21, kept so
    # the old numbers stay visible next to the long-run numbers.
    em = (res.t_hist >= warmup_s) & (res.t_hist < warmup_s + EARLY_WINDOW_S)
    eg, ecov = bin_trajectories_to_grid(
        np.repeat(res.t_hist[em], n_cars),
        res.x_hist[em].ravel(),
        res.v_hist[em].ravel(),
        dt_s=DEFAULT_DT_S,
        dx_m=DEFAULT_DX_M,
        x_min=0.0,
        x_max=road_length_m,
        t_min=warmup_s,
        t_max=warmup_s + EARLY_WINDOW_S,
    )
    ew = measure_waves(eg, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M, periodic=True, grid_coverage=ecov)
    rec.update({
        "early_window_wave_detected": bool(ew.wave_detected),
        "early_window_wave_speed_kmh": float(ew.wave_speed_kmh),
        "early_window_speed_drop_kmh": float(ew.speed_drop_kmh),
        "early_window_speed_std_kmh": float(ew.speed_std_kmh),
        "early_window_jam_fraction": float(ew.jam_fraction),
        "early_window_grid_mean_speed_kmh": float(ew.mean_speed_kmh),
    })
    c = wm.wave_speed_kmh if wm.wave_detected else wm.raw_wave_speed_kmh
    if np.isfinite(c) and c != 0.0:
        lap = road_length_m / (abs(c) / 3.6)
        out_ring = {
            "ring_lap_time_s": float(lap),
            "ring_lap_over_period": (
                float(lap / wm.oscillation_period_s)
                if np.isfinite(wm.oscillation_period_s) and wm.oscillation_period_s > 0
                else float("nan")
            ),
        }
    else:
        out_ring = {"ring_lap_time_s": float("nan"), "ring_lap_over_period": float("nan")}
    rec.update(out_ring)
    return rec


def summarize_group(label: str, records: list[dict]) -> dict:
    """Aggregate wave metrics across lane-periods or random seeds."""
    n_total = len(records)
    detected = [r for r in records if r["wave_detected"]]
    return {
        "label": label,
        "n_runs": n_total,
        "density_veh_per_km": summarize_ci(r["density_veh_per_km"] for r in records),
        "mean_speed_kmh": summarize_ci(r["mean_speed_kmh"] for r in records),
        "speed_std_kmh": summarize_ci(r["speed_std_kmh"] for r in records),
        "speed_drop_kmh": summarize_ci(r["speed_drop_kmh"] for r in records),
        "jam_fraction": summarize_ci(r["jam_fraction"] for r in records),
        "wave_detected_count": len(detected),
        "wave_detected_pct": round(100.0 * len(detected) / max(n_total, 1), 1),
        "wave_speed_kmh": summarize_ci(r["wave_speed_kmh"] for r in detected),
        "wave_corr_peak": summarize_ci(r["wave_corr_peak"] for r in records),
        "wave_r2": summarize_ci(r["wave_r2"] for r in records),
        # Period is a diagnostic only (ring period = lap time / number of jams).
        "oscillation_period_s": summarize_ci(r["oscillation_period_s"] for r in detected),
        "period_cycles": summarize_ci(r["period_cycles"] for r in detected),
        "period_low_confidence_count": int(sum(1 for r in detected if r["period_low_confidence"])),
        "period_low_confidence": bool(
            len(detected) == 0
            or sum(1 for r in detected if r["period_low_confidence"]) * 2 > len(detected)
        ),
        "scored_duration_s": summarize_ci(r["scored_duration_s"] for r in records),
        "grid_mean_speed_kmh": summarize_ci(r["mean_speed_kmh"] for r in records),
        "vehicle_mean_speed_kmh": (
            summarize_ci(r["vehicle_mean_speed_kmh"] for r in records)
            if records and "vehicle_mean_speed_kmh" in records[0]
            else None
        ),
        "vehicle_speed_std_kmh": (
            summarize_ci(r["vehicle_speed_std_kmh"] for r in records)
            if records and "vehicle_speed_std_kmh" in records[0]
            else None
        ),
        "early_window_400s": (
            {
                "window_s": [SIM_WARMUP_S, SIM_WARMUP_S + EARLY_WINDOW_S],
                "wave_detected_pct": round(
                    100.0 * sum(1 for r in records if r["early_window_wave_detected"]) / max(n_total, 1), 1
                ),
                "wave_speed_kmh": summarize_ci(
                    r["early_window_wave_speed_kmh"] for r in records if r["early_window_wave_detected"]
                ),
                "speed_drop_kmh": summarize_ci(r["early_window_speed_drop_kmh"] for r in records),
                "speed_std_kmh": summarize_ci(r["early_window_speed_std_kmh"] for r in records),
                "jam_fraction": summarize_ci(r["early_window_jam_fraction"] for r in records),
                "grid_mean_speed_kmh": summarize_ci(r["early_window_grid_mean_speed_kmh"] for r in records),
            }
            if records and "early_window_speed_drop_kmh" in records[0]
            else None
        ),
        "ring_lap_time_s": (
            summarize_ci(r["ring_lap_time_s"] for r in detected)
            if detected and "ring_lap_time_s" in detected[0]
            else None
        ),
        "hard_brake_events": (
            summarize_ci(r["hard_brake_events"] for r in records)
            if records and "hard_brake_events" in records[0]
            else None
        ),
        "total_collisions": (
            int(sum(r["collisions"] for r in records))
            if records and "collisions" in records[0]
            else 0
        ),
    }


def _sim_grid_for_plot(n_cars: int, driver_params: str, seed: int = 42) -> tuple[np.ndarray, WaveMetrics]:
    cfg = CorridorConfig(
        n_cars=n_cars,
        road_length_m=SIM_ROAD_LENGTH_M,
        duration_s=SIM_DURATION_S,
        warmup_s=SIM_WARMUP_S,
        seed=seed,
        driver_params=driver_params,
    )
    res = run_simulation(cfg, controller="human", record_trajectories=True, record_stride=1)
    mask = res.t_hist >= SIM_WARMUP_S
    t_flat = np.repeat(res.t_hist[mask], n_cars)
    x_flat = res.x_hist[mask].ravel()
    v_flat = res.v_hist[mask].ravel()
    grid_full, cov = bin_trajectories_to_grid(
        t_flat,
        x_flat,
        v_flat,
        dt_s=DEFAULT_DT_S,
        dx_m=DEFAULT_DX_M,
        x_min=0.0,
        x_max=SIM_ROAD_LENGTH_M,
        t_min=SIM_WARMUP_S,
        t_max=SIM_DURATION_S,
    )
    wm = measure_waves(grid_full, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M, periodic=True, grid_coverage=cov)
    return grid_full, wm


def make_spacetime_figure(
    real_grid: np.ndarray,
    real_metrics: WaveMetrics,
    real_meta: str,
    def_grid_full: np.ndarray,
    def_metrics: WaveMetrics,
    cal_grid_full: np.ndarray,
    cal_metrics: WaveMetrics,
    def_seed: int = 42,
    cal_seed: int = 42,
    out_path: Path = FIG_OUT,
) -> None:
    """Create 3-panel space-time speed comparison on identical 400 s x 560 m scale."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    n_t_plot = min(400, real_grid.shape[0], def_grid_full.shape[0], cal_grid_full.shape[0])
    # Show a developed-flow slice from the middle of the long simulated run
    # (the metrics in each panel are computed over the full long window).
    sim_off = max(0, (min(def_grid_full.shape[0], cal_grid_full.shape[0]) - n_t_plot) // 2)
    sim_t0 = SIM_WARMUP_S + sim_off * DEFAULT_DT_S
    n_x_plot = real_grid.shape[1]  # 56 bins = 560 m

    t_start_real = max(0, (real_grid.shape[0] - n_t_plot) // 2)
    panels = [
        (
            f"Real NGSIM US-101\n({real_meta})",
            real_grid[t_start_real : t_start_real + n_t_plot, :n_x_plot] * 3.6,
            real_metrics,
        ),
        (
            f"Sim - Old Default IDM\n(50 veh/km, 560 m slice, seed {def_seed}, t = {sim_t0:.0f}-{sim_t0 + n_t_plot:.0f} s)",
            def_grid_full[sim_off : sim_off + n_t_plot, :n_x_plot] * 3.6,
            def_metrics,
        ),
        (
            f"Sim - Calibrated US-101 IDM\n(50 veh/km, 560 m slice, seed {cal_seed}, t = {sim_t0:.0f}-{sim_t0 + n_t_plot:.0f} s)",
            cal_grid_full[sim_off : sim_off + n_t_plot, :n_x_plot] * 3.6,
            cal_metrics,
        ),
    ]

    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.9), sharey=True, constrained_layout=True)
    im = None
    for ax, (title, g_kmh, wm) in zip(axes, panels):
        extent = [0.0, n_t_plot * DEFAULT_DT_S, 0.0, n_x_plot * DEFAULT_DX_M]
        im = ax.imshow(
            g_kmh.T,
            origin="lower",
            aspect="auto",
            extent=extent,
            cmap="RdYlBu",
            vmin=0.0,
            vmax=75.0,
            interpolation="nearest",
        )
        ax.set_title(title, fontsize=11, fontweight="bold", pad=8)
        ax.set_xlabel("Time (s)", fontsize=10)
        ax.set_ylim(0.0, n_x_plot * DEFAULT_DX_M)

        c_kmh = wm.wave_speed_kmh if np.isfinite(wm.wave_speed_kmh) else wm.raw_wave_speed_kmh
        if np.isfinite(c_kmh):
            c_mps = c_kmh / 3.6
            t_line = np.array([170.0, 255.0])
            x_start = 470.0
            x_line = np.clip(x_start + c_mps * (t_line - t_line[0]), 15.0, n_x_plot * DEFAULT_DX_M - 15.0)
            ax.plot(t_line, x_line, color="black", linestyle="--", linewidth=2.2)
            ax.plot(t_line, x_line, color="white", linestyle=":", linewidth=1.2)
            slope_txt = f"c = {c_kmh:.1f} km/h | r = {wm.wave_corr_peak:.2f}"
        else:
            slope_txt = "No wave detected"

        box_txt = (
            f"{slope_txt}\n"
            f"p90-p10 = {wm.speed_drop_kmh:.1f} km/h\n"
            f"std = {wm.speed_std_kmh:.1f} km/h | jam = {wm.jam_fraction*100:.1f}%"
        )
        ax.text(
            0.03,
            0.97,
            box_txt,
            transform=ax.transAxes,
            va="top",
            ha="left",
            fontsize=8.5,
            bbox=dict(boxstyle="round,pad=0.35", facecolor="white", alpha=0.88, edgecolor="#333333"),
        )

    axes[0].set_ylabel("Road position x (m) - traffic flows upward", fontsize=10)
    cbar = fig.colorbar(im, ax=axes, shrink=0.92, pad=0.015)
    cbar.set_label("Vehicle speed (km/h)", fontsize=10)
    fig.suptitle(
        "Space-Time Speed Field: Real US-101 vs Old Default Sim vs Calibrated US-101 Sim",
        fontsize=12.5,
        fontweight="bold",
    )
    fig.savefig(out_path, dpi=180)
    plt.close(fig)


def run_wave_validation(
    raw_path: Path = DEFAULT_RAW,
    seeds: Sequence[int] = SIM_SEEDS,
    n_workers: int | None = None,
) -> dict:
    """Run full Real US-101 vs Simulator wave validation and save artifacts."""
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    if n_workers is None:
        n_workers = min(8, max(1, (os.cpu_count() or 2) - 1))

    print(f"[wave_validation] Loading and smoothing NGSIM US-101 ({raw_path})...")
    df, raw_info = load_raw(raw_path)
    df = add_kinematics(df, T=SMOOTHING_T_S)

    real_records, real_grids = evaluate_open_corridor_dataframe(df)
    by_period = {}
    for p in (1, 2, 3):
        p_recs = [r for r in real_records if r["period"] == p]
        by_period[f"period_{p}"] = summarize_group(US101_PERIOD_NAMES[p], p_recs)

    real_all = summarize_group("Real US-101 (all 15 lane-periods)", real_records)
    real_congested = summarize_group(
        "Real US-101 (Periods 2-3 congested, 10 lane-periods)",
        [r for r in real_records if r["period"] in (2, 3)],
    )

    real_overall_dens = float(real_all["density_veh_per_km"]["mean"])
    matched_n_cars = int(round(real_overall_dens * (SIM_ROAD_LENGTH_M / 1000.0)))
    matched_dens = matched_n_cars / (SIM_ROAD_LENGTH_M / 1000.0)
    print(
        f"[wave_validation] Measured US-101 overall density = {real_overall_dens:.2f} veh/km "
        f"(Period 3 = {by_period['period_3']['density_veh_per_km']['mean']:.2f} veh/km). "
        f"Running {len(seeds)} paired seeds at {matched_dens:.1f} veh/km and 50.0 veh/km..."
    )

    sim_configs = [
        ("sim_default_matched", f"Sim - Old Default ({matched_dens:.0f} veh/km, US-101 avg)", matched_n_cars, "default"),
        ("sim_calibrated_matched", f"Sim - Calibrated US-101 ({matched_dens:.0f} veh/km, US-101 avg)", matched_n_cars, "calibrated"),
        ("sim_default_50", "Sim - Old Default (50 veh/km, Period 3 / benchmark)", 100, "default"),
        ("sim_calibrated_50", "Sim - Calibrated US-101 (50 veh/km, Period 3 / benchmark)", 100, "calibrated"),
    ]

    sim_summaries: dict[str, dict] = {}
    sim_raw_records: dict[str, list[dict]] = {}
    with ProcessPoolExecutor(max_workers=n_workers) as pool:
        for key, label, n_cars, mode in sim_configs:
            tasks = [
                (int(s), n_cars, mode, SIM_ROAD_LENGTH_M, SIM_DURATION_S, SIM_WARMUP_S)
                for s in seeds
            ]
            recs = list(pool.map(run_one_sim_wave, tasks))
            sim_raw_records[key] = recs
            sim_summaries[key] = summarize_group(label, recs)

    rep_key = (3, 2)
    rep_rec = next(r for r in real_records if r["period"] == rep_key[0] and r["lane"] == rep_key[1])
    rep_wm = WaveMetrics(**{k: rep_rec[k] for k in WaveMetrics.__dataclass_fields__})
    def _median_seed(recs: list[dict]) -> int:
        med_amp = float(np.median([r["speed_drop_kmh"] for r in recs]))
        return int(min(recs, key=lambda r: abs(r["speed_drop_kmh"] - med_amp))["seed"])

    def_seed = _median_seed(sim_raw_records["sim_default_50"])
    cal_seed = _median_seed(sim_raw_records["sim_calibrated_50"])
    def_grid, def_wm = _sim_grid_for_plot(100, "default", seed=def_seed)
    cal_grid, cal_wm = _sim_grid_for_plot(100, "calibrated", seed=cal_seed)
    make_spacetime_figure(
        real_grid=real_grids[rep_key],
        real_metrics=rep_wm,
        real_meta=f"Period 3, Lane 2, {rep_rec['density_veh_per_km']:.1f} veh/km",
        def_grid_full=def_grid,
        def_metrics=def_wm,
        cal_grid_full=cal_grid,
        cal_metrics=cal_wm,
        def_seed=def_seed,
        cal_seed=cal_seed,
        out_path=FIG_OUT,
    )

    p3 = by_period["period_3"]
    d50 = sim_summaries["sim_default_50"]
    c50 = sim_summaries["sim_calibrated_50"]
    def _f(summary: dict, key: str) -> float:
        return float(summary[key]["mean"])

    def _rel(sim: float, real: float) -> float:
        return abs(sim - real) / abs(real) if real else float("nan")

    compare_keys = ("wave_speed_kmh", "speed_drop_kmh", "speed_std_kmh")
    err_def = float(np.mean([_rel(_f(d50, k), _f(p3, k)) for k in compare_keys]))
    err_cal = float(np.mean([_rel(_f(c50, k), _f(p3, k)) for k in compare_keys]))
    better = "calibrated US-101 drivers" if err_cal < err_def else "old default drivers"
    verdict = (
        "Comparison uses only wave speed, speed-drop amplitude (p90-p10) and speed std, all from the "
        "same space-time grid method on real and simulated data, scored over the long simulated window "
        f"(t in [{SIM_WARMUP_S:.0f}, {SIM_DURATION_S:.0f}] s). Oscillation period is excluded because on the "
        "closed ring it is set by the ring lap time. "
        f"At 50 veh/km (US-101 Period 3: {p3['density_veh_per_km']['mean']:.1f} veh/km), real US-101 waves travel "
        f"backward at {_f(p3, 'wave_speed_kmh'):.1f} km/h with a {_f(p3, 'speed_drop_kmh'):.1f} km/h speed drop and "
        f"speed std {_f(p3, 'speed_std_kmh'):.1f} km/h. Old default drivers: {_f(d50, 'wave_speed_kmh'):.1f} km/h, "
        f"{_f(d50, 'speed_drop_kmh'):.1f} km/h, std {_f(d50, 'speed_std_kmh'):.1f} km/h "
        f"(mean relative error {err_def*100:.0f}%). Calibrated US-101 drivers: {_f(c50, 'wave_speed_kmh'):.1f} km/h, "
        f"{_f(c50, 'speed_drop_kmh'):.1f} km/h, std {_f(c50, 'speed_std_kmh'):.1f} km/h "
        f"(mean relative error {err_cal*100:.0f}%). The closer driver set is {better}. "
        f"Jam fraction (cells < 20 km/h): real Period 3 {p3['jam_fraction']['mean']*100:.1f}%, "
        f"calibrated {_f(c50, 'jam_fraction')*100:.1f}%, default {_f(d50, 'jam_fraction')*100:.1f}%. "
        "Limitation: the simulator is a 2,000 m closed 1-lane loop; US-101 is a 640 m open 5-lane section."
    )

    payload = {
        "metadata": {
            "grid_dt_s": DEFAULT_DT_S,
            "grid_dx_m": DEFAULT_DX_M,
            "cross_corr_lags_s": list(DEFAULT_LAGS_S),
            "wave_speed_search_kmh": list(DEFAULT_SPEED_RANGE_KMH),
            "wave_speed_step_kmh": DEFAULT_SPEED_STEP_KMH,
            "jam_threshold_kmh": DEFAULT_JAM_THRESH_KMH,
            "wave_detection_rules": {
                "min_corr_peak": DEFAULT_CORR_THRESH,
                "min_speed_drop_kmh": DEFAULT_AMP_THRESH_KMH,
            },
            "us101_smoothing_T_s": SMOOTHING_T_S,
            "us101_section_m": [US101_X_MIN_M, US101_X_MAX_M],
            "sim_seeds": [int(seeds[0]), int(seeds[-1]), len(seeds)],
            "sim_duration_s": SIM_DURATION_S,
            "sim_warmup_s": SIM_WARMUP_S,
            "sim_road_length_m": SIM_ROAD_LENGTH_M,
            "metric_families": {
                "space_time_grid": (
                    "mean_speed_kmh (grid_mean_speed_kmh), speed_std_kmh, speed_drop_kmh, "
                    "jam_fraction and wave_speed_kmh come from the shared 1 s x 10 m space-time "
                    "grid and are computed identically on real US-101 and the simulator. Use these "
                    "for the real-vs-sim comparison."
                ),
                "vehicle_weighted_simulator": (
                    "vehicle_mean_speed_kmh, vehicle_speed_std_kmh and hard_brake_events are "
                    "SimResult metrics from highway_env.py on the canonical window (420 s run, "
                    "scored t in [200, 420] s), the same definition as PR #20 and Phases 2-4. "
                    "Sim-only."
                ),
            },
            "period_note": (
                "oscillation_period_s is a diagnostic only. On the 2,000 m closed ring the period "
                "equals the ring lap time L / |c| divided by the number of jams on the ring, so it "
                "reflects closed-loop geometry and says nothing about open-highway periodicity. "
                "It is never used for real-vs-sim match claims. period_cycles = scored window / "
                "period; estimates with fewer than 3 cycles are flagged low-confidence. Method: "
                "detrended temporal autocorrelation, first prominent positive peak after the first "
                "zero-crossing, parabolic interpolation."
            ),
            "canonical_duration_s": CANONICAL_DURATION_S,
            "canonical_warmup_s": CANONICAL_WARMUP_S,
            "geometry_caveat": (
                "The simulator runs a 2,000 m periodic single-lane closed loop without "
                "on-ramps, off-ramps, or lane-changing disturbances, whereas NGSIM US-101 "
                "is a 640 m open 5-lane freeway section with active weaving and merges."
            ),
            "raw_info": raw_info,
        },
        "i24_motion": I24_MOTION_STATUS,
        "real_us101": {
            "overall": real_all,
            "congested_p2_p3": real_congested,
            "by_period": by_period,
            "lane_period_records": real_records,
        },
        "simulations": {
            "summaries": sim_summaries,
            "seed_records": sim_raw_records,
        },
        "plain_english_verdict": verdict,
    }

    JSON_OUT.write_text(json.dumps(payload, indent=2) + "\n")

    rows_for_csv = [
        by_period["period_1"],
        by_period["period_2"],
        by_period["period_3"],
        real_all,
        sim_summaries["sim_default_matched"],
        sim_summaries["sim_calibrated_matched"],
        sim_summaries["sim_default_50"],
        sim_summaries["sim_calibrated_50"],
    ]
    with CSV_OUT.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "label",
            "n_runs",
            "density_veh_per_km_mean",
            "grid_mean_speed_kmh_mean",
            "speed_std_kmh_mean",
            "speed_drop_kmh_mean",
            "jam_fraction_pct_mean",
            "wave_detected_pct",
            "wave_speed_kmh_mean",
            "wave_speed_kmh_ci95_half",
            "wave_r2_mean",
            "period_diagnostic_s_mean",
            "period_diagnostic_s_ci95_half",
            "period_cycles_mean",
            "period_cycles_ci95_half",
            "period_low_confidence",
            "scored_duration_s_mean",
            "vehicle_mean_speed_kmh_canonical_mean",
            "canonical_hard_brakes_mean",
        ])
        for row in rows_for_csv:
            veh = row.get("vehicle_mean_speed_kmh") or {}
            hb = row.get("hard_brake_events") or {}
            writer.writerow([
                row["label"],
                row["n_runs"],
                row["density_veh_per_km"]["mean"],
                row["mean_speed_kmh"]["mean"],
                row["speed_std_kmh"]["mean"],
                row["speed_drop_kmh"]["mean"],
                round((row["jam_fraction"]["mean"] or 0.0) * 100.0, 2),
                row["wave_detected_pct"],
                row["wave_speed_kmh"]["mean"],
                row["wave_speed_kmh"]["ci95_half"],
                row["wave_r2"]["mean"],
                row["oscillation_period_s"]["mean"],
                row["oscillation_period_s"]["ci95_half"],
                row["period_cycles"]["mean"],
                row["period_cycles"]["ci95_half"],
                row["period_low_confidence"],
                row["scored_duration_s"]["mean"],
                veh.get("mean") if isinstance(veh, dict) else None,
                hb.get("mean") if isinstance(hb, dict) else None,
            ])

    print(f"[wave_validation] Wrote {JSON_OUT}, {CSV_OUT}, and {FIG_OUT}")
    return payload


def main() -> None:
    parser = argparse.ArgumentParser(description="Phase 5 Part 3A: Real US-101 vs Sim wave validation")
    parser.add_argument("--raw-path", type=Path, default=DEFAULT_RAW)
    parser.add_argument("--workers", type=int, default=None)
    args = parser.parse_args()
    payload = run_wave_validation(raw_path=args.raw_path, n_workers=args.workers)
    print("\n=== WAVE VALIDATION SUMMARY ===")
    for name, s in [
        ("Real US-101 P1", payload["real_us101"]["by_period"]["period_1"]),
        ("Real US-101 P2", payload["real_us101"]["by_period"]["period_2"]),
        ("Real US-101 P3", payload["real_us101"]["by_period"]["period_3"]),
        ("Real US-101 All", payload["real_us101"]["overall"]),
        ("Sim Default (matched)", payload["simulations"]["summaries"]["sim_default_matched"]),
        ("Sim Calib (matched)", payload["simulations"]["summaries"]["sim_calibrated_matched"]),
        ("Sim Default (50)", payload["simulations"]["summaries"]["sim_default_50"]),
        ("Sim Calib (50)", payload["simulations"]["summaries"]["sim_calibrated_50"]),
    ]:
        ws = s["wave_speed_kmh"]
        ws_str = f"{ws['mean']:.1f} +/- {ws['ci95_half']:.1f}" if ws["mean"] is not None else "n/a"
        per = s["oscillation_period_s"]
        per_str = f"{per['mean']:.0f}s" if per["mean"] is not None else "n/a"
        print(
            f"{name:22s} | dens={s['density_veh_per_km']['mean']:4.1f} | "
            f"v={s['mean_speed_kmh']['mean']:4.1f} | std={s['speed_std_kmh']['mean']:4.1f} | "
            f"amp={s['speed_drop_kmh']['mean']:4.1f} | jam={s['jam_fraction']['mean']*100:4.1f}% | "
            f"det={s['wave_detected_pct']:5.1f}% | c={ws_str:14s} | T={per_str}"
        )
    print("\nVerdict:", payload["plain_english_verdict"])


if __name__ == "__main__":
    main()
