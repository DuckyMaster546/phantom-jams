"""Unit tests for the integer-lag wave-speed estimator and measure_waves bias reproduction."""

from __future__ import annotations

import numpy as np
import pytest

from phase5_trajectories.wave_validation import measure_waves
from phase6_i24.wave_estimator import estimate_wave_speed_integer_lag


def _make_synthetic_grid(
    c_kmh: float,
    period_s: float = 900.0,
    v_mean_kmh: float = 45.0,
    half_amp_kmh: float = 25.0,
    nt_s: float = 8700.0,
    len_m: float = 3000.0,
    dt_s: float = 5.0,
    dx_m: float = 20.0,
    noise_mps: float = 0.0,
    slow_zone: bool = False,
    missing_frac: float = 0.0,
    seed: int = 0,
) -> np.ndarray:
    rng = np.random.default_rng(seed)
    nt = int(round(nt_s / dt_s))
    nx = int(round(len_m / dx_m))
    t = np.arange(nt, dtype=float)[:, None] * dt_s
    x = np.arange(nx, dtype=float)[None, :] * dx_m
    c_mps = c_kmh / 3.6
    lam = abs(c_mps) * period_s
    v_mps = (v_mean_kmh + half_amp_kmh * np.sin(2.0 * np.pi * (x - c_mps * t) / lam)) / 3.6
    if slow_zone:
        x0 = 0.4 * len_m
        v_mps -= (20.0 / 3.6) * np.exp(-0.5 * ((x - x0) / 180.0) ** 2)
    v_mps = np.clip(v_mps, 1.0, 36.0)
    if noise_mps > 0.0:
        v_mps = np.clip(v_mps + rng.normal(0.0, noise_mps, size=v_mps.shape), 0.0, 40.0)
    if missing_frac > 0.0:
        v_mps = v_mps.copy()
        v_mps[rng.random(v_mps.shape) < missing_frac] = np.nan
    return v_mps


def test_reproduce_measure_waves_bias_with_slow_zone_and_noise() -> None:
    """Confirms the reported measure_waves bias on a true -20 km/h wave."""
    # Clean: recovers exact -20.0 km/h
    clean = _make_synthetic_grid(-20.0, dt_s=5.0, dx_m=20.0, noise_mps=0.0, slow_zone=False)
    wm_clean = measure_waves(clean, dt_s=5.0, dx_m=20.0, periodic=False)
    assert wm_clean.raw_wave_speed_kmh == pytest.approx(-20.0, abs=0.25)

    # With 2 m/s cell noise + fixed slow zone: pulled strongly toward 0 km/h
    biased = _make_synthetic_grid(-20.0, dt_s=5.0, dx_m=20.0, noise_mps=2.0, slow_zone=True, seed=42)
    wm_biased = measure_waves(biased, dt_s=5.0, dx_m=20.0, periodic=False)
    assert abs(wm_biased.raw_wave_speed_kmh - (-20.0)) > 4.0


@pytest.mark.parametrize("c_true", [-10.0, -13.0, -16.0, -20.0, -24.0])
def test_integer_lag_estimator_recovers_negative_speeds_with_slow_zone_and_missing(c_true: float) -> None:
    grid = _make_synthetic_grid(
        c_true,
        dt_s=5.0,
        dx_m=20.0,
        noise_mps=2.0,
        slow_zone=True,
        missing_frac=0.20,
        seed=int(abs(c_true) * 10),
    )
    res = estimate_wave_speed_integer_lag(
        grid,
        dt_s=5.0,
        dx_m=20.0,
        min_dist_m=300.0,
        max_dist_m=1200.0,
        block_s=300.0,
        n_boot=60,
        seed=42,
    )
    assert res.wave_detected is True
    assert abs(res.wave_speed_kmh - c_true) <= 1.0
    assert res.fit_r2 > 0.98
    assert res.ci95_low_kmh < res.ci95_high_kmh


def test_integer_lag_estimator_allows_positive_speed() -> None:
    # Flipped spatial axis turns -20 km/h backward wave into +20 km/h forward wave
    grid = _make_synthetic_grid(-20.0, dt_s=5.0, dx_m=20.0, noise_mps=0.5, slow_zone=True, seed=9)[:, ::-1]
    res = estimate_wave_speed_integer_lag(
        grid, dt_s=5.0, dx_m=20.0, min_dist_m=300.0, max_dist_m=1200.0, n_boot=40, seed=9
    )
    assert res.wave_detected is True
    assert abs(res.wave_speed_kmh - 20.0) <= 1.0


def test_integer_lag_estimator_exact_on_clean_us101_scale_section() -> None:
    grid = _make_synthetic_grid(
        -15.4,
        period_s=260.0,
        nt_s=900.0,
        len_m=560.0,
        dt_s=1.0,
        dx_m=10.0,
        noise_mps=0.5,
        slow_zone=False,
        missing_frac=0.0,
        seed=1,
    )
    res = estimate_wave_speed_integer_lag(
        grid, dt_s=1.0, dx_m=10.0, min_dist_m=100.0, max_dist_m=400.0, block_s=150.0, n_boot=40, seed=1
    )
    assert res.wave_detected is True
    assert abs(res.wave_speed_kmh - (-15.4)) <= 0.5
