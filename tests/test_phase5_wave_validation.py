"""Unit tests for Phase 5 Part 3A (wave validation) and Part 3B (density sweep)."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from phase5_trajectories.density_sweep import (
    DENSITIES_VEH_PER_KM,
    JSON_OUT as DENSITY_JSON,
    CSV_OUT as DENSITY_CSV,
    FIG_OUT as DENSITY_FIG,
    identify_calibrated_jam_density,
)
from phase5_trajectories.wave_validation import (
    CSV_OUT as WAVE_CSV,
    FIG_OUT as WAVE_FIG,
    JSON_OUT as WAVE_JSON,
    bin_trajectories_to_grid,
    measure_waves,
    summarize_ci,
)


def _make_synthetic_wave(
    c_kmh: float,
    period_s: float,
    v_mean_kmh: float = 35.0,
    half_amp_kmh: float = 18.0,
    nt: int = 400,
    nx: int = 80,
    dt_s: float = 1.0,
    dx_m: float = 10.0,
) -> np.ndarray:
    """Create a clean backward-propagating sinusoidal speed wave grid (m/s)."""
    t = np.arange(nt, dtype=float)[:, None] * dt_s
    x = np.arange(nx, dtype=float)[None, :] * dx_m
    c_mps = c_kmh / 3.6
    wavelength_m = abs(c_mps) * period_s
    phase = 2.0 * np.pi * (x - c_mps * t) / wavelength_m
    v_kmh = np.clip(v_mean_kmh + half_amp_kmh * np.sin(phase), 0.0, 120.0)
    return v_kmh / 3.6


@pytest.mark.parametrize("c_true_kmh,period_true_s", [(-15.0, 80.0), (-20.0, 100.0)])
@pytest.mark.parametrize("periodic", [False, True])
def test_measure_waves_recovers_synthetic_wave(c_true_kmh: float, period_true_s: float, periodic: bool) -> None:
    nx = 200 if periodic else 60
    if periodic:
        # Ensure integer number of wavelengths fits cleanly on periodic ring
        c_mps = c_true_kmh / 3.6
        lam = abs(c_mps) * period_true_s
        n_waves = max(1, int(round((nx * 10.0) / lam)))
        period_true_s = (nx * 10.0 / n_waves) / abs(c_mps)
    grid = _make_synthetic_wave(
        c_kmh=c_true_kmh,
        period_s=period_true_s,
        v_mean_kmh=35.0,
        half_amp_kmh=18.0,
        nt=400,
        nx=nx,
    )
    wm = measure_waves(grid, dt_s=1.0, dx_m=10.0, periodic=periodic)
    assert wm.wave_detected is True
    assert abs(wm.wave_speed_kmh - c_true_kmh) <= 0.5
    assert wm.wave_corr_peak > 0.95
    assert wm.wave_r2 > 0.90
    assert abs(wm.oscillation_period_s - period_true_s) / period_true_s < 0.12
    # For a sinusoid of half-amplitude 18 km/h, p90 - p10 = 2 * 18 * sin(0.4*pi) ~ 34.2 km/h
    assert 30.0 <= wm.speed_drop_kmh <= 36.5
    assert 0.05 < wm.jam_fraction < 0.40


def test_measure_waves_flat_flow_no_detection() -> None:
    rng = np.random.default_rng(7)
    grid = np.full((300, 60), 25.0) + rng.normal(0.0, 0.05, size=(300, 60))
    wm = measure_waves(grid, dt_s=1.0, dx_m=10.0, periodic=False)
    assert wm.wave_detected is False
    assert np.isnan(wm.wave_speed_kmh)
    assert wm.jam_fraction == 0.0
    assert wm.speed_drop_kmh < 1.0


def test_bin_trajectories_to_grid_interpolates_sparse_gaps() -> None:
    t = np.repeat(np.arange(0.0, 40.0, 1.0), 10)
    x = np.tile(np.linspace(5.0, 95.0, 10), 40)
    v = np.full_like(t, 12.0)
    grid, cov = bin_trajectories_to_grid(t, x, v, dt_s=1.0, dx_m=10.0, x_min=0.0, x_max=100.0, t_min=0.0, t_max=40.0)
    assert grid.shape == (40, 10)
    assert cov == pytest.approx(1.0)
    assert np.allclose(grid, 12.0)


def test_summarize_ci_basic() -> None:
    s = summarize_ci([10.0, 12.0, 14.0, float("nan")])
    assert s["n"] == 3
    assert s["mean"] == pytest.approx(12.0)
    assert s["ci95_low"] < 12.0 < s["ci95_high"]


def test_identify_calibrated_jam_density_selects_lowest_qualifying() -> None:
    fake_rows = [
        {"density_veh_per_km_target": 40, "wave_detected_pct": 93.3, "speed_std_kmh": {"mean": 8.7}, "jam_fraction": {"mean": 0.01}, "hard_brake_events": {"mean": 30.0}},
        {"density_veh_per_km_target": 50, "wave_detected_pct": 96.7, "speed_std_kmh": {"mean": 11.2}, "jam_fraction": {"mean": 0.10}, "hard_brake_events": {"mean": 250.0}},
        {"density_veh_per_km_target": 60, "wave_detected_pct": 100.0, "speed_std_kmh": {"mean": 13.3}, "jam_fraction": {"mean": 0.36}, "hard_brake_events": {"mean": 1430.0}},
        {"density_veh_per_km_target": 70, "wave_detected_pct": 100.0, "speed_std_kmh": {"mean": 13.4}, "jam_fraction": {"mean": 0.54}, "hard_brake_events": {"mean": 3430.0}},
    ]
    out = identify_calibrated_jam_density(fake_rows)
    assert out["recommended_jam_density_veh_per_km"] == 60
    assert out["peak_jam_density_veh_per_km"] == 70


def test_wave_validation_artifact_schema() -> None:
    assert WAVE_JSON.exists(), "Run phase5_trajectories/wave_validation.py first"
    assert WAVE_CSV.exists()
    assert WAVE_FIG.exists()
    data = json.loads(WAVE_JSON.read_text())
    assert data["i24_motion"]["status"] == "access_approved_milestone1_complete"
    assert set(data["real_us101"]["by_period"].keys()) == {"period_1", "period_2", "period_3"}
    assert len(data["real_us101"]["lane_period_records"]) == 15
    # Congested US-101 Periods 2-3 have realistic backward waves around -15 km/h
    for pk in ("period_2", "period_3"):
        c = data["real_us101"]["by_period"][pk]["wave_speed_kmh"]["mean"]
        assert -20.0 <= c <= -10.0
    sums = data["simulations"]["summaries"]
    for key in ("sim_default_matched", "sim_calibrated_matched", "sim_default_50", "sim_calibrated_50"):
        assert key in sums
        assert sums[key]["n_runs"] == 30
        assert sums[key]["total_collisions"] == 0


def test_density_sweep_artifact_schema() -> None:
    assert DENSITY_JSON.exists(), "Run phase5_trajectories/density_sweep.py first"
    assert DENSITY_CSV.exists()
    assert DENSITY_FIG.exists()
    data = json.loads(DENSITY_JSON.read_text())
    assert data["metadata"]["densities_veh_per_km"] == list(DENSITIES_VEH_PER_KM)
    assert data["metadata"]["sim_seeds"][2] == 30
    assert len(data["summaries"]) == 2 * len(DENSITIES_VEH_PER_KM)
    for row in data["summaries"]:
        assert row["n_runs"] == 30
        assert row["total_collisions"] == 0
    rec_d = data["calibrated_jam_density"]["recommended_jam_density_veh_per_km"]
    assert rec_d in DENSITIES_VEH_PER_KM


from phase5_trajectories.wave_validation import estimate_oscillation_period_s


def _synth(period_s: float, nt: int, c_kmh: float = -15.0, noise_kmh: float = 0.0, seed: int = 0,
           nx: int = 200, dx_m: float = 10.0) -> np.ndarray:
    t = np.arange(nt, dtype=float)[:, None]
    x = np.arange(nx, dtype=float)[None, :] * dx_m
    c = c_kmh / 3.6
    lam = abs(c) * period_s
    v = 35.0 + 18.0 * np.sin(2.0 * np.pi * (x - c * t) / lam)
    if noise_kmh > 0:
        v = v + np.random.default_rng(seed).normal(0.0, noise_kmh, size=v.shape)
    return np.clip(v, 0.0, 120.0) / 3.6


@pytest.mark.parametrize("period_true_s", [145.0, 173.0, 230.0])
def test_period_estimator_recovers_non_bin_periods(period_true_s: float) -> None:
    # A 400 s window has FFT bins at 400, 200, 133 s; these periods are not bins.
    for nt in (400, 900):
        if period_true_s > 0.6 * nt:
            continue
        est = estimate_oscillation_period_s(_synth(period_true_s, nt))
        assert abs(est - period_true_s) < 3.0, (nt, period_true_s, est)
        assert abs(est - 200.0) > 10.0


@pytest.mark.parametrize("period_true_s", [145.0, 173.0, 230.0, 450.0])
def test_period_estimator_with_realistic_noise(period_true_s: float) -> None:
    # Noisy waves: white noise of 6 km/h std on an 18 km/h half-amplitude wave,
    # plus a slow linear drift, on a long window.
    nt = 3400
    errs = []
    for seed in range(5):
        g = _synth(period_true_s, nt, noise_kmh=6.0, seed=seed)
        drift = np.linspace(0.0, 8.0 / 3.6, nt)[:, None]
        est = estimate_oscillation_period_s(g + drift)
        errs.append(abs(est - period_true_s))
    assert max(errs) < 0.05 * period_true_s, errs


def test_period_cycles_and_low_confidence_flag() -> None:
    # 230 s period in a 400 s window -> ~1.7 cycles -> low confidence.
    wm_short = measure_waves(_synth(230.0, 400), periodic=True)
    assert wm_short.period_cycles == pytest.approx(400.0 / wm_short.oscillation_period_s)
    assert wm_short.period_cycles < 3.0
    assert wm_short.period_low_confidence is True
    # Same period in a 3,400 s window -> many cycles -> confident.
    wm_long = measure_waves(_synth(230.0, 3400), periodic=True)
    assert wm_long.period_cycles > 3.0
    assert wm_long.period_low_confidence is False
    assert abs(wm_long.oscillation_period_s - 230.0) < 3.0
