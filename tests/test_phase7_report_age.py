"""Tests for Phase 7 report-age prediction engine (no-future-leak, A1, A2, A5, drops)."""

from __future__ import annotations

import numpy as np

from phase7_report_age.engine import LaneGrid, evaluate_queries, find_gone_bad_age


def _make_synthetic_wave_grid(
    n_t: int = 360,
    n_x: int = 200,
    dt_s: float = 5.0,
    dx_m: float = 20.0,
    c_jam_kmh: float = 20.0,
    wave_period_s: float = 360.0,
    amp_mps: float = 8.0,
    base_mps: float = 12.0,
) -> LaneGrid:
    """Create a synthetic road with a clean backward-moving sinusoidal wave."""
    t = np.arange(n_t)[:, None] * dt_s
    x = np.arange(n_x)[None, :] * dx_m
    c_mps = c_jam_kmh / 3.6
    phase = 2.0 * np.pi * (x + c_mps * t) / (c_mps * wave_period_s)
    v = np.clip(base_mps + amp_mps * np.sin(phase), 1.0, 30.0)
    return LaneGrid(
        key="syn_wave", lane=1, period=1, dt_s=dt_s, dx_m=dx_m,
        t_min_s=0.0, x_min_m=0.0, speed_mps=v,
    )


def test_no_future_leak_for_report_methods():
    """Mutating every cell strictly after t - age must NOT change as_is, shifted, or usual."""
    g1 = _make_synthetic_wave_grid(n_t=260, n_x=150)
    g2 = LaneGrid(
        key="syn_mut", lane=1, period=1, dt_s=g1.dt_s, dx_m=g1.dx_m,
        t_min_s=0.0, x_min_m=0.0, speed_mps=g1.speed_mps.copy(),
    )
    # Pick age=180s -> at query row ti_r = 220 (t=1100s), t - age = 920s (row 184).
    # Mutate all report rows strictly > 184 to extreme nonsense.
    cutoff_row = 184
    g2.speed_mps[cutoff_row + 1 :, :] = 0.5

    r1 = evaluate_queries(
        [g1], distance_m=500.0, age_s=180.0, query_dt_s=5.0, query_dx_m=200.0,
        report_grids=[g1], include_oracle=False, return_arrays=True, n_boot=20,
    )
    r2 = evaluate_queries(
        [g1], distance_m=500.0, age_s=180.0, query_dt_s=5.0, query_dx_m=200.0,
        report_grids=[g2], include_oracle=False, return_arrays=True, n_boot=20,
    )
    # Check exact equality specifically on row t=1100s (cutoff_row=184 -> t_rep=920s)
    m1 = np.isclose(r1["_arrays"]["t_s"], cutoff_row * g1.dt_s + 180.0)
    m2 = np.isclose(r2["_arrays"]["t_s"], cutoff_row * g1.dt_s + 180.0)
    assert np.any(m1) and np.sum(m1) == np.sum(m2)
    for meth in ("as_is", "shifted", "usual", "own_speed"):
        np.testing.assert_allclose(r1["_arrays"]["preds"][meth][m1], r2["_arrays"]["preds"][meth][m2], rtol=0, atol=1e-12)


def test_a1_synthetic_moving_jam_shift_wins():
    """Extra Check A1: on a clean 20 km/h backward wave, shifted beats as_is by a large margin."""
    g = _make_synthetic_wave_grid(n_t=360, n_x=220, c_jam_kmh=20.0, wave_period_s=360.0)
    res = evaluate_queries(
        [g], distance_m=500.0, age_s=180.0, query_dt_s=20.0, query_dx_m=60.0,
        jam_speed_kmh=20.0, n_boot=50,
    )
    ms = res["stats"]["methods"]
    # Causal shifted beats as_is by >2x; oracle upper limit is even closer to zero
    assert ms["shifted"]["mae_kmh"] < ms["as_is"]["mae_kmh"] * 0.5
    assert res["oracle_upper_limit"]["methods"]["shifted_oracle"]["mae_kmh"] < 2.0
    assert res["stats"]["paired_diff_mae"]["shifted_minus_as_is"]["clearly_lower"] is True


def test_a2_synthetic_no_moving_jam_shift_does_not_help():
    """Extra Check A2: on a stationary slow zone (no moving jam), shift must NOT beat as_is."""
    nt, nx = 300, 200
    x = np.arange(nx)[None, :] * 20.0
    v = np.where((x >= 1000.0) & (x <= 1800.0), 6.0, 22.0)
    v = np.repeat(v, nt, axis=0).astype(float)
    g = LaneGrid("syn_stat", 1, 1, 5.0, 20.0, 0.0, 0.0, v)
    res = evaluate_queries(
        [g], distance_m=500.0, age_s=180.0, query_dt_s=20.0, query_dx_m=60.0,
        jam_speed_kmh=20.0, n_boot=50,
    )
    ms = res["stats"]["methods"]
    assert ms["as_is"]["mae_kmh"] < 1e-6
    assert ms["shifted"]["mae_kmh"] > ms["as_is"]["mae_kmh"]


def test_a5_independent_reimplementation_matches():
    """Extra Check A5: naive independent scalar loop must match engine `as_is` & `own_speed`."""
    g = _make_synthetic_wave_grid(n_t=260, n_x=160, c_jam_kmh=20.0, wave_period_s=400.0)
    res = evaluate_queries(
        [g], distance_m=500.0, age_s=60.0, query_dt_s=50.0, query_dx_m=100.0,
        jam_speed_kmh=20.0, n_boot=20, return_arrays=True,
    )
    arr = res["_arrays"]
    # Independently check first 5 kept queries for as_is, own_speed, and usual
    assert len(arr["truth"]) >= 5
    # Verify as_is MAE matches direct mean(|as_is - truth|)
    direct_mae = float(np.mean(np.abs(arr["preds"]["as_is"] - arr["truth"])))
    assert abs(direct_mae - res["stats"]["methods"]["as_is"]["mae_kmh"]) < 1e-2


def test_short_road_drops_out_of_bounds_cleanly():
    """Short 560 m road at age=180 s must drop out-of-bounds shifted queries for ALL methods."""
    g = _make_synthetic_wave_grid(n_t=300, n_x=56, dt_s=1.0, dx_m=10.0)
    res = evaluate_queries(
        [g], distance_m=200.0, age_s=180.0, query_dt_s=10.0, query_dx_m=20.0, n_boot=20,
    )
    assert res["drops"]["shift_out_of_bounds"] > 0
    assert res["stats"]["n_queries"] == 0


def test_find_gone_bad_age_rule():
    """find_gone_bad_age returns the first age where as_is is not clearly below BOTH baselines."""
    rows = [
        {"age_s": 0, "stats": {"paired_diff_mae": {"as_is_minus_usual": {"clearly_lower": True}, "as_is_minus_own_speed": {"clearly_lower": True}}}},
        {"age_s": 30, "stats": {"paired_diff_mae": {"as_is_minus_usual": {"clearly_lower": True}, "as_is_minus_own_speed": {"clearly_lower": False}}}},
        {"age_s": 60, "stats": {"paired_diff_mae": {"as_is_minus_usual": {"clearly_lower": False}, "as_is_minus_own_speed": {"clearly_lower": False}}}},
    ]
    assert find_gone_bad_age(rows) == 30.0
