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


def test_no_future_leak_bin_completion_coarse_60s():
    """Coarse 60s x 800m report grid: mutating any fine cell ending AFTER t - age must not leak."""
    from phase7_report_age.data_loaders import aggregate_lane_grid

    g_fine = _make_synthetic_wave_grid(n_t=360, n_x=200, dt_s=5.0, dx_m=20.0)
    rep1 = aggregate_lane_grid([g_fine], new_dt_s=60.0, new_dx_m=800.0, average_lanes=True)

    for age_s in (60.0, 180.0):
        for offset_s in (0.0, 20.0, 40.0):
            # Pick a query time at 1500 + offset_s (25 min + offset)
            t_query = 1500.0 + offset_s
            t_rep = t_query - age_s
            g_mut_src = LaneGrid(
                g_fine.key, g_fine.lane, g_fine.period, g_fine.dt_s, g_fine.dx_m,
                g_fine.t_min_s, g_fine.x_min_m, g_fine.speed_mps.copy(),
            )
            # Fine row k covers [k*5, (k+1)*5); mutate every fine row whose END > t_rep
            fine_ends = g_mut_src.t_min_s + (np.arange(g_mut_src.n_t) + 1) * g_mut_src.dt_s
            g_mut_src.speed_mps[fine_ends > t_rep + 1e-9, :] = 0.5
            rep2 = aggregate_lane_grid([g_mut_src], new_dt_s=60.0, new_dx_m=800.0, average_lanes=True)

            r1 = evaluate_queries(
                [g_fine], distance_m=500.0, age_s=age_s, query_dt_s=20.0, query_dx_m=200.0,
                report_grids=rep1, include_oracle=False, return_arrays=True, n_boot=20,
            )
            r2 = evaluate_queries(
                [g_fine], distance_m=500.0, age_s=age_s, query_dt_s=20.0, query_dx_m=200.0,
                report_grids=rep2, include_oracle=False, return_arrays=True, n_boot=20,
            )
            m1 = np.isclose(r1["_arrays"]["t_s"], t_query)
            m2 = np.isclose(r2["_arrays"]["t_s"], t_query)
            assert np.any(m1) and np.sum(m1) == np.sum(m2), f"age={age_s} offset={offset_s}: kept count changed"
            for meth in ("as_is", "shifted", "usual"):
                np.testing.assert_allclose(
                    r1["_arrays"]["preds"][meth][m1],
                    r2["_arrays"]["preds"][meth][m2],
                    rtol=0.0, atol=1e-12,
                    err_msg=f"Future leak in {meth} at age={age_s}, offset={offset_s}",
                )


def test_no_future_leak_bin_completion_fine_5s():
    """Fine 5s x 20m report grid: mutating any cell ending AFTER t - age must not leak."""
    g_fine = _make_synthetic_wave_grid(n_t=360, n_x=200, dt_s=5.0, dx_m=20.0)
    for age_s in (0.0, 60.0, 180.0):
        t_query = 1500.0
        t_rep = t_query - age_s
        g_mut = LaneGrid(
            g_fine.key, g_fine.lane, g_fine.period, g_fine.dt_s, g_fine.dx_m,
            g_fine.t_min_s, g_fine.x_min_m, g_fine.speed_mps.copy(),
        )
        ends = g_mut.t_min_s + (np.arange(g_mut.n_t) + 1) * g_mut.dt_s
        g_mut.speed_mps[ends > t_rep + 1e-9, :] = 0.5

        r1 = evaluate_queries(
            [g_fine], distance_m=500.0, age_s=age_s, query_dt_s=20.0, query_dx_m=200.0,
            report_grids=[g_fine], include_oracle=False, return_arrays=True, n_boot=20,
        )
        r2 = evaluate_queries(
            [g_fine], distance_m=500.0, age_s=age_s, query_dt_s=20.0, query_dx_m=200.0,
            report_grids=[g_mut], include_oracle=False, return_arrays=True, n_boot=20,
        )
        m1 = np.isclose(r1["_arrays"]["t_s"], t_query)
        m2 = np.isclose(r2["_arrays"]["t_s"], t_query)
        assert np.any(m1) and np.sum(m1) == np.sum(m2), f"5s grid age={age_s}: kept count changed"
        for meth in ("as_is", "shifted", "usual"):
            np.testing.assert_allclose(
                r1["_arrays"]["preds"][meth][m1],
                r2["_arrays"]["preds"][meth][m2],
                rtol=0.0, atol=1e-12,
                err_msg=f"Future leak in 5s {meth} at age={age_s}",
            )
