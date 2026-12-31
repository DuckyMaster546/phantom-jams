"""Tests for Phase 6 Milestone 3: section replay, calibrated_v3 option, and unchanged defaults."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pandas as pd
import pytest

from phase2_sim.highway_env import (
    CorridorConfig,
    load_calibrated_v3_driver_bank,
    run_simulation,
)
from phase6_i24.section_replay import prepare_section_data, simulate_section_replay


def _make_synthetic_lane_df(
    n_cars: int = 35,
    duration_s: float = 300.0,
    x_min: float = 40.0,
    x_max: float = 600.0,
) -> pd.DataFrame:
    """Create a synthetic congested single-lane freeway dataset with a downstream slow pulse."""
    rows = []
    dt = 0.1
    t_grid = np.arange(0.0, duration_s, dt)
    headway_s = 2.0
    v_free = 14.0
    for cid in range(n_cars):
        t0 = cid * headway_s
        x = x_min
        v = v_free
        for t in t_grid:
            if t < t0:
                continue
            # Downstream slowdown pulse in x in [520, 600]
            if x >= 520.0 and (90.0 <= (t % 150.0) <= 125.0):
                v_tgt = 3.0
            else:
                v_tgt = v_free
            v = v + 0.15 * (v_tgt - v)
            x = x + v * dt
            if x > x_max:
                break
            rows.append((1, 2, cid + 1, t, x, v, 4.5))
    return pd.DataFrame(
        rows,
        columns=["period", "lane_id", "vehicle_id", "t_s", "y_smooth_m", "v_smooth_mps", "length_m"],
    )


def test_section_replay_skips_unsafe_mid_section_insert():
    """A slow car spawning right ahead of a fast car must be skipped, avoiding collisions."""
    df = _make_synthetic_lane_df(n_cars=10, duration_s=60.0)
    # Add an unsafe mid-section entry at t=20s, x=200m, v=1 m/s
    extra = pd.DataFrame(
        [(1, 2, 999, 20.0 + 0.1 * k, 200.0 + 0.1 * k, 1.0, 4.5) for k in range(30)],
        columns=df.columns,
    )
    # Force an existing car right behind x=200m at t=20s moving at 14 m/s
    fast = pd.DataFrame(
        [(1, 2, 998, 19.0 + 0.1 * k, 180.0 + 1.4 * k, 14.0, 4.5) for k in range(40)],
        columns=df.columns,
    )
    sec = prepare_section_data(pd.concat([df, extra, fast], ignore_index=True), 1, 2, 0.0, 60.0)
    bank = np.array([[30.0, 1.2, 2.0, 1.2, 1.6]])
    res = simulate_section_replay(sec, bank, seed=42, use_real_lengths=True, noise_std_mps2=0.0)
    assert res["collisions"] == 0


def test_section_replay_responds_to_different_drivers():
    """Changing driver parameters behind identical boundary inputs must change mean/wave behavior."""
    df = _make_synthetic_lane_df(n_cars=60, duration_s=240.0)
    sec = prepare_section_data(df, 1, 2, 0.0, 240.0)
    slow_bank = np.array([[30.0, 1.8, 3.0, 0.5, 1.2]])
    fast_bank = np.array([[30.0, 0.8, 1.5, 2.2, 2.2]])

    r_slow = simulate_section_replay(sec, slow_bank, seed=42, use_real_lengths=True, noise_std_mps2=0.0)
    r_fast = simulate_section_replay(sec, fast_bank, seed=42, use_real_lengths=True, noise_std_mps2=0.0)

    assert r_slow["collisions"] == 0
    assert r_fast["collisions"] == 0
    assert r_fast["mean_speed_kmh"] > r_slow["mean_speed_kmh"] + 2.0


def test_calibrated_v3_loader_and_simulation_real_lengths(tmp_path: Path):
    """calibrated_v3 loads per-driver params + real lengths and runs cleanly on a ring."""
    bank = [
        [30.0, 1.15, 2.0, 1.25, 1.6],
        [30.0, 1.25, 2.2, 1.10, 1.5],
        [30.0, 1.05, 1.8, 1.40, 1.8],
    ]
    lengths = [4.2, 4.6, 5.1]
    p = tmp_path / "idm_v3_test.json"
    p.write_text(json.dumps({"fitted_drivers": bank, "vehicle_lengths_m": lengths}))

    loaded_bank, loaded_len = load_calibrated_v3_driver_bank(str(p))
    assert loaded_bank.shape == (3, 5)
    np.testing.assert_allclose(loaded_len, lengths)

    cfg = CorridorConfig(
        n_cars=20,
        road_length_m=400.0,
        duration_s=60.0,
        warmup_s=10.0,
        seed=7,
        driver_params="calibrated_v3",
        calibrated_params_path=str(p),
    )
    res = run_simulation(cfg, controller="human")
    assert res.metrics["collisions"] == 0
    assert res.metrics["mean_speed_kmh"] > 0.0

    # Cut-ins must raise NotImplementedError rather than silently misaligning per-car lengths
    cfg_cut = CorridorConfig(
        n_cars=20,
        road_length_m=400.0,
        duration_s=30.0,
        warmup_s=5.0,
        av_activate_s=5.0,
        seed=7,
        driver_params="calibrated_v3",
        calibrated_params_path=str(p),
        cutins_enabled=True,
    )
    with pytest.raises(NotImplementedError):
        run_simulation(cfg_cut, controller="cloud_lookahead", penetration_rate=0.1)


def test_existing_default_and_calibrated_modes_unchanged():
    """Default and calibrated modes stay deterministic and unaffected by calibrated_v3 addition."""
    cfg_def_a = CorridorConfig(n_cars=30, road_length_m=600.0, duration_s=120.0, warmup_s=20.0, seed=42, driver_params="default")
    cfg_def_b = CorridorConfig(n_cars=30, road_length_m=600.0, duration_s=120.0, warmup_s=20.0, seed=42, driver_params="default")
    r1 = run_simulation(cfg_def_a, controller="human")
    r2 = run_simulation(cfg_def_b, controller="human")
    assert r1.metrics == r2.metrics
    assert r1.metrics["collisions"] == 0

    cal_path = Path(__file__).resolve().parent.parent / "results" / "phase5" / "idm_calibrated.json"
    if cal_path.exists():
        cfg_cal_a = CorridorConfig(n_cars=30, road_length_m=600.0, duration_s=120.0, warmup_s=20.0, seed=42, driver_params="calibrated")
        cfg_cal_b = CorridorConfig(n_cars=30, road_length_m=600.0, duration_s=120.0, warmup_s=20.0, seed=42, driver_params="calibrated")
        c1 = run_simulation(cfg_cal_a, controller="human")
        c2 = run_simulation(cfg_cal_b, controller="human")
        assert c1.metrics == c2.metrics
        assert c1.metrics["collisions"] == 0
        # Sanity: calibrated equilibrium speed differs from default
        assert abs(c1.metrics["eq_speed_kmh"] - r1.metrics["eq_speed_kmh"]) > 0.0 or c1.metrics["mean_speed_kmh"] != r1.metrics["mean_speed_kmh"]
