"""Unit tests for Phase 5 IDM calibration, zero-leakage splits, bounds reporting, and --driver-params."""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pandas as pd
import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase2_sim.highway_env import (
    DEFAULT_CALIBRATED_PARAMS_PATH,
    CorridorConfig,
    equilibrium_speed,
    load_calibrated_driver_bank,
    run_simulation,
    sample_driver_params,
)
from phase4_multilane.corridor import MultiLaneConfig, MultiLaneSim
from phase5_trajectories.calibrate_idm import (
    FIXED_V0_MPS,
    LOWER_BOUNDS,
    PARAM_NAMES,
    UPPER_BOUNDS,
    fit_driver_pairs,
    simulate_follower,
    split_pairs_by_period,
    split_pairs_by_vehicle,
    summarize_parameter_fits,
)


def test_synthetic_idm_parameter_recovery():
    """Closed-loop fitter recovers known (T, s0, a_max, b) on a synthetic stop-and-go leader."""
    dt = 0.1
    n = 600  # 60 s
    t = np.arange(n) * dt
    # Leader with clear speed variation (braking and acceleration)
    v_lead = 10.0 + 6.0 * np.sin(0.25 * t) - 3.0 * np.cos(0.11 * t)
    v_lead = np.maximum(v_lead, 1.5)
    y_lead = np.zeros(n)
    y_lead[0] = 35.0
    for k in range(1, n):
        y_lead[k] = y_lead[k - 1] + 0.5 * (v_lead[k - 1] + v_lead[k]) * dt
    L_lead = 4.8

    true_params = np.array([FIXED_V0_MPS, 1.35, 2.40, 1.20, 1.90], dtype=float)
    gap_obs, v_obs, y_obs = simulate_follower(true_params, y_lead, v_lead, L_lead, y0=12.0, v0_init=10.0, dt=dt)
    assert np.all(gap_obs > 1.0)

    fitted, rmse = fit_driver_pairs([(y_lead, v_lead, L_lead, y_obs, v_obs, gap_obs)], fix_v0=FIXED_V0_MPS)
    assert rmse < 0.05
    assert np.allclose(fitted, true_params, atol=0.05)


def test_vehicle_split_has_zero_leakage_and_is_deterministic():
    """70/30 vehicle split must keep test followers out of BOTH train followers and train leaders."""
    # Build a synthetic chain where cars are both followers and leaders across 3 periods
    rows = []
    rid = 1
    for p in (1, 2, 3):
        for i in range(1, 51):
            rows.append({
                "run_id": rid,
                "period": p,
                "follower_id": i,
                "leader_id": i + 1,
                "lane_id": 2,
                "n_frames": 250,
                "min_gap_smooth_m": 4.0,
            })
            rid += 1
    runs = pd.DataFrame(rows)

    tr1, te1, meta1 = split_pairs_by_vehicle(runs, test_fraction=0.30, seed=42)
    tr2, te2, meta2 = split_pairs_by_vehicle(runs, test_fraction=0.30, seed=42)
    assert list(tr1["run_id"]) == list(tr2["run_id"])
    assert list(te1["run_id"]) == list(te2["run_id"])
    assert meta1["test_followers_in_train_followers"] == 0
    assert meta1["test_followers_in_train_leaders"] == 0

    te_f = set(zip(te1["period"], te1["follower_id"]))
    tr_f = set(zip(tr1["period"], tr1["follower_id"]))
    tr_l = set(zip(tr1["period"], tr1["leader_id"]))
    assert te_f.isdisjoint(tr_f)
    assert te_f.isdisjoint(tr_l)
    assert meta1["cross_boundary_pairs_dropped"] > 0


def test_period_time_split_disjoint():
    """Secondary time split separates Periods 1-2 (train) from Period 3 (test)."""
    runs = pd.DataFrame([
        {"run_id": 1, "period": 1, "follower_id": 10, "leader_id": 11},
        {"run_id": 2, "period": 2, "follower_id": 10, "leader_id": 12},
        {"run_id": 3, "period": 3, "follower_id": 10, "leader_id": 13},
    ])
    tr, te, meta = split_pairs_by_period(runs)
    assert set(tr["period"]) == {1, 2}
    assert set(te["period"]) == {3}
    assert meta["train_pairs"] == 2 and meta["test_pairs"] == 1


def test_bounds_reporting_and_correlation():
    """summarize_parameter_fits accurately computes % at lower/upper bounds and T-s0 correlation."""
    fits = np.array([
        [LOWER_BOUNDS[0], 0.30, 6.00, 1.0, 0.50],  # v0 lo, T lo, s0 hi, b lo
        [UPPER_BOUNDS[0], 3.00, 0.50, 3.5, 4.50],  # v0 hi, T hi, s0 lo, a hi, b hi
        [28.0,            1.20, 2.50, 1.1, 1.80],  # interior
        [30.0,            1.50, 2.00, 1.2, 1.60],  # interior
    ])
    s = summarize_parameter_fits(fits, fixed_v0=None)
    assert s["parameters"]["v0"]["pct_at_lower_bound"] == pytest.approx(25.0)
    assert s["parameters"]["v0"]["pct_at_upper_bound"] == pytest.approx(25.0)
    assert s["parameters"]["v0"]["pct_at_either_bound"] == pytest.approx(50.0)
    assert s["parameters"]["b"]["pct_at_either_bound"] == pytest.approx(50.0)
    assert s["T_vs_s0_correlation"]["pearson_r"] < -0.5


def test_calibrated_json_artifact_schema():
    """Committed results/phase5/idm_calibrated.json exists and has valid fitted driver bank."""
    assert DEFAULT_CALIBRATED_PARAMS_PATH.exists()
    data = json.loads(DEFAULT_CALIBRATED_PARAMS_PATH.read_text())
    assert data["smoothing_T_s"] == 1.0
    assert "primary_vehicle_split" in data and "secondary_time_split" in data
    assert "jam_honesty_check_50vehkm" in data
    assert data["primary_vehicle_split"]["split"]["test_followers_in_train_followers"] == 0
    assert data["primary_vehicle_split"]["split"]["test_followers_in_train_leaders"] == 0
    bank = load_calibrated_driver_bank()
    assert bank.ndim == 2 and bank.shape[1] == 5 and len(bank) >= 1000
    for j, name in enumerate(PARAM_NAMES):
        assert np.all(bank[:, j] >= LOWER_BOUNDS[j] - 1e-3), f'{name} below lower bound'
        assert np.all(bank[:, j] <= UPPER_BOUNDS[j] + 1e-3), f'{name} above upper bound'


def test_driver_params_default_vs_calibrated_in_simulators():
    """--driver-params calibrated draws from the empirical bank; default remains unchanged."""
    cfg_def = CorridorConfig(duration_s=30.0, av_activate_s=10.0, warmup_s=15.0, seed=42, driver_params="default")
    cfg_cal = CorridorConfig(duration_s=30.0, av_activate_s=10.0, warmup_s=15.0, seed=42, driver_params="calibrated")

    p_def = sample_driver_params(cfg_def, np.random.default_rng(42))
    p_cal = sample_driver_params(cfg_cal, np.random.default_rng(42))
    # Default has constant s0=2.0; calibrated draws heterogeneous s0 from empirical bank
    assert np.all(p_def.s0 == 2.0)
    assert np.std(p_cal.s0) > 0.5
    assert equilibrium_speed(cfg_cal) > 0.0

    res_def = run_simulation(cfg_def, controller="human")
    res_cal = run_simulation(cfg_cal, controller="human")
    assert res_def.metrics["collisions"] == 0.0
    assert res_cal.metrics["collisions"] == 0.0
    assert res_def.metrics["mean_speed_kmh"] != res_cal.metrics["mean_speed_kmh"]

    # MultiLaneSim also respects driver_params='calibrated'
    ml_cfg = MultiLaneConfig(n_lanes=3, n_cars=60, duration_s=10.0, seed=42, driver_params="calibrated")
    ml_sim = MultiLaneSim(ml_cfg)
    assert np.std(ml_sim.s0) > 0.5

    # Invalid driver_params raises ValueError
    with pytest.raises(ValueError, match="Unknown driver_params"):
        sample_driver_params(CorridorConfig(driver_params="bogus"), np.random.default_rng(0))


@pytest.mark.parametrize(
    "script",
    [
        "phase2_sim/run_phase2.py",
        "phase3_resilient/run_benchmarks.py",
        "phase3_adversarial/run_adversarial.py",
        "phase4_multilane/run_benchmarks.py",
    ],
)
def test_cli_exposes_driver_params_flag(script: str):
    """All Phase 2-4 benchmark CLIs expose --driver-params {default,calibrated}."""
    out = subprocess.run(
        [sys.executable, str(REPO_ROOT / script), "--help"],
        capture_output=True,
        text=True,
        check=True,
    )
    assert "--driver-params" in out.stdout
    assert "calibrated" in out.stdout
