"""Tests for the Phase 4 multi-lane corridor, MOBIL lane changes, and AV controllers."""

import numpy as np
import pytest

from phase4_multilane.controllers import MULTILANE_CONTROLLERS, run_controlled_multilane
from phase4_multilane.corridor import MultiLaneConfig, MultiLaneSim, run_multilane
from phase4_multilane.mobil import MobilParams, mobil_is_safe, mobil_wants_change


def _snapshot(result):
    return {
        "collisions": result.collisions,
        "lane_changes": result.lane_changes,
        "ramp_merges": result.ramp_merges,
        "x": np.round(result.x, 8),
        "v": np.round(result.v, 8),
        "lane": result.lane.copy(),
        "log": list(result.lane_change_log),
    }


def test_mobil_formula_safety_and_incentive():
    params = MobilParams(politeness=0.0, b_safe=4.0, threshold=0.1)
    assert mobil_is_safe(-3.0, 4.0)
    assert not mobil_is_safe(-4.5, 4.0)
    # Own gain is large and the driver is impatient, so the change is attractive.
    assert mobil_wants_change(-2.0, 1.0, 0.2, 0.0, 0.0, 0.1, params)
    # New follower would brake harder than b_safe, so the change is rejected.
    assert not mobil_wants_change(-2.0, 1.0, 0.2, -5.0, 0.0, 0.1, params)


def test_mobil_triggers_when_adjacent_lane_is_open():
    sim = MultiLaneSim(MultiLaneConfig(n_lanes=2, n_cars=8, seed=1, human_noise_std=0.0))
    sim.lane[:] = 0
    sim.x[:] = [100, 118, 500, 700, 1000, 1300, 1600, 1850]
    sim.v[:] = [20, 8, 20, 20, 20, 20, 20, 20]
    sim.lane[2] = 1
    sim.politeness[:] = 0.0
    accepted, incentive, safe = sim.evaluate_move(0, 1)
    assert accepted
    assert safe
    assert incentive > 0.0
    sim.apply_lane_changes()
    assert int(sim.lane[0]) == 1
    assert sim.lane_changes >= 1


def test_mobil_rejects_unsafe_new_follower_braking():
    sim = MultiLaneSim(MultiLaneConfig(n_lanes=2, n_cars=5, seed=1, human_noise_std=0.0))
    sim.lane[:] = [0, 0, 1, 1, 0]
    sim.x[:] = [300, 312, 285, 700, 1200]
    sim.v[:] = [16, 5, 30, 22, 16]
    sim.politeness[:] = 0.0
    accepted, incentive, safe = sim.evaluate_move(0, 1)
    assert not accepted
    assert not safe
    assert incentive > 0.0  # attractive for the changer, but unsafe for the follower
    before = sim.lane.copy()
    sim.apply_lane_changes()
    assert int(sim.lane[0]) == int(before[0])


def test_impatient_human_merges_into_enlarged_av_gap():
    sim = MultiLaneSim(MultiLaneConfig(n_lanes=2, n_cars=6, seed=4, human_noise_std=0.0))
    # Lane 1 has an AV at x=400 and its leader far ahead at x=520.
    # Lane 0 has a human at x=430 stuck behind a slow leader at x=445.
    sim.lane[:] = [0, 0, 1, 1, 0, 1]
    sim.x[:] = [430, 445, 400, 520, 1100, 1400]
    sim.v[:] = [18, 6, 16, 22, 18, 20]
    sim.is_av[2] = True
    sim.politeness[:] = 0.0
    accepted, _incentive, safe = sim.evaluate_move(0, 1)
    assert accepted and safe
    sim.apply_lane_changes()
    assert int(sim.lane[0]) == 1
    assert sim.lane_change_log[0][1] == 0
    # The human moved sideways into the AV gap; it was not teleported along the road.
    assert sim.x[0] == 430


@pytest.mark.parametrize("controller", MULTILANE_CONTROLLERS)
@pytest.mark.parametrize("onramp", [False, True])
def test_smoke_all_controllers_zero_collisions(controller, onramp):
    cfg = MultiLaneConfig(duration_s=30.0, seed=7, n_cars=60, onramp_enabled=onramp)
    result = run_controlled_multilane(cfg, controller=controller, penetration_rate=0.1)
    assert result.collisions == 0
    assert result.min_gap_m > 0.0
    assert result.n_cars == cfg.n_cars
    assert len(result.ids) == cfg.n_cars
    assert np.isfinite(result.metrics["mean_speed_kmh"])


@pytest.mark.parametrize("n_lanes", [2, 3])
def test_vehicle_conservation(n_lanes):
    cfg = MultiLaneConfig(
        n_lanes=n_lanes,
        n_cars=48,
        duration_s=25.0,
        seed=3,
        onramp_enabled=True,
        n_ramp_cars=4,
    )
    sim = MultiLaneSim(cfg)
    start_ids = set(int(i) for i in sim.ids)
    result = sim.run()
    assert set(int(i) for i in result.ids) == start_ids
    assert len(result.ids) == cfg.n_cars
    assert sum(result.final_lane_counts) == cfg.n_cars
    assert len(set(int(i) for i in result.ids)) == cfg.n_cars
    assert result.collisions == 0


def test_onramp_cars_merge_by_lane_change():
    cfg = MultiLaneConfig(duration_s=45.0, seed=0, onramp_enabled=True)
    result = run_multilane(cfg)
    assert result.ramp_merges > 0
    assert result.collisions == 0
    ramp_moves = [row for row in result.lane_change_log if row[2] == cfg.n_lanes]
    assert len(ramp_moves) == result.ramp_merges
    assert all(row[3] == 0 for row in ramp_moves)


def test_reproducible_across_same_seed_and_differs_across_seeds():
    cfg_a = MultiLaneConfig(duration_s=20.0, seed=11, onramp_enabled=True)
    cfg_b = MultiLaneConfig(duration_s=20.0, seed=11, onramp_enabled=True)
    cfg_c = MultiLaneConfig(duration_s=20.0, seed=12, onramp_enabled=True)
    a = run_controlled_multilane(cfg_a, "resilient_cloud", 0.1)
    b = run_controlled_multilane(cfg_b, "resilient_cloud", 0.1)
    c = run_controlled_multilane(cfg_c, "resilient_cloud", 0.1)
    sa, sb, sc = _snapshot(a), _snapshot(b), _snapshot(c)
    assert sa["collisions"] == sb["collisions"]
    assert sa["lane_changes"] == sb["lane_changes"]
    assert sa["log"] == sb["log"]
    assert np.array_equal(sa["x"], sb["x"])
    assert np.array_equal(sa["v"], sb["v"])
    assert np.array_equal(sa["lane"], sb["lane"])
    assert not np.array_equal(sa["x"], sc["x"])


def test_unknown_controller_rejected():
    with pytest.raises(ValueError):
        run_controlled_multilane(MultiLaneConfig(duration_s=1.0), controller="not_a_controller")
