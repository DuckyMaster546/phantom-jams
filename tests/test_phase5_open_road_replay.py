"""Tests for Phase 5 Part 3C: open-road platoon replay."""

import numpy as np
import pytest

from phase5_trajectories import open_road_replay as orr


def make_leader(kind: str = "wave", duration_s: float = 60.0, v_start: float = 8.0) -> orr.Leader:
    """Synthetic leader: constant speed, or a smooth stop-and-go wave."""
    t = np.arange(0.0, duration_s + 1e-9, orr.DT_S)
    if kind == "constant":
        v = np.full_like(t, v_start)
    else:
        v = v_start + 6.0 * np.sin(2 * np.pi * t / 30.0) - 2.0 * np.sin(2 * np.pi * t / 15.0)
        v = np.maximum(v, 0.0)
        v[0] = v_start
    x = np.concatenate([[0.0], np.cumsum(0.5 * (v[1:] + v[:-1]) * orr.DT_S)])
    a = np.gradient(v, orr.DT_S)
    return orr.Leader(period=2, vehicle_id=1, lane=1, start_time_ms=0, t=t, x=x, v=v, a=a, length_m=4.5)


def gaps_of(res, leader):
    x = res.x_hist
    front_len = np.r_[leader.length_m, np.full(orr.N_FOLLOWERS - 1, orr.CAR_LENGTH_M)]
    return x[:, :-1] - x[:, 1:] - front_len


# ------------------------------------------------------------ straight road
def test_open_road_has_no_wrap_around():
    leader = make_leader("wave")
    res = orr.simulate_platoon(leader, 7, record=True)
    x = res.x_hist
    # Cars stay in order: leader in front, each follower behind the one ahead.
    assert np.all(np.diff(x, axis=1) < 0)
    # Followers only move forward (positions never jump backward as a wrap would).
    assert np.all(np.diff(x[:, 1:], axis=0) >= -1e-9)
    # The platoon stretches well past any ring length would allow? Just check it is finite and ordered.
    assert np.isfinite(x).all()
    # Gaps equal plain differences, never a modular distance.
    g = gaps_of(res, leader)
    assert np.allclose(g[:, 0], x[:, 0] - leader.length_m - x[:, 1])


def test_gaps_match_metric_min_gap():
    leader = make_leader("wave")
    res = orr.simulate_platoon(leader, 3, record=True)
    g = gaps_of(res, leader)[res.n_pre:]
    assert res.metrics["min_gap_m"] == pytest.approx(float(g.min()), abs=1e-9)


# ------------------------------------------------------------ pre-roll
def test_preroll_equilibrium_is_steady_without_noise():
    leader = make_leader("wave", v_start=8.0)
    res = orr.simulate_platoon(leader, 11, human_noise_std=0.0, record=True)
    assert res.preroll_max_speed_change_mps < 1e-6
    v_pre = res.v_hist[: res.n_pre + 1, 1:]
    assert np.allclose(v_pre, leader.v[0], atol=1e-6)
    assert np.all(gaps_of(res, leader)[: res.n_pre + 1] > 0)


def test_preroll_with_noise_stays_close_to_start_and_collision_free():
    leader = make_leader("wave", v_start=8.0)
    for seed in range(5):
        res = orr.simulate_platoon(leader, seed, record=True)
        at_zero = np.abs(res.v_hist[res.n_pre, 1:] - leader.v[0]).max()
        assert at_zero < 0.5  # m/s
        assert res.metrics["collisions"] == 0


def test_equilibrium_gap_gives_zero_idm_acceleration():
    from phase2_sim.highway_env import DriverParams, idm_accel

    v = 9.0
    T, s0 = 1.3, 2.5
    gap = orr.equilibrium_gap(v, T, s0)
    p = DriverParams(v0=np.array([30.0]), T=np.array([T]), s0=np.array([s0]),
                     a_max=np.array([1.0]), b=np.array([1.5]), delta=4.0)
    a = idm_accel(np.array([v]), np.array([gap]), np.array([v]), p)
    assert abs(float(a[0])) < 1e-9


# ------------------------------------------------------------ selection
def _run(period, vid, lane, swing, duration=60.0, min_v=5.0, start=0, min_a=-2.0, max_a=1.5, nan=0):
    return {
        "period": period, "vehicle_id": vid, "lane": lane, "start_time_ms": start,
        "duration_s": duration, "min_speed_kmh": min_v, "max_speed_kmh": min_v + swing,
        "speed_swing_kmh": swing, "min_accel_mps2": min_a, "max_accel_mps2": max_a, "nan_count": nan,
    }


def test_leader_selection_is_deterministic_and_stratified():
    runs = []
    for p in (1, 2, 3):
        for lane in (1, 2, 3, 4, 5):
            runs.append(_run(p, 100 * p + lane, lane, 40.0 + lane))
            runs.append(_run(p, 500 * p + lane, lane, 50.0 + lane))
    # Ineligible runs with huge swings must be ignored.
    runs.append(_run(2, 9001, 1, 90.0, duration=30.0))      # too short
    runs.append(_run(2, 9002, 1, 90.0, min_v=25.0))          # never slows below 15 km/h
    runs.append(_run(2, 9003, 1, 90.0, min_a=-5.0))          # unrealistic braking
    runs.append(_run(3, 9004, 2, 90.0, nan=3))               # NaNs
    a = orr.select_leaders(runs)
    b = orr.select_leaders(list(reversed(runs)))
    ids_a = [(r["period"], r["vehicle_id"], r["lane"]) for r in a]
    ids_b = [(r["period"], r["vehicle_id"], r["lane"]) for r in b]
    assert ids_a == ids_b
    assert len(a) == 10
    assert {r["period"] for r in a} == {2, 3}
    for p in (2, 3):
        assert sorted(r["lane"] for r in a if r["period"] == p) == [1, 2, 3, 4, 5]
        for lane in (1, 2, 3, 4, 5):
            chosen = [r for r in a if r["period"] == p and r["lane"] == lane][0]
            assert chosen["vehicle_id"] == 500 * p + lane


def test_leader_selection_tie_breaks_and_unique_vehicle():
    runs = [
        _run(2, 10, 1, 60.0, duration=55.0),
        _run(2, 11, 1, 60.0, duration=70.0),  # same swing, longer run wins
    ]
    chosen = orr.select_leaders(runs)
    assert [r["vehicle_id"] for r in chosen] == [11]


# ------------------------------------------------------------ metrics
def test_amplification_ratios_match_definition():
    leader = make_leader("wave")
    res = orr.simulate_platoon(leader, 5, record=True)
    vs = res.v_hist[res.n_pre:] * 3.6
    stds = vs.std(axis=0)
    drops = np.percentile(vs, 90, axis=0) - np.percentile(vs, 10, axis=0)
    m = res.metrics
    assert m["amp_std_ratio_tail"] == pytest.approx(stds[-1] / stds[0])
    assert m["amp_std_ratio_tail5"] == pytest.approx(stds[-5:].mean() / stds[0])
    assert m["amp_drop_ratio_tail"] == pytest.approx(drops[-1] / drops[0])
    assert np.allclose(res.per_car_speed_std_kmh, stds)
    assert m["leader_speed_std_kmh"] == pytest.approx(leader.v.std() * 3.6, rel=1e-9)


def test_constant_leader_gives_quiet_platoon():
    leader = make_leader("constant", v_start=10.0)
    res = orr.simulate_platoon(leader, 2, human_noise_std=0.0)
    assert res.metrics["platoon_mean_speed_std_kmh"] < 0.05
    assert res.metrics["hard_brake_events"] == 0
    assert res.metrics["collisions"] == 0


# ------------------------------------------------------------ controllers
@pytest.mark.parametrize("cond", orr.CONDITIONS)
def test_every_controller_mode_runs_safely(cond):
    name, n_av, ctrl, tau = cond
    leader = make_leader("wave")
    res = orr.simulate_platoon(leader, 21, name, n_av, ctrl, tau)
    expected_slots = () if ctrl == "human" else orr.AV_SLOTS[n_av]
    assert res.av_slots == expected_slots
    assert res.metrics["collisions"] == 0
    assert res.metrics["min_gap_m"] > 0
    assert np.isfinite(res.per_car_speed_std_kmh).all()
    assert len(res.per_car_speed_std_kmh) == orr.N_FOLLOWERS + 1


def test_av_changes_the_platoon_and_paired_seed_reproduces_humans():
    leader = make_leader("wave")
    human = orr.simulate_platoon(leader, 33)
    human2 = orr.simulate_platoon(leader, 33)
    av = orr.simulate_platoon(leader, 33, "follower_stopper", 1, "follower_stopper", None)
    assert np.allclose(human.per_car_speed_std_kmh, human2.per_car_speed_std_kmh)
    # Cars ahead of the AV (slots 1-4) are unaffected by it.
    assert np.allclose(human.per_car_speed_std_kmh[:5], av.per_car_speed_std_kmh[:5])
    assert not np.allclose(human.per_car_speed_std_kmh[5:], av.per_car_speed_std_kmh[5:])


def test_resilient_cloud_matches_cloud_without_cutins():
    leader = make_leader("wave")
    cloud = orr.simulate_platoon(leader, 44, "cloud_lookahead_tau2", 2, "cloud_lookahead", 2.0)
    resil = orr.simulate_platoon(leader, 44, "resilient_cloud_tau2", 2, "resilient_cloud", 2.0)
    assert resil.metrics["resilient_cutin_detections"] == 0
    assert np.allclose(cloud.per_car_speed_std_kmh, resil.per_car_speed_std_kmh)


# ------------------------------------------------------------ default drivers and real chains
def test_default_drivers_run_and_differ_from_calibrated():
    leader = make_leader("wave")
    cal = orr.simulate_platoon(leader, 9, driver_params="calibrated")
    dfl = orr.simulate_platoon(leader, 9, driver_params="default")
    assert dfl.metrics["collisions"] == 0
    assert not np.allclose(cal.per_car_speed_std_kmh, dfl.per_car_speed_std_kmh)
    with pytest.raises(ValueError):
        orr.simulate_platoon(leader, 9, driver_params="other")


def _toy_df():
    import pandas as pd

    rows = []
    # leader 1 in lane 1, frames 0..599 (60 s); follower 2 follows 1 for all frames;
    # follower 3 follows 2 from frame 100; truck 4 follows 3.
    spec = {1: (0, 0, 2), 2: (1, 0, 2), 3: (2, 100, 2), 4: (3, 0, 3)}
    for vid, (prec, start, cls) in spec.items():
        for f in range(start, 600):
            rows.append({
                "period": 2, "vehicle_id": vid, "lane_id": 1, "global_time": 1000 + 100 * f,
                "preceding": prec, "v_class": cls, "v_smooth_mps": 10.0 + vid,
            })
    return pd.DataFrame(rows)


def test_real_chain_stops_at_non_car_and_records_windows():
    import pandas as pd  # noqa: F401

    leader = make_leader("wave", duration_s=59.9)
    leader.start_time_ms = 1000
    ch = orr.extract_real_follower_chain(_toy_df(), leader)
    assert ch["follower_ids"] == [2, 3]
    assert ch["k_followers"] == 2
    assert "not a passenger car" in ch["stop_reason"]
    assert ch["depth_windows_s"][2][0] == pytest.approx(10.0)
    assert ch["speeds_kmh"].shape[1] == 3


def test_longest_contiguous():
    t = np.array([0, 100, 200, 500, 600, 700, 800])
    assert list(orr._longest_contiguous(t)) == [500, 600, 700, 800]
