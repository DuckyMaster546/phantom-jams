"""Tests for Milestone 3D: merge-aware temporary Resilient Cloud, dropped cloud
updates, custom look-ahead windows, penetration spacing, and US-101 sanity metrics.
"""

from __future__ import annotations

import numpy as np
import pytest

from phase2_sim.controllers import ControllerConfig
from phase3_resilient.controllers import ResilientCloudController, ResilientConfig
from phase3_resilient.corridor import AVObservation
from phase5_trajectories.bottleneck_us101_sanity import measure_queue_growth
from phase5_trajectories.open_road_bottleneck import (
    BottleneckConfig,
    is_av_mainline_slot,
    simulate_bottleneck,
)


def _make_obs(
    t: float,
    gap: float,
    leader_x: float,
    leader_is_ramp: bool,
    vid: int = 1,
) -> AVObservation:
    return AVObservation(
        t=t,
        dt=0.1,
        ids=np.array([vid], dtype=int),
        v=np.array([20.0]),
        gap_front=np.array([gap]),
        v_lead=np.array([20.0]),
        u_local=np.array([22.0]),
        v_down=np.array([15.0]),
        ctrl_cfg=ControllerConfig(),
        leader_x=np.array([leader_x]),
        leader_is_ramp=np.array([leader_is_ramp]),
    )


def test_resilient_ignores_ramp_merge_within_100m() -> None:
    cfg = ResilientConfig(
        alert_duration_s=10.0,
        merge_ignore_x_m=3000.0,
        merge_ignore_half_width_m=100.0,
    )
    ctrl = ResilientCloudController(cfg)
    # Initial step sets prev_gap = 40 m
    ctrl(_make_obs(t=0.0, gap=40.0, leader_x=2980.0, leader_is_ramp=False))
    assert not ctrl.fleet_alerted

    # Ramp vehicle merges at x = 3000 m (within +/-100 m): gap drops by 25 m -> ignored
    ctrl(_make_obs(t=0.1, gap=15.0, leader_x=3000.0, leader_is_ramp=True))
    assert not ctrl.fleet_alerted
    assert ctrl.cutin_detections == 0
    assert ctrl.ignored_merge_events == 1

    # Also ignored at boundary x = 3100 m and x = 2900 m
    ctrl(_make_obs(t=0.2, gap=35.0, leader_x=3050.0, leader_is_ramp=False))
    ctrl(_make_obs(t=0.3, gap=10.0, leader_x=3100.0, leader_is_ramp=True))
    assert not ctrl.fleet_alerted
    assert ctrl.ignored_merge_events == 2


def test_resilient_detects_cutins_outside_merge_zone_and_non_ramp_inside() -> None:
    cfg = ResilientConfig(
        alert_duration_s=10.0,
        merge_ignore_x_m=3000.0,
        merge_ignore_half_width_m=100.0,
    )
    # Case 1: gap drop outside +/-100 m (x = 3200 m) even if leader is ramp -> detected
    ctrl1 = ResilientCloudController(cfg)
    ctrl1(_make_obs(t=0.0, gap=40.0, leader_x=3200.0, leader_is_ramp=False))
    ctrl1(_make_obs(t=0.1, gap=15.0, leader_x=3200.0, leader_is_ramp=True))
    assert ctrl1.fleet_alerted
    assert ctrl1.cutin_detections == 1

    # Case 2: non-ramp cut-in inside [2900, 3100] -> detected
    ctrl2 = ResilientCloudController(cfg)
    ctrl2(_make_obs(t=0.0, gap=40.0, leader_x=3000.0, leader_is_ramp=False))
    ctrl2(_make_obs(t=0.1, gap=15.0, leader_x=3000.0, leader_is_ramp=False))
    assert ctrl2.fleet_alerted
    assert ctrl2.cutin_detections == 1


def test_resilient_alert_expires_after_10s_and_refreshes_on_new_detection() -> None:
    cfg = ResilientConfig(alert_duration_s=10.0, merge_ignore_x_m=3000.0, merge_ignore_half_width_m=100.0)
    ctrl = ResilientCloudController(cfg)

    ctrl(_make_obs(t=1.0, gap=40.0, leader_x=1500.0, leader_is_ramp=False))
    ctrl(_make_obs(t=2.0, gap=15.0, leader_x=1500.0, leader_is_ramp=False))
    assert ctrl.fleet_alerted
    assert ctrl.last_alert_t == pytest.approx(2.0)

    # Still active at t = 11.9 s (9.9 s since detection)
    ctrl(_make_obs(t=11.9, gap=25.0, leader_x=1600.0, leader_is_ramp=False))
    assert ctrl.fleet_alerted

    # New detection at t = 11.95 s refreshes timer to 11.95 + 10 = 21.95 s
    ctrl(_make_obs(t=11.95, gap=10.0, leader_x=1600.0, leader_is_ramp=False))
    assert ctrl.fleet_alerted
    assert ctrl.cutin_detections == 2

    # Still active at t = 21.0 s
    ctrl(_make_obs(t=21.0, gap=20.0, leader_x=1700.0, leader_is_ramp=False))
    assert ctrl.fleet_alerted

    # Expired at t = 22.0 s (>= 10.0 s after 11.95 s)
    ctrl(_make_obs(t=22.0, gap=20.0, leader_x=1700.0, leader_is_ramp=False))
    assert not ctrl.fleet_alerted


def test_fixed_resilient_matches_cloud_tau2_in_bottleneck() -> None:
    cfg = BottleneckConfig(ramp_inflow_veh_h=480.0, total_s=260.0, warmup_s=60.0)
    r_cloud = simulate_bottleneck(
        cfg, seed=42, condition="cloud_lookahead_tau2", penetration=0.10,
        controller="cloud_lookahead", tau_cloud_s=2.0, merge_rate_label="high",
    )
    r_fixed = simulate_bottleneck(
        cfg, seed=42, condition="resilient_cloud_tau2", penetration=0.10,
        controller="resilient_cloud", tau_cloud_s=2.0, merge_rate_label="high",
    )
    assert r_fixed.metrics["collisions"] == 0.0
    assert r_fixed.metrics["resilient_cutin_detections"] == 0.0
    assert r_fixed.metrics["resilient_ignored_merge_events"] > 0.0
    assert r_fixed.metrics["throughput_veh_h"] == pytest.approx(r_cloud.metrics["throughput_veh_h"], abs=1e-9)


def test_dropped_cloud_updates_and_custom_windows() -> None:
    cfg = BottleneckConfig(ramp_inflow_veh_h=480.0, total_s=260.0, warmup_s=60.0)
    r0 = simulate_bottleneck(
        cfg, seed=42, condition="c0", penetration=0.10,
        controller="cloud_lookahead", tau_cloud_s=2.0, cloud_drop_rate=0.0,
    )
    r10 = simulate_bottleneck(
        cfg, seed=42, condition="c10", penetration=0.10,
        controller="cloud_lookahead", tau_cloud_s=2.0, cloud_drop_rate=0.10,
    )
    r30 = simulate_bottleneck(
        cfg, seed=42, condition="c30", penetration=0.10,
        controller="cloud_lookahead", tau_cloud_s=2.0, cloud_drop_rate=0.30,
    )
    assert r0.metrics["cloud_updates_dropped_fraction"] == 0.0
    assert 0.05 <= r10.metrics["cloud_updates_dropped_fraction"] <= 0.16
    assert 0.22 <= r30.metrics["cloud_updates_dropped_fraction"] <= 0.38
    assert r10.metrics["collisions"] == 0.0
    assert r30.metrics["collisions"] == 0.0

    # Custom look-ahead windows
    r_w1 = simulate_bottleneck(
        cfg, seed=42, condition="w1", penetration=0.10,
        controller="cloud_lookahead", tau_cloud_s=2.0,
        ctrl_cfg=ControllerConfig(cloud_lookahead_min_m=100.0, cloud_lookahead_max_m=400.0),
    )
    r_w3 = simulate_bottleneck(
        cfg, seed=42, condition="w3", penetration=0.10,
        controller="cloud_lookahead", tau_cloud_s=2.0,
        ctrl_cfg=ControllerConfig(cloud_lookahead_min_m=500.0, cloud_lookahead_max_m=1000.0),
    )
    assert r_w1.metrics["cloud_window_hit_fraction"] > 0.95
    assert r_w3.metrics["cloud_window_hit_fraction"] > 0.95
    assert r_w1.metrics["collisions"] == 0.0
    assert r_w3.metrics["collisions"] == 0.0


def test_penetration_slot_spacing_exact_for_all_sweep_values() -> None:
    for p in (0.01, 0.02, 0.05, 0.10, 0.15, 0.20):
        count = sum(is_av_mainline_slot(i, p) for i in range(100))
        assert count == int(round(p * 100))


def test_measure_queue_growth_recovers_synthetic_slope() -> None:
    # 100 s x 100 cells (1,000 m at dx=10 m); queue grows by 1 cell (10 m) every 2 s -> 5 m/s = 18 km/h
    nt, nx = 100, 100
    grid = np.full((nt, nx), 25.0)  # 90 km/h free flow
    for t in range(nt):
        n_q = min(nx, t // 2)
        if n_q > 0:
            grid[t, nx - n_q :] = 5.0  # 18 km/h (< 20 and < 40 km/h)
    qg = measure_queue_growth(grid, dt_s=1.0, dx_m=10.0)
    assert qg["queue_growth_40_kmh"] == pytest.approx(18.0, abs=0.2)
    assert qg["queue_growth_40_m_per_min"] == pytest.approx(300.0, abs=3.0)
    assert qg["queue_growth_20_kmh"] == pytest.approx(18.0, abs=0.2)
