"""Unit and integration tests for the Phase 2 highway corridor simulator."""

from __future__ import annotations

import numpy as np
import pytest

from phase2_sim.controllers import (
    ControllerConfig,
    bilateral_accel,
    cloud_lookahead_accel,
    follower_stopper_accel,
)
from phase2_sim.highway_env import (
    CorridorConfig,
    apply_safety_shield,
    equilibrium_speed,
    run_simulation,
)


def test_human_baseline_forms_backward_stop_and_go_wave():
    """Heterogeneous IDM human traffic must spontaneously form backward waves (-25 to -8 km/h)."""
    cfg = CorridorConfig(duration_s=360.0, av_activate_s=100.0, warmup_s=180.0, seed=42)
    res = run_simulation(cfg, controller="human", penetration_rate=0.0, record_trajectories=True, record_stride=5)
    m = res.metrics
    assert m["collisions"] == 0.0
    assert m["min_gap_m"] > 0.5
    # Strong stop-and-go speed volatility
    assert m["speed_std_kmh"] > 15.0
    # Backward wave propagation speed in realistic highway range
    assert -25.0 <= m["wave_speed_kmh"] <= -8.0


@pytest.mark.parametrize("controller", ["human", "follower_stopper", "bilateral", "cloud_lookahead"])
@pytest.mark.parametrize("cutins_enabled", [False, True])
def test_zero_collisions_across_all_controllers_and_cutins(controller: str, cutins_enabled: bool):
    """Every controller + safety shield must remain strictly collision-free with or without cut-ins."""
    cfg = CorridorConfig(
        duration_s=260.0,
        av_activate_s=80.0,
        warmup_s=140.0,
        cutins_enabled=cutins_enabled,
        seed=42,
    )
    pen = 0.0 if controller == "human" else 0.10
    res = run_simulation(cfg, controller=controller, penetration_rate=pen, tau_cloud_s=2.0)
    assert res.metrics["collisions"] == 0.0
    assert res.metrics["min_gap_m"] > 0.5


def test_follower_stopper_zone_behavior():
    """FollowerStopper must brake in stopping zone and cruise at U in free-flow zone."""
    ctrl_cfg = ControllerConfig()
    v = np.array([12.0, 12.0])
    v_lead = np.array([10.0, 12.0])
    u_target = np.array([12.0, 12.0])
    # Car 0 is inside stopping zone (3 m < dx1_0=4.5 m); Car 1 is in free-flow zone (30 m > dx3_0=14 m)
    gap = np.array([3.0, 30.0])
    a = follower_stopper_accel(v, gap, v_lead, u_target, ctrl_cfg)
    assert a[0] < -1.0
    assert abs(a[1]) < 1e-6


def test_bilateral_symmetry_and_front_safety():
    """Bilateral control centers between gaps when safe and brakes when front gap is tight."""
    ctrl_cfg = ControllerConfig()
    # Balanced gaps and speeds -> zero acceleration
    a_bal = bilateral_accel(
        v=np.array([12.0]),
        gap_front=np.array([20.0]),
        gap_rear=np.array([20.0]),
        v_lead=np.array([12.0]),
        v_follow=np.array([12.0]),
        u_target=np.array([12.0]),
        cfg=ctrl_cfg,
    )
    assert abs(a_bal[0]) < 1e-6

    # Tight front gap with tailgating rear vehicle -> must brake, not accelerate into leader
    a_tight = bilateral_accel(
        v=np.array([12.0]),
        gap_front=np.array([3.0]),
        gap_rear=np.array([2.0]),
        v_lead=np.array([6.0]),
        v_follow=np.array([14.0]),
        u_target=np.array([12.0]),
        cfg=ctrl_cfg,
    )
    assert a_tight[0] < -1.0


def test_cloud_lookahead_proactively_slows_for_downstream_jam():
    """Cloud look-ahead must decelerate proactively when downstream traffic is slower than local flow."""
    ctrl_cfg = ControllerConfig()
    v = np.array([12.0])
    gap_front = np.array([30.0])
    v_lead = np.array([12.0])
    u_target = np.array([12.0])

    a_clear = cloud_lookahead_accel(v, gap_front, v_lead, u_target, np.array([12.0]), ctrl_cfg)
    a_jam = cloud_lookahead_accel(v, gap_front, v_lead, u_target, np.array([4.0]), ctrl_cfg)
    assert abs(a_clear[0]) < 1e-6
    assert a_jam[0] < -0.5


def test_cloud_latency_buffer_affects_outcome():
    """Increasing cloud latency from 0 s to 20 s must noticeably degrade wave damping."""
    cfg = CorridorConfig(duration_s=360.0, av_activate_s=100.0, warmup_s=180.0, seed=42)
    r0 = run_simulation(cfg, controller="cloud_lookahead", penetration_rate=0.05, tau_cloud_s=0.0)
    r20 = run_simulation(cfg, controller="cloud_lookahead", penetration_rate=0.05, tau_cloud_s=20.0)
    assert r0.metrics["speed_std_kmh"] < r20.metrics["speed_std_kmh"]


def test_cutin_events_trigger_and_conserve_vehicle_count():
    """Enabling cut-ins must produce cut-in events when AVs open large buffer gaps."""
    cfg_no = CorridorConfig(duration_s=300.0, av_activate_s=80.0, warmup_s=140.0, cutins_enabled=False, seed=42)
    cfg_yes = CorridorConfig(duration_s=300.0, av_activate_s=80.0, warmup_s=140.0, cutins_enabled=True, seed=42)
    r_no = run_simulation(cfg_no, controller="cloud_lookahead", penetration_rate=0.10, tau_cloud_s=2.0)
    r_yes = run_simulation(cfg_yes, controller="cloud_lookahead", penetration_rate=0.10, tau_cloud_s=2.0)
    assert r_no.metrics["cutin_events"] == 0.0
    assert r_yes.metrics["cutin_events"] > 0.0
    assert r_yes.metrics["n_av"] == r_no.metrics["n_av"] == 10.0


def test_safety_shield_clamps_dangerous_acceleration():
    """Hard safety shield must override reckless acceleration when bumper gap is tiny."""
    a_safe = apply_safety_shield(
        a=np.array([2.5]),
        v=np.array([15.0]),
        gap_front=np.array([1.5]),
        v_lead=np.array([5.0]),
        dt=0.1,
        a_min_emergency=-6.0,
        a_max_phys=2.5,
    )
    assert a_safe[0] <= -4.5


def test_reproducibility_across_identical_seeds():
    """Same config and seed must yield bit-identical metrics."""
    cfg = CorridorConfig(duration_s=200.0, av_activate_s=60.0, warmup_s=100.0, cutins_enabled=True, seed=123)
    r1 = run_simulation(cfg, controller="follower_stopper", penetration_rate=0.05)
    r2 = run_simulation(cfg, controller="follower_stopper", penetration_rate=0.05)
    assert r1.metrics == r2.metrics


def test_equilibrium_speed_is_reasonable():
    """Homogeneous IDM equilibrium speed on 20 m spacing should be in 35-55 km/h."""
    v_eq_kmh = equilibrium_speed(CorridorConfig()) * 3.6
    assert 35.0 <= v_eq_kmh <= 55.0
