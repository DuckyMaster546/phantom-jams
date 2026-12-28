"""Unit and integration tests for Milestone 5E stress-test code paths."""

from __future__ import annotations

import numpy as np

from phase2_sim.controllers import ControllerConfig, cloud_lookahead_accel
from phase3_resilient.controllers import ResilientCloudController, ResilientConfig
from phase3_resilient.corridor import CorridorConfig, run_corridor
from phase4_multilane.controllers import MultiLaneAVHook
from phase4_multilane.run_benchmarks import simulate_run as simulate_p4_run
from phase5_trajectories.open_road_bottleneck import (
    MERGE_X_M,
    BottleneckConfig,
    simulate_bottleneck,
)
from phase5_trajectories.open_road_bottleneck_2lane import (
    Bottleneck2LaneConfig,
    simulate_bottleneck_2lane,
)


def test_phase3_temporary_alert_10s_runs_collision_free() -> None:
    cfg = CorridorConfig(cutins_enabled=True, seed=42, duration_s=240.0, warmup_s=120.0)
    av = ResilientCloudController(ResilientConfig(alert_duration_s=10.0))
    res = run_corridor(cfg, controller="resilient_cloud", penetration_rate=0.10, tau_cloud_s=2.0, av_controller=av)
    assert res.metrics["collisions"] == 0.0
    assert av.cutin_detections > 0
    assert res.metrics["throughput_vph"] > 0.0


def test_phase4_multilane_accepts_custom_resilient_cfg() -> None:
    r_cfg = ResilientConfig(alert_duration_s=10.0)
    hook = MultiLaneAVHook("resilient_cloud", tau_cloud_s=2.0, resilient_cfg=r_cfg)
    assert hook.resilient is not None
    assert hook.resilient.cfg.alert_duration_s == 10.0

    row, _ = simulate_p4_run(
        controller="resilient_cloud",
        penetration_rate=0.10,
        seed=42,
        duration_s=40.0,
        warmup_s=10.0,
        resilient_cfg=r_cfg,
    )
    assert row["collisions"] == 0.0
    assert row["throughput_vph"] > 0.0


def test_merge_awareness_ablation_offsets_and_no_map() -> None:
    cfg = BottleneckConfig(ramp_inflow_veh_h=480.0, total_s=240.0, warmup_s=60.0)

    res_exact = simulate_bottleneck(
        cfg,
        seed=42,
        penetration=0.10,
        controller="resilient_cloud",
        tau_cloud_s=2.0,
        resilient_cfg=ResilientConfig(alert_duration_s=10.0, merge_ignore_x_m=MERGE_X_M, merge_ignore_half_width_m=100.0),
    )
    res_offset = simulate_bottleneck(
        cfg,
        seed=42,
        penetration=0.10,
        controller="resilient_cloud",
        tau_cloud_s=2.0,
        resilient_cfg=ResilientConfig(alert_duration_s=10.0, merge_ignore_x_m=MERGE_X_M + 200.0, merge_ignore_half_width_m=100.0),
    )
    res_nomap = simulate_bottleneck(
        cfg,
        seed=42,
        penetration=0.10,
        controller="resilient_cloud",
        tau_cloud_s=2.0,
        resilient_cfg=ResilientConfig(alert_duration_s=10.0, merge_ignore_x_m=None, merge_ignore_half_width_m=0.0),
    )

    assert res_exact.metrics["collisions"] == 0.0
    assert res_offset.metrics["collisions"] == 0.0
    assert res_nomap.metrics["collisions"] == 0.0
    assert res_exact.metrics["resilient_cutin_detections"] == 0.0
    assert res_offset.metrics["resilient_cutin_detections"] > 0.0
    assert res_nomap.metrics["resilient_cutin_detections"] > 0.0


def test_2lane_mobil_bottleneck_collision_free_and_lane_changes() -> None:
    cfg = Bottleneck2LaneConfig(
        mainline_inflow_per_lane_veh_h=1650.0,
        ramp_inflow_veh_h=480.0,
        total_s=240.0,
        warmup_s=60.0,
    )
    res_hu = simulate_bottleneck_2lane(cfg, seed=42, controller="human", record_upstream_grid=True)
    assert res_hu.metrics["collisions"] == 0.0
    assert res_hu.metrics["lane_changes"] > 0.0
    assert res_hu.metrics["ramp_merged_scored"] > 0.0
    assert res_hu.metrics["throughput_veh_h"] > 2000.0
    assert res_hu.upstream_samples is not None
    assert len(res_hu.upstream_samples[0]) > 100

    res_cl = simulate_bottleneck_2lane(
        cfg, seed=42, penetration=0.10, controller="cloud_lookahead", tau_cloud_s=2.0
    )
    assert res_cl.metrics["collisions"] == 0.0
    assert res_cl.metrics["cloud_window_hit_fraction"] > 0.95


def test_freeflow_headway_cap_tweak_behavior() -> None:
    cfg_orig = ControllerConfig()
    cfg_cap = ControllerConfig(freeflow_headway_cap_s=1.85)
    assert cfg_orig.freeflow_headway_cap_s is None

    v = np.array([22.0])
    gap_large = np.array([60.0])  # headway ~2.73 s > 1.85 s
    v_lead = np.array([24.0])
    u_target = np.array([23.0])

    # In free flow (v_down >= 18 m/s), capped controller accelerates more to narrow the excess gap
    a_orig_ff = cloud_lookahead_accel(v, gap_large, v_lead, u_target, np.array([21.0]), cfg_orig)
    a_cap_ff = cloud_lookahead_accel(v, gap_large, v_lead, u_target, np.array([21.0]), cfg_cap)
    assert float(a_cap_ff[0]) > float(a_orig_ff[0])

    # In congestion (v_down < 18 m/s), capped controller is identical to original
    a_orig_jam = cloud_lookahead_accel(v, gap_large, v_lead, u_target, np.array([10.0]), cfg_orig)
    a_cap_jam = cloud_lookahead_accel(v, gap_large, v_lead, u_target, np.array([10.0]), cfg_cap)
    assert np.allclose(a_orig_jam, a_cap_jam)
