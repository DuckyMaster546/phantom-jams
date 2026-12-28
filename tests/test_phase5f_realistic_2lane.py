"""Tests for Milestone 5F-lite: 2-lane cloud_drop_rate support and Phase 5F helpers."""

from __future__ import annotations

import numpy as np
import pandas as pd
import pytest

from phase2_sim.highway_env import load_calibrated_driver_bank
from phase5_trajectories.open_road_bottleneck_2lane import (
    Bottleneck2LaneConfig,
    simulate_bottleneck_2lane,
)
from phase5_trajectories.phase5f_2lane_robustness import (
    CONDITIONS as P5F_2LANE_CONDITIONS,
    find_smallest_significant_share,
    paired_vs_human,
    summarize_condition,
)
from phase5_trajectories.phase5f_phase4_30seed import (
    _run_p4_job,
    _summarize as summarize_p4,
)


def test_2lane_cloud_drop_rate_validation() -> None:
    cfg = Bottleneck2LaneConfig(total_s=60.0, warmup_s=20.0)
    bank = load_calibrated_driver_bank()
    with pytest.raises(ValueError):
        simulate_bottleneck_2lane(cfg, seed=42, controller="cloud_lookahead", penetration=0.10, tau_cloud_s=2.0, bank=bank, cloud_drop_rate=-0.1)
    with pytest.raises(ValueError):
        simulate_bottleneck_2lane(cfg, seed=42, controller="cloud_lookahead", penetration=0.10, tau_cloud_s=2.0, bank=bank, cloud_drop_rate=1.0)


def test_2lane_cloud_drop_rate_deterministic_and_collision_free() -> None:
    cfg = Bottleneck2LaneConfig(total_s=180.0, warmup_s=60.0)
    bank = load_calibrated_driver_bank()
    r0 = simulate_bottleneck_2lane(
        cfg, seed=42, controller="cloud_lookahead", penetration=0.10, tau_cloud_s=2.0, bank=bank, cloud_drop_rate=0.0
    )
    assert r0.metrics["collisions"] == 0.0
    assert r0.metrics["cloud_updates_dropped_fraction"] == 0.0

    r30_a = simulate_bottleneck_2lane(
        cfg, seed=42, controller="cloud_lookahead", penetration=0.10, tau_cloud_s=2.0, bank=bank, cloud_drop_rate=0.30
    )
    r30_b = simulate_bottleneck_2lane(
        cfg, seed=42, controller="cloud_lookahead", penetration=0.10, tau_cloud_s=2.0, bank=bank, cloud_drop_rate=0.30
    )
    assert r30_a.metrics["collisions"] == 0.0
    assert r30_a.metrics["throughput_veh_h"] == r30_b.metrics["throughput_veh_h"]
    assert r30_a.metrics["cloud_updates_dropped_fraction"] == r30_b.metrics["cloud_updates_dropped_fraction"]
    assert 0.15 < r30_a.metrics["cloud_updates_dropped_fraction"] < 0.45


def test_find_smallest_significant_share_and_paired_helper() -> None:
    keys = [c[0] for c in P5F_2LANE_CONDITIONS]
    assert "cloud_2pct_t2" in keys
    assert "cloud_10pct_t10" in keys
    assert "cloud_10pct_t2_drop30" in keys

    fake_paired = {
        "cloud_2pct_t2": {"throughput_veh_h": {"significant_gt_0": False}},
        "cloud_5pct_t2": {"throughput_veh_h": {"significant_gt_0": False}},
        "cloud_10pct_t2": {"throughput_veh_h": {"significant_gt_0": True}},
        "cloud_15pct_t2": {"throughput_veh_h": {"significant_gt_0": True}},
        "cloud_20pct_t2": {"throughput_veh_h": {"significant_gt_0": True}},
    }
    assert find_smallest_significant_share(fake_paired) == 10
    assert find_smallest_significant_share({}) is None

    df_h = pd.DataFrame({
        "seed": [42, 43, 44],
        "throughput_veh_h": [3600.0, 3610.0, 3620.0],
        "throughput_per_lane_veh_h": [1800.0, 1805.0, 1810.0],
        "travel_time_s": [212.0, 213.0, 214.0],
        "speed_std_kmh": [10.0, 11.0, 12.0],
        "peak_upstream_drop_kmh": [30.0, 31.0, 32.0],
        "hard_brake_events": [180.0, 185.0, 190.0],
        "hard_brake_events_shield": [2.0, 2.0, 2.0],
        "hard_brake_events_non_shield": [178.0, 183.0, 188.0],
        "min_gap_m": [4.0, 4.1, 4.2],
        "collisions": [0.0, 0.0, 0.0],
        "cloud_window_hit_fraction": [np.nan, np.nan, np.nan],
        "cloud_updates_dropped_fraction": [0.0, 0.0, 0.0],
    })
    df_c = df_h.copy()
    df_c["throughput_veh_h"] = df_h["throughput_veh_h"] + 80.0
    df_c["throughput_per_lane_veh_h"] = df_h["throughput_per_lane_veh_h"] + 40.0
    df_c["cloud_window_hit_fraction"] = [1.0, 1.0, 1.0]
    st = summarize_condition(df_c)
    assert st["n_seeds"] == 3
    assert st["cloud_window_hit_fraction"]["mean"] == 1.0
    p = paired_vs_human(df_c, df_h)
    assert p["throughput_veh_h"]["mean_diff"] == pytest.approx(80.0)
    assert p["throughput_veh_h"]["significant_gt_0"] is True


def test_phase4_30seed_job_and_churn_summary() -> None:
    row_h = _run_p4_job(("human", 0.0, 42))
    row_c = _run_p4_job(("cloud_lookahead", 0.10, 42))
    assert row_h["collisions"] == 0.0
    assert row_c["collisions"] == 0.0
    assert row_c["throughput_vph"] > row_h["throughput_vph"]

    df_fake = pd.DataFrame([
        {**row_c, "seed": 42, "weaving_churn": 0},
        {**row_c, "seed": 43, "weaving_churn": 1},
    ])
    s = summarize_p4(df_fake)
    assert s["n_seeds"] == 2
    assert s["churn_seeds"] == 1
    assert s["churn_seed_ids"] == [43]
