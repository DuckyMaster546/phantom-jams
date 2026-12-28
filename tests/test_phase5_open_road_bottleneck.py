"""Unit tests for Phase 5 Part 3C-EXT (5 km open-road bottleneck & safety-shield audit)."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from phase5_trajectories import open_road_bottleneck as orb
from phase5_trajectories import open_road_replay as orr

REPO_ROOT = Path(__file__).resolve().parents[1]


def test_deterministic_av_slot_spacing() -> None:
    """AVs are spread evenly among main-line vehicles at 0%, 5%, and 10%."""
    slots_0 = [i for i in range(100) if orb.is_av_mainline_slot(i, 0.0)]
    slots_5 = [i for i in range(100) if orb.is_av_mainline_slot(i, 0.05)]
    slots_10 = [i for i in range(100) if orb.is_av_mainline_slot(i, 0.10)]
    assert slots_0 == []
    assert len(slots_5) == 5
    assert len(slots_10) == 10
    assert np.all(np.diff(slots_5) == 20)
    assert np.all(np.diff(slots_10) == 10)


def test_fixed_detector_throughput_and_no_collisions() -> None:
    """Throughput equals exact fixed-detector crossings / scored hours, with 0 collisions."""
    cfg = orb.BottleneckConfig(total_s=240.0, warmup_s=60.0, ramp_inflow_veh_h=300.0)
    res = orb.simulate_bottleneck(cfg, seed=42, condition="human", penetration=0.0, controller="human")
    m = res.metrics
    expected_q = m["detector_crossings"] / ((cfg.total_s - cfg.warmup_s) / 3600.0)
    assert math.isclose(m["throughput_veh_h"], expected_q, rel_tol=1e-9, abs_tol=1e-9)
    assert m["collisions"] == 0.0
    assert m["min_gap_m"] > 0.0
    assert m["mean_active_cars"] >= 90.0
    assert m["max_main_queue"] <= 2.0


def test_paired_seed_determinism() -> None:
    """Same seed produces bit-for-bit identical metrics; different seed differs."""
    cfg = orb.BottleneckConfig(total_s=200.0, warmup_s=60.0, ramp_inflow_veh_h=300.0)
    r1 = orb.simulate_bottleneck(cfg, seed=50, condition="cloud_lookahead_tau2", penetration=0.10, controller="cloud_lookahead", tau_cloud_s=2.0)
    r2 = orb.simulate_bottleneck(cfg, seed=50, condition="cloud_lookahead_tau2", penetration=0.10, controller="cloud_lookahead", tau_cloud_s=2.0)
    r3 = orb.simulate_bottleneck(cfg, seed=51, condition="cloud_lookahead_tau2", penetration=0.10, controller="cloud_lookahead", tau_cloud_s=2.0)
    assert r1.metrics["throughput_veh_h"] == r2.metrics["throughput_veh_h"]
    assert r1.metrics["hard_brake_events"] == r2.metrics["hard_brake_events"]
    assert r1.metrics["travel_time_s"] != r3.metrics["travel_time_s"]


def test_high_merge_rate_triggers_bottleneck_and_cloud_window_filled() -> None:
    """High merge rate triggers an upstream stop-and-go bottleneck; Cloud window is filled."""
    cfg = orb.BottleneckConfig(total_s=360.0, warmup_s=120.0, ramp_inflow_veh_h=480.0)
    r_h = orb.simulate_bottleneck(cfg, seed=42, condition="human", penetration=0.0, controller="human")
    r_c = orb.simulate_bottleneck(
        cfg,
        seed=42,
        condition="cloud_lookahead_tau2",
        penetration=0.10,
        controller="cloud_lookahead",
        tau_cloud_s=2.0,
    )
    assert r_h.metrics["collisions"] == 0.0
    assert r_c.metrics["collisions"] == 0.0
    assert r_h.metrics["mean_active_cars"] >= 100.0
    assert r_h.metrics["peak_upstream_drop_kmh"] > 30.0
    assert r_c.metrics["cloud_window_hit_fraction"] > 0.95
    assert r_c.metrics["cloud_checks"] > 1000.0


def test_shield_audit_accounting_bottleneck() -> None:
    """Safety-shield audit obeys exact additive identities and human/AV split."""
    cfg = orb.BottleneckConfig(total_s=240.0, warmup_s=60.0, ramp_inflow_veh_h=480.0)
    r_h = orb.simulate_bottleneck(cfg, seed=42, condition="human", penetration=0.0, controller="human")
    r_av = orb.simulate_bottleneck(
        cfg, seed=42, condition="follower_stopper", penetration=0.10, controller="follower_stopper"
    )

    for r in (r_h, r_av):
        m = r.metrics
        assert m["hard_brake_events"] == m["hard_brake_events_shield"] + m["hard_brake_events_non_shield"]
        assert m["hard_brake_events"] == m["hard_brake_events_human"] + m["hard_brake_events_av"]
        assert m["hard_brake_events_non_shield"] == (
            m["hard_brake_events_human_non_shield"] + m["hard_brake_events_av_non_shield"]
        )
        assert m["shield_overrides_total"] == m["shield_overrides_human"] + m["shield_overrides_av"]
        assert m["shield_override_rate_human_per_car_min"] >= 0.0

    assert math.isnan(r_h.metrics["shield_override_rate_av_per_car_min"])
    assert math.isfinite(r_av.metrics["shield_override_rate_av_per_car_min"])
    assert r_av.metrics["shield_override_rate_av_per_car_min"] >= 0.0


def test_shield_audit_accounting_3c_replay() -> None:
    """Part 3C replay records exact human/AV shield override rates and hard-brake split."""
    t = np.arange(0.0, 60.0 + 1e-9, 0.1)
    # Synthetic stop-and-go leader: drops from 18 m/s to 3 m/s and recovers
    v = 11.0 + 7.0 * np.cos(2.0 * np.pi * t / 30.0)
    x = np.cumsum(np.r_[0.0, 0.5 * (v[:-1] + v[1:]) * 0.1])
    leader = orr.Leader(
        period=2,
        vehicle_id=99999,
        lane=2,
        start_time_ms=0,
        t=t,
        x=x,
        v=v,
        a=np.gradient(v, 0.1),
        length_m=5.0,
    )
    r_h = orr.simulate_platoon(leader, seed=1000, condition="human", n_av=0, controller="human", tau_cloud_s=None)
    r_av = orr.simulate_platoon(
        leader, seed=1000, condition="follower_stopper", n_av=2, controller="follower_stopper", tau_cloud_s=None
    )

    for r in (r_h, r_av):
        m = r.metrics
        assert m["hard_brake_events"] == m["hard_brake_events_shield"] + m["hard_brake_events_non_shield"]
        assert m["hard_brake_events"] == m["hard_brake_events_human"] + m["hard_brake_events_av"]
        assert m["shield_overrides_total"] == m["shield_overrides_human"] + m["shield_overrides_av"]
        assert m["shield_override_rate_human_per_car_min"] >= 0.0

    assert math.isnan(r_h.metrics["shield_override_rate_av_per_car_min"])
    assert math.isfinite(r_av.metrics["shield_override_rate_av_per_car_min"])


def test_committed_3c_ext_artifacts_valid() -> None:
    """Committed JSON/CSV/PNG artifacts for 3C-EXT and shield audit exist and have 0 collisions."""
    bn_json = REPO_ROOT / "results" / "phase5" / "open_road_bottleneck.json"
    sh_json = REPO_ROOT / "results" / "phase5" / "safety_shield_audit.json"
    bn_csv = REPO_ROOT / "results" / "phase5" / "open_road_bottleneck.csv"
    sh_csv = REPO_ROOT / "results" / "phase5" / "safety_shield_audit.csv"
    fig_bn = REPO_ROOT / "phase5_trajectories" / "figures" / "open_road_bottleneck.png"
    fig_sh = REPO_ROOT / "phase5_trajectories" / "figures" / "safety_shield_audit.png"

    for p in (bn_json, sh_json, bn_csv, sh_csv, fig_bn, fig_sh):
        assert p.exists(), f"Missing artifact: {p}"
        assert p.stat().st_size > 0, f"Empty artifact: {p}"

    bn = json.loads(bn_json.read_text(encoding="utf-8"))
    assert bn["total_runs"] == 810
    assert bn["total_collisions"] == 0
    assert set(bn["by_merge_rate"].keys()) == {"low", "medium", "high"}

    sh = json.loads(sh_json.read_text(encoding="utf-8"))
    assert len(sh["part_3c_open_road_replay"]) == 9
    assert set(sh["part_3c_ext_open_road_bottleneck"].keys()) == {"low", "medium", "high"}
