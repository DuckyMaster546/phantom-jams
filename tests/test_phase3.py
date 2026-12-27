"""Unit and integration tests for the Phase 3 cut-in-resilient controllers."""

from __future__ import annotations

import json

import numpy as np
import pandas as pd
import pytest

from phase2_sim.controllers import ControllerConfig
from phase2_sim.highway_env import CorridorConfig, run_simulation
from phase3_resilient.controllers import (
    GapCeilingCloudController,
    ResilientCloudController,
    ResilientConfig,
    make_controller,
)
from phase3_resilient.corridor import AVObservation, run_corridor
from phase3_resilient.plots import make_all_plots
from phase3_resilient.run_benchmarks import run_benchmarks

SHORT = dict(duration_s=260.0, av_activate_s=80.0, warmup_s=140.0)


def _obs(t, ids, gaps, v=None, v_lead=None):
    n = len(ids)
    return AVObservation(
        t=t,
        dt=0.1,
        ids=np.asarray(ids),
        v=np.full(n, 10.0) if v is None else np.asarray(v, dtype=float),
        gap_front=np.asarray(gaps, dtype=float),
        v_lead=np.full(n, 10.0) if v_lead is None else np.asarray(v_lead, dtype=float),
        u_local=np.full(n, 11.0),
        v_down=np.full(n, 9.0),
        ctrl_cfg=ControllerConfig(),
    )


@pytest.mark.parametrize("controller", ["human", "follower_stopper", "bilateral", "cloud_lookahead"])
@pytest.mark.parametrize("cutins_enabled", [False, True])
@pytest.mark.parametrize("tau", [0.0, 2.0, 10.0])
def test_corridor_matches_phase2_bit_for_bit(controller, cutins_enabled, tau):
    cfg = CorridorConfig(cutins_enabled=cutins_enabled, seed=43)
    pen = 0.0 if controller == "human" else 0.05
    a = run_simulation(cfg, controller, pen, tau)
    b = run_corridor(cfg, controller, pen, tau)
    assert a.metrics == b.metrics


@pytest.mark.parametrize("controller", ["gap_ceiling_cloud", "resilient_cloud"])
@pytest.mark.parametrize("cutins_enabled", [False, True])
@pytest.mark.parametrize("pen", [0.05, 0.10])
def test_zero_collisions_phase3_controllers(controller, cutins_enabled, pen):
    cfg = CorridorConfig(cutins_enabled=cutins_enabled, seed=42, **SHORT)
    res = run_corridor(cfg, controller, pen, 2.0, av_controller=make_controller(controller))
    assert res.metrics["collisions"] == 0.0
    assert res.metrics["min_gap_m"] > 0.5


@pytest.mark.parametrize("pen", [0.05, 0.10])
def test_resilient_matches_cloud_exactly_when_cutins_off(pen):
    cfg = CorridorConfig(cutins_enabled=False, seed=44)
    cloud = run_corridor(cfg, "cloud_lookahead", pen, 2.0)
    ctrl = ResilientCloudController()
    res = run_corridor(cfg, "resilient_cloud", pen, 2.0, av_controller=ctrl)
    assert res.metrics == cloud.metrics
    assert ctrl.cutin_detections == 0
    assert not ctrl.fleet_alerted


def test_cutin_detection_switches_regime_on_sudden_gap_drop():
    ctrl = ResilientCloudController()
    cfg = ControllerConfig()

    # Step 1: no history yet, so Cloud Look-Ahead output.
    o1 = _obs(0.0, [7, 9], [50.0, 40.0])
    a1 = ctrl(_obs(0.0, [7, 9], [50.0, 40.0]))
    from phase2_sim.controllers import cloud_lookahead_accel
    ref = cloud_lookahead_accel(o1.v, o1.gap_front, o1.v_lead, o1.u_local, o1.v_down, cfg)
    np.testing.assert_array_equal(a1, ref)
    assert not ctrl.fleet_alerted

    # Step 2: gradual gap change (3 m) is not a cut-in.
    a2 = ctrl(_obs(0.1, [7, 9], [47.0, 38.0]))
    o2 = _obs(0.1, [7, 9], [47.0, 38.0])
    np.testing.assert_array_equal(
        a2, cloud_lookahead_accel(o2.v, o2.gap_front, o2.v_lead, o2.u_local, o2.v_down, cfg)
    )
    assert ctrl.cutin_detections == 0

    # Step 3: AV 7 sees a 20 m one-step drop (cut-in). Fleet alert switches both AVs.
    o3 = _obs(0.2, [7, 9], [27.0, 37.0])
    a3 = ctrl(o3)
    assert ctrl.cutin_detections == 1
    assert ctrl.fleet_alerted
    assert ctrl.first_alert_t == pytest.approx(0.2)
    cloud3 = cloud_lookahead_accel(o3.v, o3.gap_front, o3.v_lead, o3.u_local, o3.v_down, cfg)
    assert not np.allclose(a3, cloud3)

    # The switched output equals the cut-in-resilient IDM law for every AV.
    c = ResilientConfig()
    v = o3.v
    gap = np.maximum(o3.gap_front, 0.25)
    s_star = c.idm_standstill_m + np.maximum(
        0.0, v * c.idm_time_headway_s + v * (v - o3.v_lead) / (2.0 * np.sqrt(c.idm_accel * c.idm_decel))
    )
    expected = np.clip(
        c.idm_accel * (1.0 - (v / o3.u_local) ** 4 - (s_star / gap) ** 2), c.a_min, c.a_max
    )
    np.testing.assert_allclose(a3, expected)


def test_individual_mode_only_switches_the_detecting_av():
    ctrl = ResilientCloudController(ResilientConfig(fleet_alert=False))
    ctrl(_obs(0.0, [1, 2], [50.0, 50.0]))
    o = _obs(0.1, [1, 2], [25.0, 49.0])
    a = ctrl(o)
    from phase2_sim.controllers import cloud_lookahead_accel
    cloud = cloud_lookahead_accel(o.v, o.gap_front, o.v_lead, o.u_local, o.v_down, o.ctrl_cfg)
    assert a[1] == cloud[1]
    assert a[0] != cloud[0]


def test_detection_follows_persistent_ids_after_reorder():
    """Gap history is keyed by vehicle ID, so re-sorting the AV arrays is harmless."""
    ctrl = ResilientCloudController()
    ctrl(_obs(0.0, [3, 5], [45.0, 30.0]))
    ctrl(_obs(0.1, [5, 3], [29.0, 44.0]))  # same gaps, swapped order
    assert ctrl.cutin_detections == 0


def test_gap_ceiling_closes_large_gaps_only():
    ctrl = GapCeilingCloudController()
    from phase2_sim.controllers import cloud_lookahead_accel
    o = _obs(0.0, [1, 2], [20.0, 60.0], v=[10.0, 8.0], v_lead=[10.0, 10.0])
    a = ctrl(o)
    cloud = cloud_lookahead_accel(o.v, o.gap_front, o.v_lead, o.u_local, o.v_down, o.ctrl_cfg)
    assert a[0] == cloud[0]          # below 24 m: unchanged
    assert a[1] > cloud[1]           # above 24 m: speeds up to close the gap


def test_resilient_detects_cutins_in_simulation():
    cfg = CorridorConfig(cutins_enabled=True, seed=42)
    ctrl = ResilientCloudController()
    res = run_corridor(cfg, "resilient_cloud", 0.05, 2.0, av_controller=ctrl)
    assert res.metrics["cutin_events"] > 0
    assert ctrl.cutin_detections > 0
    assert ctrl.fleet_alerted


def test_reproducible_across_fixed_seeds():
    for controller in ("gap_ceiling_cloud", "resilient_cloud"):
        cfg = CorridorConfig(cutins_enabled=True, seed=45, **SHORT)
        a = run_corridor(cfg, controller, 0.10, 2.0, av_controller=make_controller(controller))
        b = run_corridor(cfg, controller, 0.10, 2.0, av_controller=make_controller(controller))
        assert a.metrics == b.metrics


def test_benchmark_and_plot_outputs(tmp_path):
    results = tmp_path / "results"
    figures = tmp_path / "figures"
    summary = run_benchmarks(out_dir=results, seeds=(42,), workers=1)
    csv = results / "phase3_benchmarks.csv"
    js = results / "phase3_summary.json"
    assert csv.exists() and js.exists()
    df = pd.read_csv(csv)
    assert set(df["experiment"]) == {"main", "threshold_sweep", "latency_sweep"}
    assert set(df["controller"]) == {
        "human", "follower_stopper", "cloud_lookahead", "gap_ceiling_cloud", "resilient_cloud"
    }
    assert (df["collisions"] == 0).all()
    loaded = json.loads(js.read_text())
    assert loaded["n_runs"] == len(df) == summary["n_runs"]
    assert loaded["total_collisions"] == 0

    paths = make_all_plots(results, figures)
    for p in paths:
        assert p.exists() and p.stat().st_size > 10_000
