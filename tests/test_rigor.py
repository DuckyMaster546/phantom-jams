"""Tests for the scientific-rigor audit: 95% CIs, paired seeds, throughput identity,
the pure Horn (k_eq = 0) ring-road comparison, and removal of the stale SUMO folder."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

from bench_stats import mean_ci95, paired_diff_ci95, t_critical_95
from phase2_sim.highway_env import CorridorConfig, run_simulation
from phase2_sim.run_phase2 import DEFAULT_SEEDS as PHASE2_SEEDS
from phase2_sim.run_phase2 import run_all_experiments
from phase3_resilient.run_benchmarks import SEEDS as PHASE3_SEEDS
from phase3_resilient.run_benchmarks import run_benchmarks

REPO_ROOT = Path(__file__).resolve().parent.parent


def _load_ring_demo():
    spec = importlib.util.spec_from_file_location("ring_road_demo", REPO_ROOT / "demo" / "ring_road_demo.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_student_t_critical_values_match_reference_table():
    # Standard two-sided 95% t critical values for n = 2, 5, 30 (df = 1, 4, 29).
    assert t_critical_95(2) == pytest.approx(12.706, abs=1e-3)
    assert t_critical_95(5) == pytest.approx(2.776, abs=1e-3)
    assert t_critical_95(30) == pytest.approx(2.045, abs=1e-3)


def test_mean_ci95_matches_hand_computation():
    vals = np.array([1.0, 2.0, 3.0, 4.0, 5.0])
    st = mean_ci95(vals)
    half = 2.7764451051977987 * vals.std(ddof=1) / np.sqrt(5)
    assert st["mean"] == pytest.approx(3.0)
    assert st["ci95_half"] == pytest.approx(half, rel=1e-6)


def test_paired_difference_uses_matching_seeds_only():
    a = {1: 5.0, 2: 7.0, 3: 9.0}
    b = {1: 4.0, 2: 4.0, 3: 6.0, 4: 100.0}  # seed 4 has no match in a
    d = paired_diff_ci95(a, b)
    assert d["n_pairs"] == 3
    assert d["mean_diff"] == pytest.approx((1.0 + 3.0 + 3.0) / 3.0)


def test_default_benchmarks_use_30_paired_seeds():
    assert len(PHASE2_SEEDS) == 30 and len(set(PHASE2_SEEDS)) == 30
    assert len(PHASE3_SEEDS) == 30 and len(set(PHASE3_SEEDS)) == 30
    assert tuple(PHASE2_SEEDS) == tuple(PHASE3_SEEDS)


def test_closed_loop_throughput_is_density_times_mean_speed():
    cfg = CorridorConfig(duration_s=260.0, av_activate_s=80.0, warmup_s=140.0, seed=42)
    m = run_simulation(cfg, "cloud_lookahead", 0.05, 2.0).metrics
    density_veh_per_km = cfg.n_cars / (cfg.road_length_m / 1000.0)
    assert density_veh_per_km == pytest.approx(50.0)
    assert m["throughput_vph"] == pytest.approx(density_veh_per_km * m["mean_speed_kmh"], rel=1e-9)


def test_phase2_fast_outputs_include_ci_and_paired_differences(tmp_path):
    out = run_all_experiments(out_dir=tmp_path, seeds=(42, 43), duration_s=280.0, activate_s=80.0,
                              warmup_s=140.0, workers=2)
    pen = out["penetration"]
    assert {"throughput_vph_ci95", "speed_std_kmh_ci95", "hard_brake_events_ci95"} <= set(pen.columns)
    assert (pen["n_seeds"] == 2).all()
    paired = out["paired"]
    assert (tmp_path / "paired_vs_human.csv").exists()
    assert set(paired["reference"]) == {"human"}
    assert (paired["n_pairs"] == 2).all()
    assert (pen["collisions_mean"] == 0).all()


def test_phase3_summary_includes_ci_and_paired_differences(tmp_path):
    run_benchmarks(out_dir=tmp_path, seeds=(42, 43, 44), workers=2)
    summary = json.loads((tmp_path / "phase3_summary.json").read_text())
    assert all("throughput_vph_ci95" in row for row in summary["main"])
    paired = summary["paired"]
    refs = {(p["controller"], p["reference"]) for p in paired}
    assert ("resilient_cloud", "cloud_lookahead") in refs
    assert ("resilient_cloud", "human") in refs
    assert all(p["n_pairs"] == 3 for p in paired)
    # With cut-ins off, Resilient Cloud is identical to Cloud Look-Ahead on every seed.
    off = [p for p in paired if p["experiment"] == "main" and not p["cutins_enabled"]
           and p["controller"] == "resilient_cloud" and p["reference"] == "cloud_lookahead"]
    assert off and all(p["mean_diff"] == 0.0 for p in off)
    assert summary["total_collisions"] == 0


def test_ring_demo_default_is_unchanged_and_pure_horn_differs():
    demo = _load_ring_demo()
    v_eq = demo.equilibrium_speed()
    modified = demo.simulate("switch", v_eq)
    explicit = demo.simulate("switch", v_eq, k_eq=demo.K_EQ)
    pure = demo.simulate("switch", v_eq, k_eq=0.0)
    np.testing.assert_array_equal(modified["v"], explicit["v"])
    assert not np.array_equal(modified["v"], pure["v"])
    assert pure["min_gap"] > 0.0
    # The modified controller anchors the ring near the known equilibrium speed.
    settled_mod = demo.speed_stats(modified, 303.0, demo.T_END)["mean"]
    settled_pure = demo.speed_stats(pure, 410.0, demo.T_END)["mean"]
    assert abs(settled_mod - v_eq * 3.6) < 0.1
    assert settled_pure < settled_mod - 1.0


def test_stale_phase2_sumo_folder_removed():
    assert not (REPO_ROOT / "phase2_sumo").exists()
    readme = (REPO_ROOT / "README.md").read_text()
    assert "phase2_sumo" not in readme
    assert "SUMO" not in readme
