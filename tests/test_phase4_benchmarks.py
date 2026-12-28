"""Verification tests for the Phase 4 multi-lane benchmark."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pandas as pd

from phase4_multilane.plots import plot_comparison, plot_spacetime
from phase4_multilane.run_benchmarks import (
    N_CARS,
    ROAD_LENGTH_M,
    SEEDS,
    build_jobs,
    simulate_run,
)

ROOT = Path(__file__).resolve().parent.parent
RESULTS = ROOT / "phase4_multilane" / "results"


def test_benchmark_jobs_cover_controllers_penetrations_and_five_seeds():
    jobs = build_jobs()
    assert SEEDS == (42, 43, 44, 45, 46)
    assert len(jobs) == 25
    controllers = {(ctrl, pen) for ctrl, pen, _seed in jobs}
    assert ("human", 0.0) in controllers
    assert ("cloud_lookahead", 0.05) in controllers
    assert ("cloud_lookahead", 0.10) in controllers
    assert ("resilient_cloud", 0.05) in controllers
    assert ("resilient_cloud", 0.10) in controllers
    for ctrl, pen in controllers:
        seeds = sorted(seed for c, p, seed in jobs if c == ctrl and p == pen)
        assert seeds == list(SEEDS)


def test_short_run_metrics_are_finite_and_throughput_matches_speed():
    row, traj = simulate_run("cloud_lookahead", 0.10, 42, duration_s=20.0, warmup_s=5.0, record=True)
    for key in (
        "throughput_vph",
        "hard_brake_events",
        "natural_cutins",
        "natural_cutin_rate_per_h",
        "mean_speed_kmh",
        "collisions",
    ):
        assert np.isfinite(row[key])
    expected = (N_CARS / ROAD_LENGTH_M) * (row["mean_speed_kmh"] / 3.6) * 3600.0
    assert abs(row["throughput_vph"] - expected) < 1e-6
    assert row["natural_cutins"] <= row["lane_changes"]
    assert row["natural_cutins_ahead_of_av"] <= row["natural_cutins"]
    assert row["collisions"] == 0
    assert traj is not None
    assert traj["x"].shape[1] == N_CARS
    assert set(np.unique(traj["lane"])).issubset({0, 1, 2})


def test_same_seed_is_reproducible():
    a, _ = simulate_run("resilient_cloud", 0.05, 43, duration_s=16.0, warmup_s=4.0)
    b, _ = simulate_run("resilient_cloud", 0.05, 43, duration_s=16.0, warmup_s=4.0)
    for key in ("throughput_vph", "hard_brake_events", "natural_cutins", "lane_changes", "mean_speed_kmh"):
        assert a[key] == b[key]


def test_versioned_benchmark_outputs_if_present():
    csv_path = RESULTS / "phase4_benchmarks.csv"
    json_path = RESULTS / "phase4_summary.json"
    if not csv_path.exists() or not json_path.exists():
        return
    df = pd.read_csv(csv_path)
    assert len(df) == 25
    assert set(df["seed"]) == set(SEEDS)
    assert set(df["controller"]) == {"human", "cloud_lookahead", "resilient_cloud"}
    assert (df["collisions"] == 0).all()
    assert (df["natural_cutins"] <= df["lane_changes"]).all()
    summary = json.loads(json_path.read_text())
    assert summary["n_seeds"] == 5
    assert summary["n_runs"] == 25
    assert summary["collisions_total"] == 0
    assert len(summary["aggregates"]) == 5


def test_plots_write_png(tmp_path):
    rows = []
    for seed in (42, 43):
        for ctrl, pen in (
            ("human", 0.0),
            ("cloud_lookahead", 5.0),
            ("resilient_cloud", 5.0),
            ("cloud_lookahead", 10.0),
            ("resilient_cloud", 10.0),
        ):
            rows.append({
                "controller": ctrl,
                "penetration_pct": pen,
                "seed": seed,
                "throughput_vph": 7000.0 + seed,
                "hard_brake_events": 4.0,
                "natural_cutin_rate_per_h": 20.0,
            })
    df = pd.DataFrame(rows)
    out = tmp_path / "comparison.png"
    plot_comparison(df, out)
    assert out.exists() and out.stat().st_size > 1000

    npz = RESULTS / "phase4_spacetime_seed42.npz"
    if npz.exists():
        fig = tmp_path / "spacetime.png"
        plot_spacetime(npz, fig)
        assert fig.exists() and fig.stat().st_size > 1000
