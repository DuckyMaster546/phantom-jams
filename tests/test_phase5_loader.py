"""Tests for the Phase 5 NGSIM US-101 loader (units, smoothing, pairs, checksums)."""

import hashlib
import json

import numpy as np
import pandas as pd
import pytest

from phase5_trajectories import download_ngsim
from phase5_trajectories.loader import (
    FT_TO_M,
    central_derivatives,
    extract_leader_follower_pairs,
    ft_to_m,
    jerk,
    ms_to_s,
    sema_smooth,
)


def test_unit_conversion_feet_and_milliseconds():
    assert ft_to_m(1.0) == pytest.approx(0.3048)
    assert ft_to_m(0.0) == 0.0
    # 100 ft/s = 30.48 m/s, and the same factor converts ft/s^2 to m/s^2.
    np.testing.assert_allclose(ft_to_m([100.0, -10.0]), [30.48, -3.048])
    assert ms_to_s(100.0) == pytest.approx(0.1)
    np.testing.assert_allclose(ms_to_s([0.0, 1500.0]), [0.0, 1.5])
    assert FT_TO_M == 0.3048


def _trajectory(follower_lanes, leader_ids, n, period=1, follower=10, start_ms=0, gap_m=20.0,
                follower_class=2, leader_class=2, leader_lane_override=None):
    """Build follower rows plus matching leader rows in SI units."""
    rows = []
    leaders_needed = {}
    for i in range(n):
        t = start_ms + 100 * i
        lane = follower_lanes[i]
        lead = leader_ids[i]
        y = 5.0 * 0.1 * i
        rows.append(
            dict(period=period, vehicle_id=follower, global_time=t, lane_id=lane,
                 v_class=follower_class, y_m=y, length_m=4.5, preceding=lead)
        )
        if lead > 0:
            leaders_needed[(lead, t)] = (i, lane)
    for (lead, t), (i, lane) in leaders_needed.items():
        y = 5.0 * 0.1 * i
        lead_len = 4.5
        lead_lane = lane if leader_lane_override is None else leader_lane_override[i]
        rows.append(
            dict(period=period, vehicle_id=lead, global_time=t, lane_id=lead_lane,
                 v_class=leader_class, y_m=y + lead_len + gap_m, length_m=lead_len, preceding=0)
        )
    return pd.DataFrame(rows)


def test_pair_extraction_keeps_runs_of_at_least_150_frames():
    n = 200
    df = _trajectory([2] * n, [7] * n, n)
    pairs = extract_leader_follower_pairs(df)
    assert len(pairs) == 1
    row = pairs.iloc[0]
    assert row.follower_id == 10 and row.leader_id == 7 and row.lane_id == 2
    assert row.n_frames == 200
    assert row.duration_s == pytest.approx(19.9)
    assert row.min_gap_m == pytest.approx(20.0)


def test_pair_extraction_drops_runs_shorter_than_150_frames():
    n = 149
    df = _trajectory([2] * n, [7] * n, n)
    assert len(extract_leader_follower_pairs(df)) == 0
    n = 150
    df = _trajectory([2] * n, [7] * n, n)
    pairs = extract_leader_follower_pairs(df)
    assert len(pairs) == 1 and pairs.iloc[0].n_frames == 150


def test_pair_extraction_splits_on_lane_change():
    # 400 frames together, but the follower changes from lane 2 to lane 3 at frame 200.
    n = 400
    lanes = [2] * 200 + [3] * 200
    df = _trajectory(lanes, [7] * n, n)
    pairs = extract_leader_follower_pairs(df).sort_values("start_time_ms")
    assert len(pairs) == 2
    assert list(pairs.lane_id) == [2, 3]
    assert list(pairs.n_frames) == [200, 200]


def test_pair_extraction_splits_when_leader_changes():
    n = 400
    leaders = [7] * 180 + [8] * 220
    df = _trajectory([1] * n, leaders, n)
    pairs = extract_leader_follower_pairs(df).sort_values("start_time_ms")
    assert list(pairs.leader_id) == [7, 8]
    assert list(pairs.n_frames) == [180, 220]


def test_pair_extraction_requires_positive_spacing_mainline_and_cars():
    n = 200
    overlapping = _trajectory([2] * n, [7] * n, n, gap_m=-1.0)
    assert len(extract_leader_follower_pairs(overlapping)) == 0

    ramp = _trajectory([7] * n, [7] * n, n)
    assert len(extract_leader_follower_pairs(ramp)) == 0

    truck_follower = _trajectory([2] * n, [7] * n, n, follower_class=3)
    assert len(extract_leader_follower_pairs(truck_follower)) == 0

    leader_elsewhere = _trajectory([2] * n, [7] * n, n, leader_lane_override=[3] * n)
    assert len(extract_leader_follower_pairs(leader_elsewhere)) == 0


def test_smoothing_suppresses_spikes_and_preserves_smooth_motion():
    dt = 0.1
    t = np.arange(0, 40, dt)
    clean = 10.0 * t + 0.5 * 0.3 * t**2  # smooth acceleration of 0.3 m/s^2
    noisy = clean.copy()
    spikes = [50, 120, 200, 300]
    noisy[spikes] += np.array([1.5, -1.2, 1.8, -1.6])

    _, a_noisy = central_derivatives(noisy, dt)
    smoothed = sema_smooth(noisy, T=1.0, dt=dt)
    v_s, a_s = central_derivatives(smoothed, dt)
    _, a_clean = central_derivatives(clean, dt)

    interior = slice(5, -5)
    assert np.max(np.abs(a_noisy[interior])) > 50.0
    assert np.max(np.abs(a_s[interior])) < 0.2 * np.max(np.abs(a_noisy[interior]))
    # Smooth motion is preserved away from the injected spikes (within 6 s of a spike
    # the filter necessarily spreads part of the spike into neighbouring samples).
    away = np.ones(len(t), dtype=bool)
    # Odd-reflection padding bends constant-acceleration motion near the two ends,
    # so the edge region (3 s, the kernel half-width) is excluded here.
    away[:30] = False
    away[-30:] = False
    for s in spikes:
        away[max(s - 60, 0) : s + 61] = False
    assert np.max(np.abs(a_s[away] - 0.3)) < 0.05
    assert np.sqrt(np.mean((a_s[away] - a_clean[away]) ** 2)) < 0.05
    # On a clean trajectory with no spikes, smoothing keeps the motion smooth.
    _, a_clean_smoothed = central_derivatives(sema_smooth(clean, T=1.0, dt=dt), dt)
    assert np.max(np.abs(a_clean_smoothed[40:-40] - 0.3)) < 1e-6
    # Speed stays close to the true speed.
    v_true = 10.0 + 0.3 * t
    assert np.max(np.abs(v_s[interior] - v_true[interior])) < 0.3


def test_smoothing_leaves_constant_velocity_unchanged_including_edges():
    t = np.arange(0, 10, 0.1)
    y = 3.0 + 12.0 * t
    ys = sema_smooth(y, T=1.0)
    np.testing.assert_allclose(ys, y, atol=1e-9)
    v, a = central_derivatives(ys)
    np.testing.assert_allclose(v, 12.0, atol=1e-8)
    np.testing.assert_allclose(a, 0.0, atol=1e-8)
    j = jerk(a)
    np.testing.assert_allclose(j[1:-1], 0.0, atol=1e-7)


def test_download_url_filters_us101_and_checksum_verification(tmp_path):
    url = download_ngsim.download_url()
    assert url.startswith("https://data.transportation.gov/resource/8ect-6jqj.csv?")
    assert "location%3D%27us-101%27" in url

    sample = tmp_path / "sample.csv"
    sample.write_text("vehicle_id,location\n1,us-101\n2,us-101\n")
    digest = hashlib.sha256(sample.read_bytes()).hexdigest()
    ok, actual = download_ngsim.verify(sample, {"sha256": digest, "rows": 2})
    assert ok and actual["rows"] == 2
    ok, _ = download_ngsim.verify(sample, {"sha256": "0" * 64, "rows": 2})
    assert not ok


def test_recorded_checksums_file_is_complete():
    meta = json.loads(download_ngsim.CHECKSUMS_PATH.read_text())["ngsim_us101"]
    assert meta["dataset_id"] == "8ect-6jqj"
    assert meta["locations_in_file"] == ["us-101"]
    assert len(meta["sha256"]) == 64
    assert meta["rows"] > 0
    assert len(meta["recording_periods"]) == 3
