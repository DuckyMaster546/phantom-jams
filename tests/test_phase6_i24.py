"""Unit tests for Phase 6 Milestone 1 (synthetic trajectories only; no real I-24 data)."""

from __future__ import annotations

from datetime import datetime
import json
from pathlib import Path
import zipfile
from zoneinfo import ZoneInfo

import numpy as np
import pytest

from phase5_trajectories.loader import FT_TO_M as NGSIM_FT_TO_M, sema_smooth as orig_sema_smooth
from phase5_trajectories.wave_validation import measure_waves
from phase6_i24.analyze import audit_same_lane_overlaps
from phase6_i24.loader import (
    DEFAULT_X_REF_FT,
    DT_S,
    PASSENGER_CAR_CLASSES,
    SHORT_SEG_MAX_SAMPLES,
    VEHICLE_CLASSES,
    assign_wb_lane,
    epoch_to_local_datetime,
    fast_sema_smooth,
    ft_to_m,
    local_day_start_epoch,
    process_zip_to_parquet,
    split_and_resample_track,
    stream_i24_zip,
    travel_m_to_mile,
    x_ft_to_travel_m,
)
from phase6_i24.speed_field import (
    build_edie_grid_from_arrays,
    find_well_covered_stretches,
    select_congested_window,
)
from scripts import i24_loader as i24_stub


def _make_synthetic_zip(tmp_path: Path, records: list[dict], name: str = "synth.zip") -> Path:
    zp = tmp_path / name
    with zipfile.ZipFile(zp, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("synth.json", json.dumps(records))
    return zp


# ---------------------------------------------------------------- [T] Trap 1: Direction
def test_direction_wb_maps_to_increasing_travel_and_negative_wave_speed() -> None:
    # WB cars move toward SMALLER x_ft; travel_m must increase with time.
    x_ft = np.array([320000.0, 319900.0, 319800.0])
    tm = x_ft_to_travel_m(x_ft, x_ref_ft=DEFAULT_X_REF_FT)
    assert np.all(np.diff(tm) > 0)
    # Round-trip back to mile marker is exact.
    np.testing.assert_allclose(travel_m_to_mile(tm, x_ref_ft=DEFAULT_X_REF_FT), x_ft / 5280.0, atol=1e-9)

    # Synthetic backward wave moving upstream (against increasing travel_m) at -15 km/h
    nt, nx = 400, 80
    dt_s, dx_m = 1.0, 10.0
    t = np.arange(nt)[:, None] * dt_s
    x = np.arange(nx)[None, :] * dx_m
    c_true = -15.0
    lam = abs(c_true / 3.6) * 80.0
    v_mps = np.clip(45.0 + 20.0 * np.sin(2.0 * np.pi * (x - (c_true / 3.6) * t) / lam), 5.0, 110.0) / 3.6

    wm_full = measure_waves(v_mps, dt_s=dt_s, dx_m=dx_m, periodic=False, speed_range_kmh=(-35.0, 35.0))
    assert wm_full.raw_wave_speed_kmh < 0
    assert abs(wm_full.raw_wave_speed_kmh - c_true) <= 0.5

    # Flipping spatial axis simulates forgetting WB direction reversal: peak turns POSITIVE!
    wm_flipped_full = measure_waves(v_mps[:, ::-1], dt_s=dt_s, dx_m=dx_m, periodic=False, speed_range_kmh=(-35.0, 35.0))
    assert wm_flipped_full.raw_wave_speed_kmh > 0
    wm_flipped_default = measure_waves(v_mps[:, ::-1], dt_s=dt_s, dx_m=dx_m, periodic=False)
    assert wm_flipped_default.wave_corr_peak < wm_full.wave_corr_peak


# ---------------------------------------------------------------- [T] Trap 2: Vehicle classes
def test_vehicle_classes_differ_from_ngsim() -> None:
    assert VEHICLE_CLASSES[0] == "sedan"
    assert VEHICLE_CLASSES[1] == "midsize"
    assert VEHICLE_CLASSES[2] == "van"
    assert 2 not in PASSENGER_CAR_CLASSES
    assert PASSENGER_CAR_CLASSES == (0, 1)


# ---------------------------------------------------------------- [T] Trap 3: Units
def test_units_feet_to_meters_once() -> None:
    assert ft_to_m(1.0) == pytest.approx(NGSIM_FT_TO_M)
    assert ft_to_m(5280.0) == pytest.approx(1609.344)
    # 100 ft -> 30.48 m in split_and_resample_track (not double-converted)
    t = np.arange(0.0, 5.0, 0.04)
    x_ft = 320000.0 - 100.0 * t  # 100 ft/s = 30.48 m/s WB
    y_ft = np.full_like(t, 30.0)  # lane 2
    segs, _ = split_and_resample_track(t, x_ft, y_ft, t0_epoch_s=0.0)
    assert len(segs) == 1
    np.testing.assert_allclose(segs[0]["v_raw_mps"][2:-2], 30.48, atol=1e-3)
    np.testing.assert_allclose(segs[0]["lat_y_m"], 30.0 * 0.3048, atol=1e-5)


# ---------------------------------------------------------------- Half-open lane bounds
def test_wb_lane_assignment_half_open_bounds() -> None:
    ys = np.array([11.999, 12.0, 23.999, 24.0, 35.999, 36.0, 47.999, 48.0, 59.999, 60.0, -25.0, np.nan])
    expected = np.array([0, 1, 1, 2, 2, 3, 3, 4, 4, 0, 0, 0], dtype=np.int8)
    np.testing.assert_array_equal(assign_wb_lane(ys), expected)


# ---------------------------------------------------------------- [T] Trap 5: Gaps & observed mask
def test_edie_grid_keeps_gaps_as_nan_and_splits_stretches() -> None:
    # Two separate road stretches with a 300 m camera gap (e.g. Pole 25) between them.
    t = np.arange(0.0, 100.0, 0.1)
    n = len(t)
    # Stretch A: x in [100, 700] m; Gap: [700, 1100] m; Stretch B: [1100, 1700] m
    track_id = np.concatenate([np.zeros(n, dtype=np.int32), np.ones(n, dtype=np.int32)])
    seg_id = np.zeros(2 * n, dtype=np.int16)
    frame_id = np.concatenate([np.arange(n, dtype=np.int32), np.arange(n, dtype=np.int32)])
    t_s = np.concatenate([t, t])
    x_a = 100.0 + 6.0 * t
    x_b = 1100.0 + 6.0 * t
    travel_m = np.concatenate([x_a, x_b])
    lane_id = np.full(2 * n, 3, dtype=np.int8)

    field = build_edie_grid_from_arrays(
        track_id, seg_id, frame_id, t_s, travel_m, lane_id,
        dt_s=5.0, dx_m=50.0, t_min_s=0.0, t_max_s=100.0, x_min_m=0.0, x_max_m=1800.0,
    )
    # Gap bins covering [750, 1050) m must stay NaN and observed_mask == False.
    gap_slice = slice(15, 21)
    assert not np.any(field.observed_mask[:, :, gap_slice])
    assert np.all(np.isnan(field.speed_mps[:, :, gap_slice]))

    stretches = find_well_covered_stretches(
        field.observed_mask[2:3], dx_m=50.0, x_min_m=0.0, min_spatial_cov=0.02, min_length_m=300.0
    )
    assert len(stretches) == 2
    assert stretches[0]["x_end_m"] <= 750.0
    assert stretches[1]["x_start_m"] >= 1050.0


# ---------------------------------------------------------------- Edie definition exactness
def test_edie_speed_matches_space_mean_speed_not_point_average() -> None:
    # Car A travels 10 m/s for 1.0 s (10 m); Car B travels 2 m/s for 5.0 s (10 m) in same cell.
    # Total distance = 20 m, total time = 6.0 s -> Edie speed = 20 / 6 = 3.3333 m/s.
    # Naive per-step average of 10 steps at 10 m/s + 50 steps at 2 m/s is also 20/6 here,
    # so test unequal dt: Car A has 0.1 s step at 20 m/s (2 m), Car B has 0.2 s step at 5 m/s (1 m).
    # Edie = (2 + 1) / (0.1 + 0.2) = 10.0 m/s; naive average of speeds = 12.5 m/s.
    track_id = np.array([1, 1, 2, 2], dtype=np.int32)
    seg_id = np.zeros(4, dtype=np.int16)
    frame_id = np.array([0, 1, 0, 1], dtype=np.int32)
    t_s = np.array([0.0, 0.1, 0.0, 0.2], dtype=np.float64)
    travel_m = np.array([10.0, 12.0, 10.0, 11.0], dtype=np.float64)
    lane_id = np.array([1, 1, 1, 1], dtype=np.int8)

    field = build_edie_grid_from_arrays(
        track_id, seg_id, frame_id, t_s, travel_m, lane_id,
        dt_s=1.0, dx_m=50.0, t_min_s=0.0, t_max_s=2.0, x_min_m=0.0, x_max_m=50.0,
    )
    assert field.observed_mask[0, 0, 0]
    assert field.speed_mps[0, 0, 0] == pytest.approx(10.0)


# ---------------------------------------------------------------- [T] Trap 7: Streaming zip
def test_stream_zip_without_extracting(tmp_path: Path) -> None:
    t = np.arange(0.0, 4.0, 0.04) + 1669723200.0
    recs = [
        {
            "_id": {"$oid": "a1"},
            "direction": 1,  # EB -> dropped
            "coarse_vehicle_class": 0,
            "length": 15.0,
            "timestamp": t.tolist(),
            "x_position": (320000.0 + 80.0 * (t - t[0])).tolist(),
            "y_position": (-30.0 * np.ones_like(t)).tolist(),
        },
        {
            "_id": {"$oid": "b2"},
            "direction": -1,  # WB -> kept
            "coarse_vehicle_class": 2,  # van!
            "length": 18.0,
            "timestamp": t.tolist(),
            "x_position": (320000.0 - 80.0 * (t - t[0])).tolist(),
            "y_position": (30.0 * np.ones_like(t)).tolist(),
        },
    ]
    zp = _make_synthetic_zip(tmp_path, recs)
    out_dir = tmp_path / "cache"
    streamed = list(stream_i24_zip(zp))
    assert len(streamed) == 2

    manifest = process_zip_to_parquet(zp, date_str="2022-11-29", out_dir=out_dir, allow_in_repo=True)
    # Only the zip and cache exist; synth.json was never extracted to disk.
    assert not (tmp_path / "synth.json").exists()
    assert manifest["loader_audit"]["eastbound_dropped"] == 1
    assert manifest["loader_audit"]["wb_tracks_kept"] == 1
    assert manifest["loader_audit"]["wb_class_tracks"] == {"2_van": 1}


# ---------------------------------------------------------------- [T] Trap 8: Time zone DST
def test_timezone_uses_america_chicago_not_fixed_offset() -> None:
    # Nov 29, 2022 is CST (-06:00); July 1, 2022 is CDT (-05:00).
    winter = epoch_to_local_datetime(local_day_start_epoch("2022-11-29") + 6 * 3600)
    summer = epoch_to_local_datetime(local_day_start_epoch("2022-07-01") + 6 * 3600)
    assert winter.tzinfo == ZoneInfo("America/Chicago")
    assert winter.utcoffset().total_seconds() == -6 * 3600
    assert summer.utcoffset().total_seconds() == -5 * 3600
    assert winter.hour == 6 and summer.hour == 6


# ---------------------------------------------------------------- Decision 6.5.1: Gap limit
def test_gap_limit_splits_track_without_interpolating() -> None:
    t1 = np.arange(0.0, 2.0, 0.04)
    t2 = np.arange(2.8, 5.0, 0.04)  # 0.84 s gap > 0.5 s
    t = np.concatenate([t1, t2])
    x = 320000.0 - 50.0 * t
    y = np.full_like(t, 40.0)
    segs, st = split_and_resample_track(t, x, y, t0_epoch_s=0.0, gap_limit_s=0.5)
    assert len(segs) == 2
    assert st["gap_counts"]["0.5"] == 1
    assert st["gap_counts"]["0.3"] == 1
    assert st["gap_counts"]["1.0"] == 0
    # Ensure no frame sits inside the missing gap (2.0 < t < 2.8)
    all_t = np.concatenate([s["t_s"] for s in segs])
    assert not np.any((all_t > 2.01) & (all_t < 2.79))


# ---------------------------------------------------------------- Decision 6.5.2: Short tracks
def test_short_segments_left_unsmoothed_and_flagged() -> None:
    for n_pts in (3, 10, 20, SHORT_SEG_MAX_SAMPLES):
        t = np.arange(n_pts) * DT_S
        x = 320000.0 - 60.0 * t + np.sin(t * 5.0) * 2.0
        y = np.full_like(t, 18.0)
        segs, st = split_and_resample_track(t, x, y, t0_epoch_s=0.0)
        assert len(segs) == 1
        assert st["n_short_segments"] == 1
        assert bool(np.all(segs[0]["is_short_seg"]))
        np.testing.assert_allclose(segs[0]["y_smooth_m"], segs[0]["travel_m"], atol=1e-6)


# ---------------------------------------------------------------- Decision 6.5.4: Fast sEMA parity
def test_fast_sema_matches_original_to_1e9() -> None:
    rng = np.random.default_rng(123)
    for n in (31, 50, 200, 1000):
        y = np.cumsum(rng.normal(1.5, 0.4, size=n)) + rng.normal(0.0, 0.25, size=n)
        ref = orig_sema_smooth(y, T=1.0, dt=0.1)
        got = fast_sema_smooth(y, T=1.0, dt=0.1)
        np.testing.assert_allclose(got, ref, atol=1e-9, rtol=0.0)


# ---------------------------------------------------------------- Wrapper & congested rule
def test_scripts_wrapper_and_congested_window_rule() -> None:
    assert i24_stub.PASSENGER_CAR_CLASSES == (0, 1)
    with pytest.raises(NotImplementedError, match="Milestone 3"):
        i24_stub.extract_leader_follower_pairs(None)  # type: ignore[arg-type]

    # Pre-registered congested window picks longest contiguous run below 65 km/h
    grid = np.full((4, 300, 10), 100.0 / 3.6)  # 300 s at 5 s/step? No, dt=1 s -> 5 min
    grid[:, 60:240, :] = 40.0 / 3.6  # minutes 1, 2, 3 congested
    cw = select_congested_window(
        grid, dt_s=1.0, t_min_s=0.0,
        stretches=[{"xi_start": 0, "xi_end": 10}],
        speed_thresh_kmh=65.0, bin_s=60.0,
    )
    assert cw["t_start_s"] == 60.0
    assert cw["t_end_s"] == 240.0
    assert cw["duration_min"] == 3.0


def test_overlap_audit_detects_duplicate_tracks(tmp_path: Path) -> None:
    t = np.arange(0.0, 3.0, 0.04) + 1669723200.0
    rec = {
        "_id": {"$oid": "dup1"},
        "direction": -1,
        "coarse_vehicle_class": 0,
        "length": 15.0,
        "timestamp": t.tolist(),
        "x_position": (320000.0 - 30.0 * (t - t[0])).tolist(),
        "y_position": (30.0 * np.ones_like(t)).tolist(),
    }
    zp = _make_synthetic_zip(tmp_path, [rec, {**rec, "_id": {"$oid": "dup2"}}])
    out_dir = tmp_path / "cache_ov"
    manifest = process_zip_to_parquet(zp, date_str="2022-11-29", out_dir=out_dir, allow_in_repo=True)
    chunks = [out_dir / c["file"] for c in manifest["chunks"]]
    ov = audit_same_lane_overlaps(chunks, sample_stride_frames=10)
    assert ov["overlapping_pairs_bumper_to_bumper"] > 0
    assert ov["unique_tracks_involved_in_overlap"] == 2


def test_overlap_formula_uses_rear_vehicle_length(tmp_path: Path) -> None:
    import pyarrow as pa
    import pyarrow.parquet as pq

    # Case 1: rear vehicle is a 15 m semi, front vehicle is 4 m car, back-to-back dx = 10 m -> OVERLAP (10 < 15)
    # Case 2: rear vehicle is 4 m car, front vehicle is 15 m semi, back-to-back dx = 10 m -> NO overlap (10 >= 4)
    schema = pa.schema([
        ("frame_id", pa.int32()),
        ("lane_id", pa.int8()),
        ("track_id", pa.int32()),
        ("travel_m", pa.float32()),
        ("length_m", pa.float32()),
    ])
    tbl = pa.table({
        "frame_id": pa.array([0, 0, 10, 10], type=pa.int32()),
        "lane_id": pa.array([1, 1, 1, 1], type=pa.int8()),
        "track_id": pa.array([1, 2, 3, 4], type=pa.int32()),
        "travel_m": pa.array([100.0, 110.0, 100.0, 110.0], type=pa.float32()),
        "length_m": pa.array([15.0, 4.0, 4.0, 15.0], type=pa.float32()),
    }, schema=schema)
    cp = tmp_path / "ov_test.parquet"
    pq.write_table(tbl, cp)
    ov = audit_same_lane_overlaps([cp], sample_stride_frames=10)
    assert ov["adjacent_pairs_checked"] == 2
    assert ov["overlapping_pairs_bumper_to_bumper"] == 1
    assert ov["unique_tracks_involved_in_overlap"] == 2
