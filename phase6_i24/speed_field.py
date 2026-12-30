"""Edie's definition space-time speed fields and gap-aware stretch detection.

Uses **unsmoothed** resampled positions (``travel_m``) so short segments still
contribute (approved decision 6.5.3). Assigns each consecutive 0.1 s step within
a segment to a ``(lane, t, x)`` cell by its midpoint:

    v_cell = (sum of dx) / (sum of dt)

Unlike ``bin_trajectories_to_grid``, this module **never interpolates** empty
cells. It always returns an explicit boolean ``observed_mask`` so camera gaps
(such as Pole 25) remain ``NaN`` and are never filled with invented traffic.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import numpy as np
import pyarrow.parquet as pq

from phase6_i24.loader import DEFAULT_X_REF_FT, FT_TO_M, MAINLINE_LANES, MILES_TO_FT, travel_m_to_mile


@dataclass
class EdieSpeedField:
    """Space-time speed field for lanes 1..4 built via Edie's definition."""

    dt_s: float
    dx_m: float
    t_min_s: float
    x_min_m: float
    n_t: int
    n_x: int
    lanes: tuple[int, ...]
    # Shape: (len(lanes), n_t, n_x)
    speed_mps: np.ndarray      # NaN where observed_mask is False
    observed_mask: np.ndarray  # bool
    obs_count: np.ndarray      # int32 step count per cell
    negative_dx_steps: int = 0
    total_steps_used: int = 0
    outside_lane_steps: int = 0
    non_contiguous_steps_skipped: int = 0


def accumulate_edie_grid_from_arrays(
    track_id: np.ndarray,
    seg_id: np.ndarray,
    frame_id: np.ndarray,
    t_s: np.ndarray,
    travel_m: np.ndarray,
    lane_id: np.ndarray,
    dist_sum: np.ndarray,
    time_sum: np.ndarray,
    obs_count: np.ndarray,
    dt_s: float,
    dx_m: float,
    t_min_s: float,
    x_min_m: float,
    lanes: tuple[int, ...] = MAINLINE_LANES,
) -> tuple[int, int, int, int]:
    """Accumulate consecutive intra-segment steps into pre-allocated Edie buffers.

    Returns ``(total_steps_used, negative_dx_steps, outside_lane_steps, non_contig_skipped)``.
    Buffers have shape ``(len(lanes), n_t, n_x)``.
    """
    n = len(t_s)
    if n < 2:
        return 0, 0, 0, 0

    same_seg = (
        (track_id[1:] == track_id[:-1])
        & (seg_id[1:] == seg_id[:-1])
    )
    df_frame = frame_id[1:] - frame_id[:-1]
    contig = same_seg & (df_frame == 1)
    non_contig = int(np.sum(same_seg & (df_frame != 1)))

    if not np.any(contig):
        return 0, 0, 0, non_contig

    dt = (t_s[1:][contig] - t_s[:-1][contig]).astype(np.float64)
    dx = (travel_m[1:][contig] - travel_m[:-1][contig]).astype(np.float64)
    t_mid = 0.5 * (t_s[1:][contig].astype(np.float64) + t_s[:-1][contig].astype(np.float64))
    x_mid = 0.5 * (travel_m[1:][contig].astype(np.float64) + travel_m[:-1][contig].astype(np.float64))
    ln = lane_id[:-1][contig]

    neg_dx = int(np.sum(dx < 0.0))

    n_t = dist_sum.shape[1]
    n_x = dist_sum.shape[2]
    ti = np.floor((t_mid - t_min_s) / dt_s).astype(np.int64)
    xi = np.floor((x_mid - x_min_m) / dx_m).astype(np.int64)
    in_bounds = (ti >= 0) & (ti < n_t) & (xi >= 0) & (xi < n_x) & np.isfinite(dx) & np.isfinite(dt) & (dt > 0)

    lane_ok = np.isin(ln, lanes)
    outside_lane = int(np.sum(in_bounds & (~lane_ok)))

    used = 0
    for li, lane_val in enumerate(lanes):
        m = in_bounds & (ln == lane_val)
        if not np.any(m):
            continue
        flat = ti[m] * n_x + xi[m]
        np.add.at(dist_sum[li].ravel(), flat, dx[m])
        np.add.at(time_sum[li].ravel(), flat, dt[m])
        np.add.at(obs_count[li].ravel(), flat, 1)
        used += int(np.sum(m))

    return used, neg_dx, outside_lane, non_contig


def build_edie_fields_from_parquet(
    chunk_paths: Sequence[Path],
    grid_specs: Sequence[tuple[float, float]],
    t_min_s: float,
    t_max_s: float,
    x_min_m: float,
    x_max_m: float,
    lanes: tuple[int, ...] = MAINLINE_LANES,
) -> list[EdieSpeedField]:
    """Build multiple Edie speed grids in a single streaming pass over Parquet chunks.

    Each entry in ``grid_specs`` is ``(dt_s, dx_m)``. Uses ``float32`` backing
    buffers for fine grids (``dt_s <= 1.0``) to keep memory modest, and
    ``float64`` for coarser grids.
    """
    n_lanes = len(lanes)
    buffers = []
    for dt_s, dx_m in grid_specs:
        n_t = int(np.ceil((t_max_s - t_min_s) / dt_s))
        n_x = int(np.ceil((x_max_m - x_min_m) / dx_m))
        dtype = np.float64 if (n_lanes * n_t * n_x) <= 15_000_000 else np.float32
        dist_sum = np.zeros((n_lanes, n_t, n_x), dtype=dtype)
        time_sum = np.zeros((n_lanes, n_t, n_x), dtype=dtype)
        obs_count = np.zeros((n_lanes, n_t, n_x), dtype=np.int32)
        buffers.append([dt_s, dx_m, n_t, n_x, dist_sum, time_sum, obs_count, 0, 0, 0, 0])

    cols = ["track_id", "seg_id", "frame_id", "t_s", "travel_m", "lane_id"]
    for cp in chunk_paths:
        pf = pq.ParquetFile(cp)
        for rg_i in range(pf.num_row_groups):
            tbl = pf.read_row_group(rg_i, columns=cols)
            track_id = tbl["track_id"].to_numpy(zero_copy_only=False)
            seg_id = tbl["seg_id"].to_numpy(zero_copy_only=False)
            frame_id = tbl["frame_id"].to_numpy(zero_copy_only=False)
            t_s = tbl["t_s"].to_numpy(zero_copy_only=False)
            travel_m = tbl["travel_m"].to_numpy(zero_copy_only=False)
            lane_id = tbl["lane_id"].to_numpy(zero_copy_only=False)
            for b in buffers:
                used, neg_dx, out_ln, non_c = accumulate_edie_grid_from_arrays(
                    track_id=track_id,
                    seg_id=seg_id,
                    frame_id=frame_id,
                    t_s=t_s,
                    travel_m=travel_m,
                    lane_id=lane_id,
                    dist_sum=b[4],
                    time_sum=b[5],
                    obs_count=b[6],
                    dt_s=b[0],
                    dx_m=b[1],
                    t_min_s=t_min_s,
                    x_min_m=x_min_m,
                    lanes=lanes,
                )
                b[7] += used
                b[8] += neg_dx
                b[9] += out_ln
                b[10] += non_c

    fields: list[EdieSpeedField] = []
    for dt_s, dx_m, n_t, n_x, dist_sum, time_sum, obs_count, used, neg_dx, out_ln, non_c in buffers:
        obs_mask = time_sum > 0.0
        speed_mps = np.full((n_lanes, n_t, n_x), np.nan, dtype=np.float32)
        speed_mps[obs_mask] = (dist_sum[obs_mask] / time_sum[obs_mask]).astype(np.float32)
        fields.append(
            EdieSpeedField(
                dt_s=dt_s,
                dx_m=dx_m,
                t_min_s=t_min_s,
                x_min_m=x_min_m,
                n_t=n_t,
                n_x=n_x,
                lanes=lanes,
                speed_mps=speed_mps,
                observed_mask=obs_mask,
                obs_count=obs_count,
                negative_dx_steps=neg_dx,
                total_steps_used=used,
                outside_lane_steps=out_ln,
                non_contiguous_steps_skipped=non_c,
            )
        )
    return fields


def build_edie_grid_from_arrays(
    track_id: np.ndarray,
    seg_id: np.ndarray,
    frame_id: np.ndarray,
    t_s: np.ndarray,
    travel_m: np.ndarray,
    lane_id: np.ndarray,
    dt_s: float,
    dx_m: float,
    t_min_s: float,
    t_max_s: float,
    x_min_m: float,
    x_max_m: float,
    lanes: tuple[int, ...] = MAINLINE_LANES,
) -> EdieSpeedField:
    """In-memory helper for unit tests and small DataFrames."""
    n_lanes = len(lanes)
    n_t = int(np.ceil((t_max_s - t_min_s) / dt_s))
    n_x = int(np.ceil((x_max_m - x_min_m) / dx_m))
    dist_sum = np.zeros((n_lanes, n_t, n_x), dtype=np.float64)
    time_sum = np.zeros((n_lanes, n_t, n_x), dtype=np.float64)
    obs_count = np.zeros((n_lanes, n_t, n_x), dtype=np.int32)
    used, neg_dx, out_ln, non_c = accumulate_edie_grid_from_arrays(
        track_id, seg_id, frame_id, t_s, travel_m, lane_id,
        dist_sum, time_sum, obs_count,
        dt_s=dt_s, dx_m=dx_m, t_min_s=t_min_s, x_min_m=x_min_m, lanes=lanes,
    )
    obs_mask = time_sum > 0.0
    speed_mps = np.full((n_lanes, n_t, n_x), np.nan, dtype=np.float64)
    speed_mps[obs_mask] = dist_sum[obs_mask] / time_sum[obs_mask]
    return EdieSpeedField(
        dt_s=dt_s, dx_m=dx_m, t_min_s=t_min_s, x_min_m=x_min_m,
        n_t=n_t, n_x=n_x, lanes=lanes,
        speed_mps=speed_mps, observed_mask=obs_mask, obs_count=obs_count,
        negative_dx_steps=neg_dx, total_steps_used=used,
        outside_lane_steps=out_ln, non_contiguous_steps_skipped=non_c,
    )


def find_well_covered_stretches(
    observed_mask_2d_or_3d: np.ndarray,
    dx_m: float,
    x_min_m: float,
    x_ref_ft: float = DEFAULT_X_REF_FT,
    min_spatial_cov: float = 0.25,
    min_length_m: float = 500.0,
) -> list[dict]:
    """Identify contiguous road stretches without major camera gaps (e.g. Pole 25).

    For a 3D mask ``(n_lanes, n_t, n_x)``, coverage at each x bin is computed
    across all lanes and time steps so stretch boundaries align cleanly across
    lanes. Any x bin with coverage below ``min_spatial_cov`` splits the stretch.
    """
    m = np.asarray(observed_mask_2d_or_3d, dtype=bool)
    if m.ndim == 3:
        cov_x = m.mean(axis=(0, 1))
    elif m.ndim == 2:
        cov_x = m.mean(axis=0)
    else:
        raise ValueError(f"Expected 2D or 3D mask, got {m.shape}")

    good = cov_x >= min_spatial_cov
    stretches: list[dict] = []
    i = 0
    n_x = len(good)
    while i < n_x:
        if not good[i]:
            i += 1
            continue
        j = i
        while j < n_x and good[j]:
            j += 1
        length_m = (j - i) * dx_m
        if length_m >= min_length_m:
            x0_m = x_min_m + i * dx_m
            x1_m = x_min_m + j * dx_m
            # For WB, larger travel_m corresponds to SMALLER mile marker.
            mile_east = float(travel_m_to_mile(x0_m, x_ref_ft=x_ref_ft))
            mile_west = float(travel_m_to_mile(x1_m, x_ref_ft=x_ref_ft))
            stretches.append(
                {
                    "xi_start": int(i),
                    "xi_end": int(j),
                    "x_start_m": round(x0_m, 1),
                    "x_end_m": round(x1_m, 1),
                    "length_m": round(length_m, 1),
                    "mile_range_west_to_east": [round(mile_west, 3), round(mile_east, 3)],
                    "mean_cell_coverage": round(float(np.mean(cov_x[i:j])), 4),
                    "min_cell_coverage": round(float(np.min(cov_x[i:j])), 4),
                }
            )
        i = j
    return stretches


def select_congested_window(
    speed_mps_3d: np.ndarray,
    dt_s: float,
    t_min_s: float,
    stretches: list[dict],
    speed_thresh_kmh: float = 65.0,
    bin_s: float = 60.0,
) -> dict:
    """Pre-registered rule to select the congested window WITHOUT using wave speed.

    Rule: divide the morning into 1-minute bins across all lanes on the
    well-covered road stretches. A minute is congested if its median observed
    cell speed is below ``speed_thresh_kmh`` (default 65 km/h; I-24 free flow
    is ~100-110 km/h). Select the longest contiguous span of congested minutes.
    """
    n_lanes, n_t, _ = speed_mps_3d.shape
    x_cols = np.concatenate([np.arange(s["xi_start"], s["xi_end"]) for s in stretches]) if stretches else np.arange(speed_mps_3d.shape[2])
    steps_per_bin = max(1, int(round(bin_s / dt_s)))
    n_bins = n_t // steps_per_bin

    medians_kmh = []
    congested = []
    for b in range(n_bins):
        t0 = b * steps_per_bin
        t1 = t0 + steps_per_bin
        sl = speed_mps_3d[:, t0:t1, :][:, :, x_cols]
        finite = sl[np.isfinite(sl)]
        if finite.size == 0:
            med = float("nan")
            is_cong = False
        else:
            med = float(np.median(finite) * 3.6)
            is_cong = med < speed_thresh_kmh
        medians_kmh.append(med)
        congested.append(is_cong)

    # Longest contiguous True run
    best_len = 0
    best_start = 0
    cur = 0
    cur_start = 0
    for idx, flag in enumerate(congested):
        if flag:
            if cur == 0:
                cur_start = idx
            cur += 1
            if cur > best_len:
                best_len = cur
                best_start = cur_start
        else:
            cur = 0

    ti_start = best_start * steps_per_bin
    ti_end = (best_start + best_len) * steps_per_bin
    return {
        "rule": (
            f"1-minute bins across lanes 1-4 on well-covered stretches; "
            f"congested if median observed cell speed < {speed_thresh_kmh:.1f} km/h; "
            "pick the longest contiguous span of congested minutes (never inspects wave speed)."
        ),
        "speed_threshold_kmh": speed_thresh_kmh,
        "bin_s": bin_s,
        "ti_start": int(ti_start),
        "ti_end": int(ti_end),
        "t_start_s": float(t_min_s + ti_start * dt_s),
        "t_end_s": float(t_min_s + ti_end * dt_s),
        "duration_min": round(float(best_len * bin_s / 60.0), 2),
        "minute_medians_kmh": [None if not np.isfinite(v) else round(v, 2) for v in medians_kmh],
    }
