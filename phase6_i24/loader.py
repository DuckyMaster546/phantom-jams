"""Streaming loader for I-24 MOTION v1.x trajectories (westbound only).

Streams JSON trajectory records directly from a ``.zip`` archive using
``zipfile`` + ``ijson`` (never extracts the full JSON to disk or loads it into
memory). Filters to westbound traffic (``direction == -1``), converts imperial
units (feet) to SI (meters) once, assigns WB lanes 1-4 using half-open bounds,
converts timestamps with ``America/Chicago``, creates a travel-distance
coordinate that increases in the driving direction, splits tracks at timestamp
gaps exceeding ``gap_limit_s`` (default 0.5 s), resamples onto a shared 10 Hz
grid (``DT_S = 0.1``), smooths segments longer than 30 samples with a
vectorized equivalent of ``phase5_trajectories.loader.sema_smooth``, computes
speed and acceleration with ``phase5_trajectories.loader.central_derivatives``,
and writes a compact zstd-compressed, time-chunked Parquet cache outside the
repository.

Short segments (<= 30 samples) are left unsmoothed and flagged via
``is_short_seg = True`` instead of being dropped, because
``phase5_trajectories.loader.sema_smooth`` fails when ``n <= D = 30``.

Usage
-----
    I24_DATA_DIR=/path/to/i24_data \\
        python -m phase6_i24.loader --date 2022-11-29
"""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from datetime import datetime
import json
import os
from pathlib import Path
import resource
import sys
import time
from typing import Any, Iterator
import zipfile
from zoneinfo import ZoneInfo

import ijson
import numpy as np
import pandas as pd
import pyarrow as pa
import pyarrow.parquet as pq

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase5_trajectories.loader import (
    DT_S,
    FT_TO_M,
    SMOOTHING_T_S,
    central_derivatives,
)

# ---------------------------------------------------------------- constants
MILES_TO_FT = 5280.0
MILES_TO_M = MILES_TO_FT * FT_TO_M  # 1609.344 m
DEFAULT_X_REF_FT = 63.0 * MILES_TO_FT  # East edge reference for WB travel_m >= 0
WB_DIRECTION = -1
EB_DIRECTION = 1
MAINLINE_LANES = (1, 2, 3, 4)

# Half-open lane boundaries (lo <= y_ft < hi) for westbound traffic (positive y).
# Eastbound ranges are undocumented in v1.x, so Milestone 1 is westbound only.
WB_LANE_BOUNDS_FT: dict[int, tuple[float, float]] = {
    1: (12.0, 24.0),  # HOV, leftmost
    2: (24.0, 36.0),
    3: (36.0, 48.0),
    4: (48.0, 60.0),
}

# I-24 MOTION coarse_vehicle_class (DIFFERS from NGSIM where class 2 = auto!).
VEHICLE_CLASSES: dict[int, str] = {
    0: "sedan",
    1: "midsize",
    2: "van",
    3: "pickup",
    4: "semi",
    5: "truck",
}
PASSENGER_CAR_CLASSES = (0, 1)  # sedan + midsize; class 2 is van!

LOCAL_TZ = ZoneInfo("America/Chicago")
DEFAULT_GAP_LIMIT_S = 0.5
GAP_DIAGNOSTIC_THRESHOLDS_S = (0.3, 0.5, 1.0)
SHORT_SEG_MAX_SAMPLES = 30  # sema_smooth window half-width D = ceil(3 * T / dt) = 30
CHUNK_SECONDS = 900.0  # 15-minute Parquet chunks
FLUSH_ROWS = 250_000

# Audit thresholds for physically implausible kinematics (flagged, not dropped).
IMPOSSIBLE_V_MIN_MPS = -2.0   # backward speed beyond small jitter
IMPOSSIBLE_V_MAX_MPS = 55.0   # ~198 km/h / 123 mph
IMPOSSIBLE_A_ABS_MPS2 = 10.0  # > ~1 g longitudinal accel/decel
HARD_A_ABS_MPS2 = 6.0         # secondary diagnostic threshold

KNOWN_DAY_ZIPS: dict[str, str] = {
    "2022-11-29": "63858a2cfb3ff533c12df166__post9.zip",
}

PARQUET_SCHEMA = pa.schema(
    [
        pa.field("period", pa.int8()),
        pa.field("track_id", pa.int32()),
        pa.field("seg_id", pa.int16()),
        pa.field("frame_id", pa.int32()),
        pa.field("t_s", pa.float32()),
        pa.field("lane_id", pa.int8()),
        pa.field("travel_m", pa.float32()),
        pa.field("y_smooth_m", pa.float32()),
        pa.field("lat_y_m", pa.float32()),
        pa.field("v_raw_mps", pa.float32()),
        pa.field("v_smooth_mps", pa.float32()),
        pa.field("a_raw_mps2", pa.float32()),
        pa.field("a_smooth_mps2", pa.float32()),
        pa.field("length_m", pa.float32()),
        pa.field("coarse_class", pa.int8()),
        pa.field("is_short_seg", pa.bool_()),
    ]
)


# ---------------------------------------------------------------- units & coordinates
def ft_to_m(x):
    """Convert feet to meters (single canonical conversion factor 0.3048)."""
    return np.asarray(x, dtype=float) * FT_TO_M if not np.isscalar(x) else float(x) * FT_TO_M


def x_ft_to_mile(x_ft):
    """Convert I-24 longitudinal x coordinate (ft) to mile marker (Mile 60 = 316,800 ft)."""
    return np.asarray(x_ft, dtype=float) / MILES_TO_FT if not np.isscalar(x_ft) else float(x_ft) / MILES_TO_FT


def x_ft_to_travel_m(x_ft, x_ref_ft: float = DEFAULT_X_REF_FT):
    """Convert WB longitudinal x (ft, decreasing in travel dir) to travel distance (m, increasing)."""
    if np.isscalar(x_ft):
        return (x_ref_ft - float(x_ft)) * FT_TO_M
    return (x_ref_ft - np.asarray(x_ft, dtype=float)) * FT_TO_M


def travel_m_to_mile(travel_m, x_ref_ft: float = DEFAULT_X_REF_FT):
    """Inverse of ``x_ft_to_travel_m`` expressed in mile markers."""
    if np.isscalar(travel_m):
        return (x_ref_ft - float(travel_m) / FT_TO_M) / MILES_TO_FT
    return (x_ref_ft - np.asarray(travel_m, dtype=float) / FT_TO_M) / MILES_TO_FT


def assign_wb_lane(y_ft: np.ndarray) -> np.ndarray:
    """Assign WB lanes 1-4 using half-open ranges ``lo <= y < hi``; else 0."""
    y = np.asarray(y_ft, dtype=float)
    lane = np.zeros(y.shape, dtype=np.int8)
    for lid, (lo, hi) in WB_LANE_BOUNDS_FT.items():
        lane[(y >= lo) & (y < hi)] = lid
    return lane


def local_day_start_epoch(date_str: str) -> float:
    """Unix epoch seconds for 00:00:00 on ``date_str`` in ``America/Chicago``."""
    dt = datetime.strptime(date_str, "%Y-%m-%d").replace(tzinfo=LOCAL_TZ)
    return float(dt.timestamp())


def epoch_to_local_datetime(epoch_s: float) -> datetime:
    """Convert Unix seconds to timezone-aware ``America/Chicago`` datetime."""
    return datetime.fromtimestamp(float(epoch_s), tz=LOCAL_TZ)


def format_local_time(epoch_s: float, fmt: str = "%Y-%m-%d %H:%M:%S %Z") -> str:
    """Format Unix seconds as a local Nashville timestamp string."""
    return epoch_to_local_datetime(epoch_s).strftime(fmt)


# ---------------------------------------------------------------- smoothing
def _sema_kernel(T: float = SMOOTHING_T_S, dt: float = DT_S) -> tuple[np.ndarray, int]:
    delta = T / dt
    D = int(np.ceil(3.0 * delta))
    k = np.arange(-D, D + 1)
    w = np.exp(-np.abs(k) / delta)
    w /= w.sum()
    return w, D


_DEFAULT_KERNEL, _DEFAULT_D = _sema_kernel(SMOOTHING_T_S, DT_S)


def fast_sema_smooth(
    y: np.ndarray,
    T: float = SMOOTHING_T_S,
    dt: float = DT_S,
) -> np.ndarray:
    """Vectorized odd-reflection sEMA matching ``phase5_trajectories.loader.sema_smooth``.

    For arrays with ``len(y) <= D`` (where ``D = ceil(3 * T / dt) = 30`` at
    default settings), the original ``sema_smooth`` fails due to negative-slice
    wrap-around. Here such short segments are returned unsmoothed (copied) so
    callers can flag them with ``is_short_seg = True`` without dropping data.
    """
    y = np.asarray(y, dtype=float)
    n = len(y)
    if T == SMOOTHING_T_S and dt == DT_S:
        w, D = _DEFAULT_KERNEL, _DEFAULT_D
    else:
        w, D = _sema_kernel(T, dt)
    if n <= D:
        return y.copy()
    left = 2.0 * y[0] - y[D:0:-1]
    right = 2.0 * y[-1] - y[-2 : -D - 2 : -1]
    padded = np.concatenate([left, y, right])
    return np.convolve(padded, w, mode="valid")


# ---------------------------------------------------------------- streaming
def _find_json_member(zf: zipfile.ZipFile) -> str:
    members = [m for m in zf.namelist() if m.endswith(".json") and not m.startswith("__MACOSX")]
    if not members:
        raise ValueError(f"No JSON member found inside zip: {zf.filename}")
    return members[0]


def stream_i24_zip(
    zip_path: Path,
    limit: int | None = None,
) -> Iterator[dict[str, Any]]:
    """Stream trajectory JSON objects directly from a zip file using ``ijson``."""
    with zipfile.ZipFile(zip_path, "r") as zf:
        member = _find_json_member(zf)
        with zf.open(member, "r") as fh:
            for idx, obj in enumerate(ijson.items(fh, "item", use_float=True)):
                if limit is not None and idx >= limit:
                    break
                yield obj


def _extract_oid(record: dict[str, Any]) -> str:
    rid = record.get("_id")
    if isinstance(rid, dict):
        return str(rid.get("$oid", ""))
    return str(rid) if rid is not None else ""


# ---------------------------------------------------------------- track processing
def split_and_resample_track(
    timestamps: np.ndarray,
    x_ft: np.ndarray,
    y_ft: np.ndarray,
    t0_epoch_s: float,
    x_ref_ft: float = DEFAULT_X_REF_FT,
    gap_limit_s: float = DEFAULT_GAP_LIMIT_S,
    dt_s: float = DT_S,
    smoothing_T_s: float = SMOOTHING_T_S,
    short_seg_max: int = SHORT_SEG_MAX_SAMPLES,
) -> tuple[list[dict[str, np.ndarray]], dict[str, Any]]:
    """Split a raw WB trajectory at gaps > ``gap_limit_s`` and resample to 10 Hz.

    Returns ``(segments, track_stats)``. No interpolation is ever performed
    across gaps exceeding ``gap_limit_s``. Each segment keeps unsmoothed
    ``travel_m`` (used for Edie speed grids) alongside ``y_smooth_m`` and
    central-difference derivatives.
    """
    t = np.asarray(timestamps, dtype=np.float64)
    x = np.asarray(x_ft, dtype=np.float64)
    y = np.asarray(y_ft, dtype=np.float64)
    stats: dict[str, Any] = {
        "n_raw_pts": int(len(t)),
        "non_finite_dropped": 0,
        "was_unsorted": False,
        "dup_timestamps_dropped": 0,
        "gap_counts": {str(th): 0 for th in GAP_DIAGNOSTIC_THRESHOLDS_S},
        "n_segments": 0,
        "n_short_segments": 0,
    }
    if len(t) == 0 or len(t) != len(x) or len(t) != len(y):
        stats["length_mismatch"] = len(t) != len(x) or len(t) != len(y)
        return [], stats

    finite = np.isfinite(t) & np.isfinite(x) & np.isfinite(y)
    if not np.all(finite):
        stats["non_finite_dropped"] = int(np.sum(~finite))
        t, x, y = t[finite], x[finite], y[finite]
    if len(t) == 0:
        return [], stats

    if len(t) >= 2:
        dt_raw = np.diff(t)
        if np.any(dt_raw < 0):
            stats["was_unsorted"] = True
            order = np.argsort(t, kind="mergesort")
            t, x, y = t[order], x[order], y[order]
            dt_raw = np.diff(t)
        if np.any(dt_raw == 0):
            keep = np.concatenate(([True], dt_raw > 0))
            stats["dup_timestamps_dropped"] = int(np.sum(~keep))
            t, x, y = t[keep], x[keep], y[keep]
            dt_raw = np.diff(t)
        for th in GAP_DIAGNOSTIC_THRESHOLDS_S:
            stats["gap_counts"][str(th)] = int(np.sum(dt_raw > th))
        split_idx = np.flatnonzero(dt_raw > gap_limit_s) + 1
    else:
        split_idx = np.empty(0, dtype=int)

    starts = np.concatenate(([0], split_idx))
    ends = np.concatenate((split_idx, [len(t)]))

    segments: list[dict[str, np.ndarray]] = []
    for s_i, (a, b) in enumerate(zip(starts, ends)):
        ts = t[a:b] - t0_epoch_s
        xs = x[a:b]
        ys = y[a:b]
        if len(ts) < 2:
            # Cannot define a segment on the 10 Hz grid from a single instant
            # unless it sits right on a grid tick; keep if exact, else skip.
            f_single = int(round(ts[0] / dt_s))
            if abs(ts[0] - f_single * dt_s) > 0.05 * dt_s:
                continue
            frames = np.array([f_single], dtype=np.int32)
            t_grid = frames.astype(np.float64) * dt_s
            x_grid = np.array([xs[0]], dtype=np.float64)
            y_grid = np.array([ys[0]], dtype=np.float64)
        else:
            f0 = int(np.ceil(ts[0] / dt_s - 1e-9))
            f1 = int(np.floor(ts[-1] / dt_s + 1e-9))
            if f1 < f0:
                continue
            frames = np.arange(f0, f1 + 1, dtype=np.int32)
            t_grid = frames.astype(np.float64) * dt_s
            x_grid = np.interp(t_grid, ts, xs)
            y_grid = np.interp(t_grid, ts, ys)

        n = len(frames)
        # Convert ft -> m ONCE here.
        travel_m = x_ft_to_travel_m(x_grid, x_ref_ft=x_ref_ft)
        lat_y_m = y_grid * FT_TO_M
        lane_id = assign_wb_lane(y_grid)

        is_short = n <= short_seg_max
        if is_short:
            y_smooth_m = travel_m.copy()
            stats["n_short_segments"] += 1
        else:
            y_smooth_m = fast_sema_smooth(travel_m, T=smoothing_T_s, dt=dt_s)

        v_raw, a_raw = central_derivatives(travel_m, dt=dt_s)
        v_sm, a_sm = central_derivatives(y_smooth_m, dt=dt_s)

        segments.append(
            {
                "seg_id": np.full(n, s_i, dtype=np.int16),
                "frame_id": frames,
                "t_s": t_grid.astype(np.float32),
                "lane_id": lane_id,
                "travel_m": travel_m.astype(np.float32),
                "y_smooth_m": y_smooth_m.astype(np.float32),
                "lat_y_m": lat_y_m.astype(np.float32),
                "v_raw_mps": v_raw.astype(np.float32),
                "v_smooth_mps": v_sm.astype(np.float32),
                "a_raw_mps2": a_raw.astype(np.float32),
                "a_smooth_mps2": a_sm.astype(np.float32),
                "is_short_seg": np.full(n, is_short, dtype=bool),
            }
        )

    stats["n_segments"] = len(segments)
    return segments, stats


# ---------------------------------------------------------------- full-day writer
def _peak_rss_mb() -> float:
    rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    # macOS reports ru_maxrss in bytes; Linux reports kilobytes.
    if sys.platform == "darwin":
        return rss / (1024.0 * 1024.0)
    return rss / 1024.0


def _ensure_not_in_repo(out_dir: Path, allow_in_repo: bool = False) -> None:
    if allow_in_repo:
        return
    try:
        out_dir.resolve().relative_to(REPO_ROOT.resolve())
    except ValueError:
        return
    raise ValueError(
        f"Refusing to write I-24 Parquet cache inside git repo: {out_dir}. "
        "Set I24_DATA_DIR outside the repository."
    )


class _ChunkWriterPool:
    """Bounded-memory writer routing rows into 15-minute zstd Parquet files."""

    def __init__(self, out_dir: Path, chunk_seconds: float = CHUNK_SECONDS, flush_rows: int = FLUSH_ROWS):
        self.out_dir = out_dir
        self.chunk_seconds = chunk_seconds
        self.flush_rows = flush_rows
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self._buffers: dict[int, dict[str, list[np.ndarray]]] = defaultdict(lambda: defaultdict(list))
        self._buf_rows: dict[int, int] = defaultdict(int)
        self._writers: dict[int, pq.ParquetWriter] = {}
        self.chunk_row_counts: dict[int, int] = defaultdict(int)

    def _chunk_path(self, chunk_id: int) -> Path:
        return self.out_dir / f"chunk_{chunk_id:02d}.parquet"

    def add_segment(
        self,
        seg: dict[str, np.ndarray],
        track_id: int,
        length_m: float,
        coarse_class: int,
        period: int = 1,
    ) -> None:
        t_s = seg["t_s"]
        n = len(t_s)
        if n == 0:
            return
        c_ids = np.floor(t_s.astype(np.float64) / self.chunk_seconds).astype(np.int64)
        uniq = np.unique(c_ids)
        for cid in uniq:
            mask = c_ids == cid
            m = int(np.sum(mask))
            buf = self._buffers[int(cid)]
            buf["period"].append(np.full(m, period, dtype=np.int8))
            buf["track_id"].append(np.full(m, track_id, dtype=np.int32))
            buf["seg_id"].append(seg["seg_id"][mask])
            buf["frame_id"].append(seg["frame_id"][mask])
            buf["t_s"].append(t_s[mask])
            buf["lane_id"].append(seg["lane_id"][mask])
            buf["travel_m"].append(seg["travel_m"][mask])
            buf["y_smooth_m"].append(seg["y_smooth_m"][mask])
            buf["lat_y_m"].append(seg["lat_y_m"][mask])
            buf["v_raw_mps"].append(seg["v_raw_mps"][mask])
            buf["v_smooth_mps"].append(seg["v_smooth_mps"][mask])
            buf["a_raw_mps2"].append(seg["a_raw_mps2"][mask])
            buf["a_smooth_mps2"].append(seg["a_smooth_mps2"][mask])
            buf["length_m"].append(np.full(m, length_m, dtype=np.float32))
            buf["coarse_class"].append(np.full(m, coarse_class, dtype=np.int8))
            buf["is_short_seg"].append(seg["is_short_seg"][mask])
            self._buf_rows[int(cid)] += m
            if self._buf_rows[int(cid)] >= self.flush_rows:
                self._flush(int(cid))

    def _flush(self, chunk_id: int) -> None:
        nrows = self._buf_rows.get(chunk_id, 0)
        if nrows == 0:
            return
        buf = self._buffers[chunk_id]
        arrays = [pa.array(np.concatenate(buf[field.name]), type=field.type) for field in PARQUET_SCHEMA]
        table = pa.Table.from_arrays(arrays, schema=PARQUET_SCHEMA)
        if chunk_id not in self._writers:
            self._writers[chunk_id] = pq.ParquetWriter(
                self._chunk_path(chunk_id),
                PARQUET_SCHEMA,
                compression="zstd",
                compression_level=6,
                use_dictionary=True,
            )
        self._writers[chunk_id].write_table(table)
        self.chunk_row_counts[chunk_id] += nrows
        buf.clear()
        self._buf_rows[chunk_id] = 0

    def close(self) -> list[dict[str, Any]]:
        for cid in sorted(list(self._buffers.keys())):
            self._flush(cid)
        for writer in self._writers.values():
            writer.close()
        out = []
        for cid in sorted(self.chunk_row_counts.keys()):
            p = self._chunk_path(cid)
            out.append(
                {
                    "chunk_id": int(cid),
                    "file": p.name,
                    "rows": int(self.chunk_row_counts[cid]),
                    "bytes": int(p.stat().st_size) if p.exists() else 0,
                    "t_start_s": float(cid * self.chunk_seconds),
                    "t_end_s": float((cid + 1) * self.chunk_seconds),
                }
            )
        return out


def process_zip_to_parquet(
    zip_path: Path,
    date_str: str,
    out_dir: Path,
    limit: int | None = None,
    gap_limit_s: float = DEFAULT_GAP_LIMIT_S,
    x_ref_ft: float = DEFAULT_X_REF_FT,
    chunk_seconds: float = CHUNK_SECONDS,
    allow_in_repo: bool = False,
    progress_every: int = 20_000,
) -> dict[str, Any]:
    """Stream an I-24 zip, filter WB, resample/smooth, and write Parquet chunks + manifest."""
    _ensure_not_in_repo(out_dir, allow_in_repo=allow_in_repo)
    # Remove stale chunk files if re-running into the same cache directory.
    if out_dir.exists():
        for old in out_dir.glob("chunk_*.parquet"):
            old.unlink()

    t_wall_start = time.perf_counter()
    # Anchor t_s = 0 at 00:00:00 local time on date_str? Better: anchor at
    # local 06:00:00 (or first WB timestamp floored to whole second) so t_s stays
    # small and chunk_00 starts cleanly at the beginning of the morning.
    # Use local 06:00:00 America/Chicago for the given date if data starts >= 05:55.
    day_00_epoch = local_day_start_epoch(date_str)
    t0_epoch_s = day_00_epoch + 6.0 * 3600.0  # 06:00:00 America/Chicago (DST-aware!)
    # Check first record? Actually let's check dynamically and keep negative frames safe.

    pool = _ChunkWriterPool(out_dir, chunk_seconds=chunk_seconds)

    # Audit counters
    total_records = 0
    direction_counts: Counter[int] = Counter()
    wb_tracks = 0
    wb_tracks_dropped_empty = 0
    wb_tracks_dropped_mismatch = 0
    wb_tracks_dropped_no_grid_pts = 0
    wb_raw_pts = 0
    wb_non_finite_dropped = 0
    wb_dup_ts_dropped = 0
    wb_unsorted_tracks = 0
    wb_gap_counts = {str(th): 0 for th in GAP_DIAGNOSTIC_THRESHOLDS_S}
    wb_total_segs = 0
    wb_short_segs = 0
    wb_tracks_split = 0
    wb_tracks_with_short_seg = 0
    wb_tracks_lt_10s = 0
    wb_class_tracks: Counter[int] = Counter()
    wb_class_rows: Counter[int] = Counter()
    wb_lane_rows: Counter[int] = Counter()
    wb_outside_lane_rows = 0
    wb_rows_written = 0
    wb_short_seg_rows = 0

    wb_track_durations: list[float] = []
    wb_track_lengths_m: list[float] = []
    wb_seg_durations: list[float] = []

    seen_oids: set[str] = set()
    dup_oids = 0
    seen_sigs: set[tuple[float, float, float, float]] = set()
    dup_sigs = 0

    # Kinematic anomaly counts (flagged, NOT dropped)
    kin_v_raw_lt_neg2 = 0
    kin_v_raw_gt_55 = 0
    kin_a_raw_gt_10 = 0
    kin_v_sm_lt_neg2 = 0
    kin_v_sm_gt_55 = 0
    kin_a_sm_gt_10 = 0
    kin_a_sm_gt_6 = 0
    kin_valid_v_raw = 0
    kin_valid_a_raw = 0
    kin_valid_v_sm = 0
    kin_valid_a_sm = 0

    raw_x_min_ft = float("inf")
    raw_x_max_ft = float("-inf")
    raw_y_min_ft = float("inf")
    raw_y_max_ft = float("-inf")
    raw_t_min_s = float("inf")
    raw_t_max_s = float("-inf")
    wb_t_min_epoch = float("inf")
    wb_t_max_epoch = float("-inf")

    for rec in stream_i24_zip(zip_path, limit=limit):
        total_records += 1
        direction = int(rec.get("direction", 0))
        direction_counts[direction] += 1
        if direction != WB_DIRECTION:
            if progress_every and total_records % progress_every == 0:
                print(
                    f"[i24_loader] streamed {total_records:,} recs | wb={wb_tracks:,} | "
                    f"rows={wb_rows_written:,} | rss={_peak_rss_mb():.0f} MB",
                    flush=True,
                )
            continue

        oid = _extract_oid(rec)
        if oid:
            if oid in seen_oids:
                dup_oids += 1
            else:
                seen_oids.add(oid)

        ts_raw = rec.get("timestamp") or []
        xs_raw = rec.get("x_position") or []
        ys_raw = rec.get("y_position") or []
        if not ts_raw:
            wb_tracks_dropped_empty += 1
            continue
        if len(ts_raw) != len(xs_raw) or len(ts_raw) != len(ys_raw):
            wb_tracks_dropped_mismatch += 1
            continue

        sig = (
            round(float(ts_raw[0]), 2),
            round(float(ts_raw[-1]), 2),
            round(float(xs_raw[0]), 1),
            round(float(xs_raw[-1]), 1),
        )
        if sig in seen_sigs:
            dup_sigs += 1
        else:
            seen_sigs.add(sig)

        t_arr = np.asarray(ts_raw, dtype=np.float64)
        x_arr = np.asarray(xs_raw, dtype=np.float64)
        y_arr = np.asarray(ys_raw, dtype=np.float64)

        raw_x_min_ft = min(raw_x_min_ft, float(np.nanmin(x_arr)))
        raw_x_max_ft = max(raw_x_max_ft, float(np.nanmax(x_arr)))
        raw_y_min_ft = min(raw_y_min_ft, float(np.nanmin(y_arr)))
        raw_y_max_ft = max(raw_y_max_ft, float(np.nanmax(y_arr)))
        t_lo = float(np.nanmin(t_arr))
        t_hi = float(np.nanmax(t_arr))
        raw_t_min_s = min(raw_t_min_s, t_lo)
        raw_t_max_s = max(raw_t_max_s, t_hi)

        segments, st = split_and_resample_track(
            t_arr,
            x_arr,
            y_arr,
            t0_epoch_s=t0_epoch_s,
            x_ref_ft=x_ref_ft,
            gap_limit_s=gap_limit_s,
            dt_s=DT_S,
            smoothing_T_s=SMOOTHING_T_S,
            short_seg_max=SHORT_SEG_MAX_SAMPLES,
        )
        wb_raw_pts += st["n_raw_pts"]
        wb_non_finite_dropped += st["non_finite_dropped"]
        wb_dup_ts_dropped += st["dup_timestamps_dropped"]
        if st["was_unsorted"]:
            wb_unsorted_tracks += 1
        for k, v in st["gap_counts"].items():
            wb_gap_counts[k] += v

        if not segments:
            wb_tracks_dropped_no_grid_pts += 1
            continue

        track_id = wb_tracks
        wb_tracks += 1
        cls_val = int(rec.get("coarse_vehicle_class", -1))
        wb_class_tracks[cls_val] += 1
        length_ft = rec.get("length")
        length_m = float(length_ft) * FT_TO_M if length_ft is not None else float("nan")

        wb_total_segs += st["n_segments"]
        wb_short_segs += st["n_short_segments"]
        if st["n_segments"] > 1:
            wb_tracks_split += 1
        if st["n_short_segments"] > 0:
            wb_tracks_with_short_seg += 1

        wb_t_min_epoch = min(wb_t_min_epoch, t_lo)
        wb_t_max_epoch = max(wb_t_max_epoch, t_hi)

        track_dur_s = float(t_hi - t_lo)
        wb_track_durations.append(track_dur_s)
        if track_dur_s < 10.0:
            wb_tracks_lt_10s += 1
        wb_track_lengths_m.append(float(abs(x_arr[-1] - x_arr[0]) * FT_TO_M))

        for seg in segments:
            n_seg = len(seg["t_s"])
            if n_seg >= 2:
                wb_seg_durations.append(float(seg["t_s"][-1] - seg["t_s"][0]))
            else:
                wb_seg_durations.append(0.0)
            wb_rows_written += n_seg
            wb_class_rows[cls_val] += n_seg
            if bool(seg["is_short_seg"][0]):
                wb_short_seg_rows += n_seg

            lanes = seg["lane_id"]
            for lid in (0, 1, 2, 3, 4):
                c = int(np.sum(lanes == lid))
                if c:
                    wb_lane_rows[lid] += c
                    if lid == 0:
                        wb_outside_lane_rows += c

            vr = seg["v_raw_mps"]
            mr = np.isfinite(vr)
            kin_valid_v_raw += int(np.sum(mr))
            kin_v_raw_lt_neg2 += int(np.sum(vr[mr] < IMPOSSIBLE_V_MIN_MPS))
            kin_v_raw_gt_55 += int(np.sum(vr[mr] > IMPOSSIBLE_V_MAX_MPS))

            ar = seg["a_raw_mps2"]
            mar = np.isfinite(ar)
            kin_valid_a_raw += int(np.sum(mar))
            kin_a_raw_gt_10 += int(np.sum(np.abs(ar[mar]) > IMPOSSIBLE_A_ABS_MPS2))

            vs = seg["v_smooth_mps"]
            ms = np.isfinite(vs)
            kin_valid_v_sm += int(np.sum(ms))
            kin_v_sm_lt_neg2 += int(np.sum(vs[ms] < IMPOSSIBLE_V_MIN_MPS))
            kin_v_sm_gt_55 += int(np.sum(vs[ms] > IMPOSSIBLE_V_MAX_MPS))

            asm = seg["a_smooth_mps2"]
            mas = np.isfinite(asm)
            kin_valid_a_sm += int(np.sum(mas))
            kin_a_sm_gt_10 += int(np.sum(np.abs(asm[mas]) > IMPOSSIBLE_A_ABS_MPS2))
            kin_a_sm_gt_6 += int(np.sum(np.abs(asm[mas]) > HARD_A_ABS_MPS2))

            pool.add_segment(seg, track_id=track_id, length_m=length_m, coarse_class=cls_val, period=1)

        if progress_every and total_records % progress_every == 0:
            print(
                f"[i24_loader] streamed {total_records:,} recs | wb={wb_tracks:,} | "
                f"rows={wb_rows_written:,} | rss={_peak_rss_mb():.0f} MB",
                flush=True,
            )

    chunks = pool.close()
    elapsed_s = time.perf_counter() - t_wall_start
    total_parquet_bytes = sum(c["bytes"] for c in chunks)

    def _quantiles(arr: list[float]) -> dict[str, float | None]:
        if not arr:
            return {"min": None, "p25": None, "median": None, "p75": None, "p95": None, "max": None}
        a = np.asarray(arr, dtype=np.float64)
        q = np.quantile(a, [0.0, 0.25, 0.5, 0.75, 0.95, 1.0])
        return {
            "min": round(float(q[0]), 2),
            "p25": round(float(q[1]), 2),
            "median": round(float(q[2]), 2),
            "p75": round(float(q[3]), 2),
            "p95": round(float(q[4]), 2),
            "max": round(float(q[5]), 2),
        }

    manifest: dict[str, Any] = {
        "dataset": "I-24 MOTION v1.x",
        "date": date_str,
        "timezone": str(LOCAL_TZ),
        "source_zip": str(zip_path),
        "source_zip_bytes": int(zip_path.stat().st_size),
        "limit": limit,
        "t0_epoch_s": float(t0_epoch_s),
        "t0_local": format_local_time(t0_epoch_s),
        "x_ref_ft": float(x_ref_ft),
        "x_ref_mile": float(x_ref_ft / MILES_TO_FT),
        "dt_s": DT_S,
        "smoothing_T_s": SMOOTHING_T_S,
        "short_seg_max_samples": SHORT_SEG_MAX_SAMPLES,
        "gap_limit_s": gap_limit_s,
        "chunk_seconds": chunk_seconds,
        "wb_lane_bounds_ft": {str(k): list(v) for k, v in WB_LANE_BOUNDS_FT.items()},
        "vehicle_classes": {str(k): v for k, v in VEHICLE_CLASSES.items()},
        "passenger_car_classes": list(PASSENGER_CAR_CLASSES),
        "column_mapping_note": (
            "Matches evaluate_open_corridor_dataframe columns where meaning matches: "
            "period (1 = full morning), frame_id (10 Hz int since t0_epoch_s), "
            "t_s (seconds since 06:00 local), lane_id (WB 1-4; 0 = outside), "
            "y_smooth_m (smoothed WB travel distance in m, increasing with travel), "
            "v_smooth_mps (central diff of y_smooth_m). "
            "Additional columns: track_id, seg_id, travel_m (unsmoothed WB travel "
            "distance used for Edie speed grids), lat_y_m (lateral y in m), "
            "v_raw_mps, a_raw_mps2, a_smooth_mps2, length_m, coarse_class, is_short_seg."
        ),
        "runtime": {
            "elapsed_s": round(elapsed_s, 2),
            "peak_rss_mb": round(_peak_rss_mb(), 1),
            "total_parquet_bytes": int(total_parquet_bytes),
            "total_parquet_mb": round(total_parquet_bytes / (1024.0 * 1024.0), 2),
            "n_chunks": len(chunks),
        },
        "chunks": chunks,
        "loader_audit": {
            "total_records_streamed": int(total_records),
            "direction_counts": {str(k): int(v) for k, v in sorted(direction_counts.items())},
            "eastbound_dropped": int(direction_counts.get(EB_DIRECTION, 0)),
            "other_direction_dropped": int(
                sum(v for k, v in direction_counts.items() if k not in (WB_DIRECTION, EB_DIRECTION))
            ),
            "wb_tracks_kept": int(wb_tracks),
            "wb_tracks_dropped_empty": int(wb_tracks_dropped_empty),
            "wb_tracks_dropped_mismatch": int(wb_tracks_dropped_mismatch),
            "wb_tracks_dropped_no_grid_pts": int(wb_tracks_dropped_no_grid_pts),
            "wb_duplicate_oids": int(dup_oids),
            "wb_duplicate_endpoint_signatures": int(dup_sigs),
            "wb_raw_points": int(wb_raw_pts),
            "wb_non_finite_points_dropped": int(wb_non_finite_dropped),
            "wb_duplicate_timestamps_dropped": int(wb_dup_ts_dropped),
            "wb_unsorted_tracks": int(wb_unsorted_tracks),
            "wb_gap_counts_by_threshold_s": wb_gap_counts,
            "wb_segments_total": int(wb_total_segs),
            "wb_tracks_split_at_gap": int(wb_tracks_split),
            "wb_short_segments_unsmoothed": int(wb_short_segs),
            "wb_tracks_with_short_segment": int(wb_tracks_with_short_seg),
            "wb_short_segment_rows": int(wb_short_seg_rows),
            "wb_rows_written_10hz": int(wb_rows_written),
            "wb_tracks_shorter_than_10s": int(wb_tracks_lt_10s),
            "wb_tracks_shorter_than_10s_pct": round(100.0 * wb_tracks_lt_10s / max(wb_tracks, 1), 2),
            "wb_track_duration_s": _quantiles(wb_track_durations),
            "wb_track_length_m": _quantiles(wb_track_lengths_m),
            "wb_segment_duration_s": _quantiles(wb_seg_durations),
            "wb_raw_x_range_ft": [round(raw_x_min_ft, 2), round(raw_x_max_ft, 2)] if wb_tracks else None,
            "wb_raw_x_range_mile": (
                [round(raw_x_min_ft / MILES_TO_FT, 4), round(raw_x_max_ft / MILES_TO_FT, 4)]
                if wb_tracks
                else None
            ),
            "wb_raw_y_range_ft": [round(raw_y_min_ft, 2), round(raw_y_max_ft, 2)] if wb_tracks else None,
            "wb_time_range_local": (
                [format_local_time(wb_t_min_epoch), format_local_time(wb_t_max_epoch)]
                if wb_tracks
                else None
            ),
            "wb_time_range_epoch_s": [wb_t_min_epoch, wb_t_max_epoch] if wb_tracks else None,
            "wb_class_tracks": {
                f"{k}_{VEHICLE_CLASSES.get(k, 'unknown')}": int(v)
                for k, v in sorted(wb_class_tracks.items())
            },
            "wb_class_rows": {
                f"{k}_{VEHICLE_CLASSES.get(k, 'unknown')}": int(v)
                for k, v in sorted(wb_class_rows.items())
            },
            "wb_lane_rows": {str(k): int(v) for k, v in sorted(wb_lane_rows.items())},
            "wb_outside_lane_rows": int(wb_outside_lane_rows),
            "wb_outside_lane_pct": round(100.0 * wb_outside_lane_rows / max(wb_rows_written, 1), 3),
            "kinematic_flags": {
                "thresholds": {
                    "v_min_mps": IMPOSSIBLE_V_MIN_MPS,
                    "v_max_mps": IMPOSSIBLE_V_MAX_MPS,
                    "a_abs_impossible_mps2": IMPOSSIBLE_A_ABS_MPS2,
                    "a_abs_hard_mps2": HARD_A_ABS_MPS2,
                },
                "v_raw_lt_neg2_count": int(kin_v_raw_lt_neg2),
                "v_raw_gt_55_count": int(kin_v_raw_gt_55),
                "v_raw_valid": int(kin_valid_v_raw),
                "a_raw_abs_gt_10_count": int(kin_a_raw_gt_10),
                "a_raw_valid": int(kin_valid_a_raw),
                "v_smooth_lt_neg2_count": int(kin_v_sm_lt_neg2),
                "v_smooth_gt_55_count": int(kin_v_sm_gt_55),
                "v_smooth_valid": int(kin_valid_v_sm),
                "a_smooth_abs_gt_10_count": int(kin_a_sm_gt_10),
                "a_smooth_abs_gt_6_count": int(kin_a_sm_gt_6),
                "a_smooth_valid": int(kin_valid_a_sm),
            },
        },
    }

    manifest_path = out_dir / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
    return manifest


def load_raw(path: Path, limit: int | None = None) -> tuple[pd.DataFrame, dict[str, Any]]:
    """Convenience loader matching ``phase5_trajectories.loader.load_raw`` for small runs/tests.

    For full-day zips, use ``process_zip_to_parquet`` (CLI: ``python -m phase6_i24.loader``)
    so data stays streamed into chunked Parquet instead of RAM.
    """
    rows = []
    n_total = 0
    n_wb = 0
    t0_epoch_s: float | None = None
    for rec in stream_i24_zip(path, limit=limit):
        n_total += 1
        if int(rec.get("direction", 0)) != WB_DIRECTION:
            continue
        ts = rec.get("timestamp") or []
        xs = rec.get("x_position") or []
        ys = rec.get("y_position") or []
        if not ts or len(ts) != len(xs) or len(ts) != len(ys):
            continue
        if t0_epoch_s is None:
            local_dt = epoch_to_local_datetime(float(ts[0]))
            t0_epoch_s = local_day_start_epoch(local_dt.strftime("%Y-%m-%d")) + 6.0 * 3600.0
        segs, _ = split_and_resample_track(ts, xs, ys, t0_epoch_s=t0_epoch_s)
        if not segs:
            continue
        cls_val = int(rec.get("coarse_vehicle_class", -1))
        length_m = float(rec["length"]) * FT_TO_M if rec.get("length") is not None else float("nan")
        for seg in segs:
            m = len(seg["t_s"])
            rows.append(
                pd.DataFrame(
                    {
                        "period": np.ones(m, dtype=np.int8),
                        "track_id": np.full(m, n_wb, dtype=np.int32),
                        "length_m": np.full(m, length_m, dtype=np.float32),
                        "coarse_class": np.full(m, cls_val, dtype=np.int8),
                        **seg,
                    }
                )
            )
        n_wb += 1
    df = pd.concat(rows, ignore_index=True) if rows else pd.DataFrame(columns=[f.name for f in PARQUET_SCHEMA])
    info = {
        "total_records_streamed": n_total,
        "wb_tracks_kept": n_wb,
        "t0_epoch_s": t0_epoch_s,
    }
    return df, info


def resolve_data_dir(explicit: Path | None = None) -> Path:
    if explicit is not None:
        return explicit
    env = os.environ.get("I24_DATA_DIR")
    if env:
        return Path(env)
    raise ValueError("Set I24_DATA_DIR or pass --data-dir pointing outside the repository.")


def resolve_zip_path(data_dir: Path, date_str: str, explicit_zip: Path | None = None) -> Path:
    if explicit_zip is not None:
        return explicit_zip
    if date_str in KNOWN_DAY_ZIPS:
        return data_dir / KNOWN_DAY_ZIPS[date_str]
    raise ValueError(f"Unknown zip filename for date {date_str}; pass --zip explicitly.")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Stream I-24 MOTION zip into chunked Parquet cache (WB only).")
    parser.add_argument("--date", required=True, help="Recording date YYYY-MM-DD (e.g. 2022-11-29)")
    parser.add_argument("--data-dir", type=Path, default=None, help="Directory holding I-24 zips (or set I24_DATA_DIR)")
    parser.add_argument("--zip", type=Path, default=None, help="Explicit zip path")
    parser.add_argument("--out-dir", type=Path, default=None, help="Output Parquet cache directory")
    parser.add_argument("--limit", type=int, default=None, help="Only stream first N records (smoke test)")
    parser.add_argument("--gap-limit", type=float, default=DEFAULT_GAP_LIMIT_S, help="Gap split threshold in seconds")
    args = parser.parse_args(argv)

    data_dir = resolve_data_dir(args.data_dir)
    zip_path = resolve_zip_path(data_dir, args.date, args.zip)
    if not zip_path.exists():
        raise FileNotFoundError(f"Zip not found: {zip_path}")

    suffix = f"_limit{args.limit}" if args.limit is not None else ""
    out_dir = args.out_dir or (data_dir / f"cache_{args.date}{suffix}")
    manifest = process_zip_to_parquet(
        zip_path=zip_path,
        date_str=args.date,
        out_dir=out_dir,
        limit=args.limit,
        gap_limit_s=args.gap_limit,
    )
    rt = manifest["runtime"]
    aud = manifest["loader_audit"]
    print(
        f"[i24_loader] DONE date={args.date} | recs={aud['total_records_streamed']:,} | "
        f"wb_tracks={aud['wb_tracks_kept']:,} | rows={aud['wb_rows_written_10hz']:,} | "
        f"parquet={rt['total_parquet_mb']:.1f} MB ({rt['n_chunks']} chunks) | "
        f"time={rt['elapsed_s']:.1f} s | peak_rss={rt['peak_rss_mb']:.1f} MB"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
