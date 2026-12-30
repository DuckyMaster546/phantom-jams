"""Thin wrapper around ``phase6_i24.loader`` for I-24 MOTION v1.x trajectories.

Milestone 1 implements streaming westbound loading, resampling, smoothing,
and Edie speed-field wave measurement in ``phase6_i24/``. Leader-follower pair
extraction is intentionally deferred to Milestone 3.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
import pandas as pd

from phase6_i24.loader import (
    DEFAULT_GAP_LIMIT_S,
    DT_S,
    FT_TO_M,
    LOCAL_TZ,
    MAINLINE_LANES,
    PASSENGER_CAR_CLASSES,
    SHORT_SEG_MAX_SAMPLES,
    SMOOTHING_T_S,
    VEHICLE_CLASSES,
    WB_DIRECTION,
    WB_LANE_BOUNDS_FT,
    assign_wb_lane,
    fast_sema_smooth as sema_smooth,
    load_raw,
    process_zip_to_parquet,
    stream_i24_zip,
)

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_RAW = REPO_ROOT / "data" / "raw" / "i24_motion.zip"
MIN_PAIR_FRAMES = 150


def add_kinematics(
    df: pd.DataFrame,
    T: float = SMOOTHING_T_S,
) -> pd.DataFrame:
    """Return ``df`` with kinematics already computed by ``phase6_i24.loader.load_raw``."""
    required = {"y_smooth_m", "v_raw_mps", "v_smooth_mps", "a_raw_mps2", "a_smooth_mps2"}
    missing = required - set(df.columns)
    if missing:
        raise ValueError(
            f"DataFrame is missing kinematics columns {sorted(missing)}; "
            "load trajectories via phase6_i24.loader.load_raw or process_zip_to_parquet."
        )
    return df


def extract_leader_follower_pairs(
    df: pd.DataFrame,
    min_frames: int = MIN_PAIR_FRAMES,
    lanes: tuple[int, ...] = MAINLINE_LANES,
    vehicle_class: int | None = None,
    dt_ms: int = 100,
) -> pd.DataFrame:
    """Not implemented in Milestone 1 (deferred to Milestone 3).

    I-24 MOTION v1.x trajectories do not include a NGSIM-style ``preceding``
    leader ID field, and broken/overlapping tracks must be audited first across
    multiple days (Milestone 2) before reconstructing car-following pairs in
    Milestone 3.
    """
    raise NotImplementedError(
        "I-24 leader-follower pair extraction is deferred to Milestone 3 "
        "(I-24 v1.x has no 'preceding' column; track overlap audit must be reviewed first)."
    )


__all__ = [
    "DEFAULT_GAP_LIMIT_S",
    "DEFAULT_RAW",
    "DT_S",
    "FT_TO_M",
    "LOCAL_TZ",
    "MAINLINE_LANES",
    "MIN_PAIR_FRAMES",
    "PASSENGER_CAR_CLASSES",
    "SHORT_SEG_MAX_SAMPLES",
    "SMOOTHING_T_S",
    "VEHICLE_CLASSES",
    "WB_DIRECTION",
    "WB_LANE_BOUNDS_FT",
    "add_kinematics",
    "assign_wb_lane",
    "extract_leader_follower_pairs",
    "load_raw",
    "process_zip_to_parquet",
    "sema_smooth",
    "stream_i24_zip",
]
