"""
Multi-corridor PeMS audit logic -- Phase 1, Phantom Jams on the 405
===================================================================

Corridor definitions and comparison helpers for auditing real Caltrans PeMS
District 7 (and District 12) station 5-minute snapshots on I-10, I-210 and
US-101 alongside the existing I-405 corridors.

This module reuses the existing loader (pems_loader) and the existing
direction-aware wave detector (wave_detector). It adds:

* corridor definitions (district, freeway, directions, postmile window),
* station selection for east/west freeways (the loader's
  select_corridor_stations only accepts N/S),
* the direction mapping needed to run the N/S detector on E/W traffic,
* the live-sensor rule used by the existing District 12 I-405 analysis,
* per-day summary rows and a cross-corridor comparison table.

Live-sensor rule (same as phase1_pems/analyze_real_i405.py for District 12):
  1. A 5-minute cell is kept only if its % observed is >= 50
     (build_speed_grid(..., min_pct_observed=50)).
  2. A station is kept only if at least 80% of its cells remain after step 1
     (filter_live_stations(..., min_valid_fraction=0.8)).
  3. The wave detector runs only if at least one station is kept. Otherwise the
     corridor/direction/day is "offline": health metrics are recorded and no
     wave counts are reported, because the remaining speeds are PeMS imputations.

Direction mapping. Absolute postmile increases toward the north on N/S
freeways and toward the east on E/W freeways (checked against station
latitude/longitude in vds_config.xml). So eastbound traffic, like northbound,
drives toward increasing postmile, and westbound traffic, like southbound,
drives toward decreasing postmile. The detector is therefore called with
"N" for E and "S" for W.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pandas as pd

import pems_loader as pl
import wave_detector as wd

DATES = ["2026_11_17", "2026_11_18", "2026_12_01", "2026_12_02", "2026_12_09"]

LIVE_MIN_PCT_OBSERVED = 50.0
LIVE_MIN_VALID_FRACTION = 0.8
MIN_STATIONS_FOR_WAVE = 3  # DetectorConfig.min_stations

DIRECTION_LABELS = {"N": "NB", "S": "SB", "E": "EB", "W": "WB"}
# Detector convention: "N" = traffic toward increasing postmile.
DETECTOR_DIRECTION = {"N": "N", "S": "S", "E": "N", "W": "S"}

LA_COUNTY_ID = "37"
VENTURA_COUNTY_ID = "111"


@dataclass(frozen=True)
class Corridor:
    key: str
    label: str
    district: str          # district of the station file that is read
    file_district: str     # "07" or "12"
    freeway: int
    directions: tuple[str, ...]
    pm_min: float | None = None
    pm_max: float | None = None
    restrict_to_district: bool = True


CORRIDORS: tuple[Corridor, ...] = (
    Corridor("D7_I405_Sepulveda_Pass", "I-405 Sepulveda Pass (D7)", "7", "07", 405, ("N", "S"), 53.0, 63.5),
    # The existing D12 analysis selects Abs PM 0-25 without a district filter, which
    # also picks up 2 NB / 3 SB District 7 stations just north of the county line.
    Corridor("D12_I405_Orange_County", "I-405 Orange County (D12)", "12", "12", 405, ("N", "S"), 0.0, 25.0,
             restrict_to_district=False),
    Corridor("D7_I10", "I-10 (D7)", "7", "07", 10, ("E", "W")),
    Corridor("D7_I210", "I-210 (D7)", "7", "07", 210, ("E", "W")),
    Corridor("D7_US101", "US-101 (D7)", "7", "07", 101, ("N", "S")),
)


def direction_label(direction: str) -> str:
    return DIRECTION_LABELS[direction.upper()]


def detector_direction(direction: str) -> str:
    """Map a PeMS direction (N/S/E/W) to the detector's N/S convention."""
    d = direction.upper()
    if d not in DETECTOR_DIRECTION:
        raise ValueError(f"direction must be one of N, S, E, W; got {direction!r}")
    return DETECTOR_DIRECTION[d]


def select_corridor_stations(meta: pd.DataFrame, corridor: Corridor, direction: str) -> pd.DataFrame:
    """Mainline stations of one corridor and direction, sorted by Abs_PM.

    Same filters as pems_loader.select_corridor_stations (freeway, direction,
    mainline type, postmile window, Abs_PM present) but also accepts E/W and
    can restrict to the corridor's district.
    """
    direction = direction.upper()
    if direction not in corridor.directions:
        raise ValueError(f"{corridor.key} has directions {corridor.directions}, not {direction!r}")
    keep = (
        (meta["Fwy"] == corridor.freeway)
        & (meta["Dir"] == direction)
        & (meta["Type"] == pl.MAINLINE)
        & meta["Abs_PM"].notna()
    )
    if corridor.restrict_to_district:
        keep &= meta["District"].astype(str) == corridor.district
    if corridor.pm_min is not None:
        keep &= meta["Abs_PM"] >= corridor.pm_min
    if corridor.pm_max is not None:
        keep &= meta["Abs_PM"] <= corridor.pm_max
    return meta.loc[keep].sort_values(["Abs_PM", "ID"]).reset_index(drop=True)


def live_subset(data: pd.DataFrame, stations: pd.DataFrame, direction: str) -> tuple[pl.SpeedGrid, pl.SpeedGrid]:
    """Return (raw grid with all cells, live-only grid) using the existing live rule."""
    raw = pl.build_speed_grid(data, stations, direction, min_pct_observed=None)
    masked = pl.build_speed_grid(data, stations, direction, min_pct_observed=LIVE_MIN_PCT_OBSERVED)
    live = pl.filter_live_stations(masked, min_valid_fraction=LIVE_MIN_VALID_FRACTION)
    return raw, live


def _round(x, nd=2):
    if x is None or (isinstance(x, float) and not np.isfinite(x)):
        return np.nan
    return round(float(x), nd)


def audit_corridor_day(
    data: pd.DataFrame,
    stations: pd.DataFrame,
    corridor: Corridor,
    direction: str,
    date_iso: str,
    cfg: wd.DetectorConfig | None = None,
) -> tuple[dict, pd.DataFrame, pl.SpeedGrid | None]:
    """Audit one corridor, direction and day.

    Returns (summary row, wave components with >= 3 stations, live grid or None).
    Wave counts are NaN when no live station is kept (offline).
    """
    cfg = cfg or wd.DetectorConfig()
    raw, live = live_subset(data, stations, direction)
    health = pl.summarize_observation_health(raw, min_obs=LIVE_MIN_PCT_OBSERVED)
    n_used = int(len(live.stations))
    is_live = n_used > 0

    row = {
        "corridor": corridor.key,
        "date": date_iso,
        "direction": direction_label(direction),
        "pm_min_all": _round(raw.postmiles.min(), 3),
        "pm_max_all": _round(raw.postmiles.max(), 3),
        "n_stations_total": int(health["n_stations"]),
        "n_stations_any_obs": int(health["stations_any_obs"]),
        "n_stations_live50": int(health["stations_live"]),
        "mean_pct_observed_all": _round(health["mean_pct_observed"]),
        "imputed_cells_pct_all": _round(health["imputed_pct"]),
        "n_stations_used": n_used,
        "sensors_live": bool(is_live),
    }

    waves_big = pd.DataFrame()
    if is_live:
        waves, _ = wd.detect_waves(live.speed_kmh, live.postmiles, detector_direction(direction), None, cfg)
        counts = waves["status"].value_counts().to_dict() if len(waves) else {}
        valid_cells = int(live.speed_kmh.notna().sum().sum())
        cong = (
            float((live.speed_kmh < cfg.congestion_threshold_kmh).sum().sum()) / valid_cells * 100.0
            if valid_cells else np.nan
        )
        gaps = np.diff(live.postmiles)
        cand = waves[waves["status"] == "candidate_phantom"] if len(waves) else waves
        row.update({
            "pm_min_used": _round(live.postmiles.min(), 3),
            "pm_max_used": _round(live.postmiles.max(), 3),
            "mean_pct_observed_used": _round(float(live.pct_observed.fillna(0.0).to_numpy(dtype=float).mean())),
            "imputed_cells_pct_used": _round(
                100.0 * float(((live.pct_observed.fillna(0.0) <= 0.0) & live.speed_kmh.notna()).sum().sum()) / valid_cells
                if valid_cells else np.nan
            ),
            "median_gap_mi": _round(np.median(gaps), 3) if len(gaps) else np.nan,
            "max_gap_mi": _round(gaps.max(), 3) if len(gaps) else np.nan,
            "congested_below45_pct": _round(cong),
            "n_components_total": int(len(waves)),
            "n_components_ge3_stations": int((waves["n_stations"] >= MIN_STATIONS_FOR_WAVE).sum()) if len(waves) else 0,
            "n_candidate_upstream": int(counts.get("candidate_phantom", 0)),
            "n_stationary": int(counts.get("stationary", 0)),
            "n_downstream": int(counts.get("downstream", 0)),
            "candidate_upstream_speeds_kmh": ";".join(f"{v:.2f}" for v in cand["upstream_speed_kmh"]) if len(cand) else "",
            "filter_mode": (
                "live_only_pct_obs>=50" if n_used >= MIN_STATIONS_FOR_WAVE
                else "live_only_pct_obs>=50_fewer_than_3_stations"
            ),
        })
        if len(waves):
            big = waves[waves["n_stations"] >= MIN_STATIONS_FOR_WAVE].copy()
            if len(big):
                big.insert(0, "corridor", corridor.key)
                big.insert(1, "date", date_iso)
                big["direction"] = direction_label(direction)
                waves_big = big
        return row, waves_big, live

    row.update({
        "pm_min_used": np.nan,
        "pm_max_used": np.nan,
        "mean_pct_observed_used": np.nan,
        "imputed_cells_pct_used": np.nan,
        "median_gap_mi": np.nan,
        "max_gap_mi": np.nan,
        "congested_below45_pct": np.nan,
        "n_components_total": np.nan,
        "n_components_ge3_stations": np.nan,
        "n_candidate_upstream": np.nan,
        "n_stationary": np.nan,
        "n_downstream": np.nan,
        "candidate_upstream_speeds_kmh": "",
        "filter_mode": "offline_no_live_stations_detector_not_run",
    })
    return row, waves_big, None


def _range_str(values: pd.Series, fmt: str = "{:g}") -> str:
    v = pd.to_numeric(values, errors="coerce").dropna()
    if v.empty:
        return ""
    lo, hi = v.min(), v.max()
    return fmt.format(lo) if lo == hi else f"{fmt.format(lo)}-{fmt.format(hi)}"


def build_comparison(summary: pd.DataFrame) -> pd.DataFrame:
    """One row per corridor and direction, aggregated over the audited days."""
    rows = []
    for (corridor, direction), g in summary.groupby(["corridor", "direction"], sort=False):
        live_days = g[g["sensors_live"].astype(bool)]
        rows.append({
            "corridor": corridor,
            "direction": direction,
            "n_days": int(len(g)),
            "n_days_live": int(len(live_days)),
            "n_stations_total": _range_str(g["n_stations_total"]),
            "n_stations_live50": _range_str(g["n_stations_live50"]),
            "n_stations_used": _range_str(g["n_stations_used"]),
            "mean_pct_observed_all": _range_str(g["mean_pct_observed_all"], "{:.2f}"),
            "imputed_cells_pct_all": _range_str(g["imputed_cells_pct_all"], "{:.2f}"),
            "mean_pct_observed_used": _range_str(live_days["mean_pct_observed_used"], "{:.2f}"),
            "max_gap_mi": _range_str(live_days["max_gap_mi"], "{:.2f}"),
            "congested_below45_pct": _range_str(live_days["congested_below45_pct"], "{:.2f}"),
            "n_components_total": int(live_days["n_components_total"].sum()) if len(live_days) else np.nan,
            "n_candidate_upstream": int(live_days["n_candidate_upstream"].sum()) if len(live_days) else np.nan,
            "n_stationary": int(live_days["n_stationary"].sum()) if len(live_days) else np.nan,
            "n_downstream": int(live_days["n_downstream"].sum()) if len(live_days) else np.nan,
            "candidate_upstream_speeds_kmh": ";".join(
                s for s in live_days["candidate_upstream_speeds_kmh"].astype(str) if s and s != "nan"
            ),
            "status": (
                "offline_all_days" if len(live_days) == 0
                else "live" if len(live_days) == len(g)
                else "live_some_days"
            ),
        })
    return pd.DataFrame(rows)
