"""
PeMS loader for Phase 1 ("Find the jams") -- Phantom Jams on the 405
====================================================================

Reads the three Caltrans PeMS Data Clearinghouse downloads for District 7
(Los Angeles) and turns them into the grids the wave detector needs:

  1. Station Metadata   d07_text_meta_YYYY_MM[_DD].txt      tab-separated, WITH a header row
  2. Station 5-Minute   d07_text_station_5min_YYYY_MM_DD.txt(.gz)   comma-separated, NO header
  3. CHP Incidents      all_text_chp_incidents_{day,month}_*.txt(.gz)  comma-separated, NO header

Column layouts were checked against:
  * the PeMS field tables (PeMS Data Information wiki, copied from the PeMS user guide),
  * a real District 7 file, d07_text_station_5min_2026_12_15.txt.gz, from the public
    PeMS download folders (headerless, 52 comma-separated columns, timestamps
    "MM/DD/YYYY HH:MM:SS"),
  * a public notebook that prints the District 7 metadata header
    (ID, Fwy, Dir, District, County, City, State_PM, Abs_PM, Latitude, Longitude,
    Length, Type, Lanes, Name, User_ID_1..4),
  * two public projects that read CHP incident files by column position.

Still double-check the metadata and CHP headers/positions against YOUR first
download (see README.md, "Double-check on your first download").

It also reads the live public 5-minute snapshots (5minagg_*.txt) and the public
vds_config.xml station configuration served by https://pems.dot.ca.gov/ during
the PeMS upgrade.

Nothing in this module contains traffic measurements. The only synthetic data
is produced by make_synthetic_pems_files(), and those files are labelled
SYNTHETIC in their station names.
"""

from __future__ import annotations

import gzip
import io
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pandas as pd

MPH_TO_KMH = 1.609344
MILES_TO_KM = 1.609344

# ---------------------------------------------------------------------------
# I-405 Sepulveda Pass corridor (District 7, LA County)
# ---------------------------------------------------------------------------
# Postmiles on I-405 restart at the Orange/LA county line, so in LA County the
# STATE postmile (State_PM / cal_pm) is about 23.77 mi smaller than the
# ABSOLUTE postmile (Abs_PM / abs_pm), which counts from the south end of I-405.
#
# Landmark positions, from Caltrans SHN postmile points matched to the
# OpenStreetMap crossings, and from station names in PeMS vds_config.xml
# (downloaded 2026-12-26):
#     landmark                 State_PM    Abs_PM
#     I-10 interchange           29.5      53.27
#     Wilshire Blvd              31.6      55.34-55.43
#     Sunset Blvd                33.0      56.67-56.81
#     Getty Center Dr            34.2      57.96-58.50
#     Skirball / Mulholland      36.6-37.0 60.32-60.70
#     US-101 interchange         39.4      63.17   ("NORTH OF 101" station 63.27)
#
# Default window: just south of I-10 to just north of US-101, in Abs_PM.
DEFAULT_PM_COLUMN = "Abs_PM"
DEFAULT_PM_MIN = 53.0
DEFAULT_PM_MAX = 63.5

FREEWAY = 405
DIRECTIONS = ("N", "S")
MAINLINE = "ML"

# ---------------------------------------------------------------------------
# Column layouts
# ---------------------------------------------------------------------------
# Station 5-minute file: headerless CSV. The first 12 columns are station-level;
# after that, 5 columns repeat for each lane (samples, flow, occ, speed, observed).
STATION_5MIN_CORE_COLUMNS = [
    "timestamp",       # MM/DD/YYYY HH24:MI:SS, start of the 5-minute interval
    "station",         # PeMS station ID, joins to metadata ID
    "district",
    "freeway",
    "direction",       # N, S, E, W
    "lane_type",       # ML, HV, OR, FR, FF, CD, CH
    "station_length",  # miles
    "samples",
    "pct_observed",    # percent of lane points observed (not imputed), 0-100
    "total_flow",      # vehicles per 5 minutes, all lanes
    "avg_occupancy",   # fraction 0-1
    "avg_speed",       # mph, flow-weighted across lanes
]

METADATA_REQUIRED_COLUMNS = ["ID", "Fwy", "Dir", "Abs_PM", "Type"]

# CHP Incidents Day/Month file: headerless CSV, 20 columns (0-based positions).
CHP_COLUMNS = [
    "incident_id",    # 0
    "cc_code",        # 1
    "incident_number",# 2
    "timestamp",      # 3   MM/DD/YYYY HH24:MI:SS
    "description",    # 4
    "location",       # 5
    "area",           # 6
    "zoom_map",       # 7
    "tb_xy",          # 8
    "latitude",       # 9
    "longitude",      # 10
    "district",       # 11
    "county_fips",    # 12
    "city_fips",      # 13
    "freeway",        # 14
    "direction",      # 15
    "state_pm",       # 16
    "abs_pm",         # 17
    "severity",       # 18
    "duration_min",   # 19  minutes
]


def _open_text(path: str | Path) -> io.TextIOBase:
    """Open a plain or gzipped text file."""
    path = Path(path)
    if path.suffix == ".gz":
        return gzip.open(path, "rt", encoding="utf-8", errors="replace")
    return open(path, "rt", encoding="utf-8", errors="replace")


def parse_state_pm(value) -> float:
    """State postmiles can carry a prefix letter (e.g. 'R1.58' for a realignment).

    Strip leading letters and return the number; NaN if there is none.
    """
    if pd.isna(value):
        return np.nan
    text = str(value).strip()
    match = re.search(r"[-+]?\d*\.?\d+", text)
    return float(match.group(0)) if match else np.nan


# ---------------------------------------------------------------------------
# 1. Station metadata
# ---------------------------------------------------------------------------
def load_metadata(path: str | Path) -> pd.DataFrame:
    """Load station metadata.

    Accepts the Clearinghouse metadata TXT (tab-separated, header row) or the
    public vds_config.xml station configuration file, which carries the same
    station id, freeway, direction, type and postmiles under different names.
    Returns columns: ID, Fwy, Dir, Type, Abs_PM, State_PM, Name (plus others
    from the TXT file when present).
    """
    path = Path(path)
    if path.suffix.lower() == ".xml":
        return _load_vds_config_xml(path)

    with _open_text(path) as fh:
        first_line = fh.readline()
    sep = "\t" if "\t" in first_line else ","
    meta = pd.read_csv(path, sep=sep, dtype=str)
    meta.columns = [c.strip() for c in meta.columns]

    missing = [c for c in METADATA_REQUIRED_COLUMNS if c not in meta.columns]
    if missing:
        raise ValueError(
            f"{path.name}: metadata is missing columns {missing}. "
            f"Found columns: {list(meta.columns)}. "
            "Expected the PeMS header ID, Fwy, Dir, District, County, City, "
            "State_PM, Abs_PM, Latitude, Longitude, Length, Type, Lanes, Name, ..."
        )

    meta["ID"] = pd.to_numeric(meta["ID"], errors="coerce").astype("Int64")
    meta["Fwy"] = pd.to_numeric(meta["Fwy"], errors="coerce").astype("Int64")
    meta["Abs_PM"] = pd.to_numeric(meta["Abs_PM"], errors="coerce")
    if "State_PM" in meta.columns:
        meta["State_PM"] = meta["State_PM"].map(parse_state_pm)
    else:
        meta["State_PM"] = np.nan
    for col in ("Dir", "Type"):
        meta[col] = meta[col].astype(str).str.strip().str.upper()
    if "Name" not in meta.columns:
        meta["Name"] = ""
    return meta


def _load_vds_config_xml(path: Path) -> pd.DataFrame:
    root = ET.parse(path).getroot()
    rows = []
    for district in root.iter("district"):
        for vds in district.iter("vds"):
            rows.append(
                {
                    "ID": vds.get("id"),
                    "Fwy": vds.get("freeway_id"),
                    "Dir": vds.get("freeway_dir"),
                    "District": district.get("id"),
                    "County": vds.get("county_id"),
                    "State_PM": vds.get("cal_pm"),
                    "Abs_PM": vds.get("abs_pm"),
                    "Latitude": vds.get("latitude"),
                    "Longitude": vds.get("longitude"),
                    "Type": vds.get("type"),
                    "Lanes": vds.get("lanes"),
                    "Name": vds.get("name"),
                }
            )
    meta = pd.DataFrame(rows)
    meta["ID"] = pd.to_numeric(meta["ID"], errors="coerce").astype("Int64")
    meta["Fwy"] = pd.to_numeric(meta["Fwy"], errors="coerce").astype("Int64")
    meta["Abs_PM"] = pd.to_numeric(meta["Abs_PM"], errors="coerce")
    meta["State_PM"] = meta["State_PM"].map(parse_state_pm)
    for col in ("Dir", "Type"):
        meta[col] = meta[col].astype(str).str.strip().str.upper()
    return meta


def select_corridor_stations(
    meta: pd.DataFrame,
    direction: str,
    pm_min: float = DEFAULT_PM_MIN,
    pm_max: float = DEFAULT_PM_MAX,
    pm_column: str = DEFAULT_PM_COLUMN,
    freeway: int = FREEWAY,
    lane_type: str = MAINLINE,
) -> pd.DataFrame:
    """Keep mainline stations of one direction of I-405 inside the postmile window.

    Sorted by Abs_PM so columns of the time-space grid run south -> north.
    """
    direction = direction.upper()
    if direction not in DIRECTIONS:
        raise ValueError(f"direction must be 'N' or 'S', got {direction!r}")
    if pm_column not in ("Abs_PM", "State_PM"):
        raise ValueError("pm_column must be 'Abs_PM' or 'State_PM'")

    keep = (
        (meta["Fwy"] == freeway)
        & (meta["Dir"] == direction)
        & (meta["Type"] == lane_type)
        & meta[pm_column].between(pm_min, pm_max)
        & meta["Abs_PM"].notna()
    )
    stations = meta.loc[keep].copy()
    stations = stations.sort_values(["Abs_PM", "ID"]).reset_index(drop=True)
    return stations


# ---------------------------------------------------------------------------
# 2. Station 5-minute data
# ---------------------------------------------------------------------------
def load_station_5min(
    paths: str | Path | list[str | Path],
    station_ids: list[int] | set[int] | None = None,
) -> pd.DataFrame:
    """Load one or more headerless PeMS 5-minute station files (.txt or .txt.gz).

    Only the 12 station-level columns are kept. If station_ids is given, rows
    for other stations are dropped while reading, so a full District 7 day
    (about 1.4 million rows) stays small in memory.
    """
    if isinstance(paths, (str, Path)):
        paths = [paths]
    wanted = None if station_ids is None else {int(s) for s in station_ids}

    frames = []
    for path in paths:
        path = Path(path)
        with _open_text(path) as fh:
            first = fh.readline()
        if first.lower().startswith("timestamp"):
            raise ValueError(
                f"{path.name} starts with a header row. Clearinghouse station 5-minute "
                "files have no header; is this a different export?"
            )
        reader = pd.read_csv(
            path,
            header=None,
            usecols=range(len(STATION_5MIN_CORE_COLUMNS)),
            names=STATION_5MIN_CORE_COLUMNS,
            chunksize=500_000,
            dtype={"direction": str, "lane_type": str},
        )
        for chunk in reader:
            chunk["station"] = pd.to_numeric(chunk["station"], errors="coerce")
            if wanted is not None:
                chunk = chunk[chunk["station"].isin(wanted)]
            if len(chunk):
                frames.append(chunk.copy())

    if not frames:
        return pd.DataFrame(columns=STATION_5MIN_CORE_COLUMNS + ["speed_kmh"])

    data = pd.concat(frames, ignore_index=True)
    data["timestamp"] = pd.to_datetime(data["timestamp"], format="%m/%d/%Y %H:%M:%S", errors="coerce")
    data = data.dropna(subset=["timestamp", "station"])
    data["station"] = data["station"].astype(int)
    for col in ("freeway", "samples", "pct_observed", "total_flow", "avg_occupancy", "avg_speed"):
        data[col] = pd.to_numeric(data[col], errors="coerce")
    data["direction"] = data["direction"].astype(str).str.strip().str.upper()
    data["lane_type"] = data["lane_type"].astype(str).str.strip().str.upper()
    data["speed_kmh"] = data["avg_speed"] * MPH_TO_KMH
    data = data.sort_values(["timestamp", "station"]).reset_index(drop=True)
    return data

# ---------------------------------------------------------------------------
# 2b. Live public 5-minute aggregate snapshots (PeMS upgrade site, Dec 2026)
# ---------------------------------------------------------------------------
# During the PeMS upgrade, https://pems.dot.ca.gov/ serves District 7 snapshots
# with no login: feeds/D7/Data/5min/5minagg_YYYYMMDDHHMMSS.txt (one file = one
# 5-minute interval). Layout seen in the real files on 2026-12-26:
#   line 1: the interval timestamp only, e.g. "12/26/2026 17:05:00"
#   other lines: 11 comma-separated fields
#     0 station id
#     1 total flow (veh/5 min)
#     2 average occupancy (fraction)
#     3 average speed (mph)
#     4-8 performance measures (4 looks like VMT, 5 like VHT, 6 repeats speed,
#         7 always empty, 8 looks like delay) -- not needed here
#     9  looks like samples
#     10 looks like % observed
# There is no freeway, direction or lane type in these files, so they must be
# joined with station metadata (vds_config.xml works).
LIVE_5MIN_COLUMNS = [
    "station", "total_flow", "avg_occupancy", "avg_speed",
    "field_4", "field_5", "field_6", "field_7", "field_8", "samples", "pct_observed",
]


def detect_station_file_format(path: str | Path) -> str:
    """Return 'live_snapshot' or 'clearinghouse' based on the first line."""
    with _open_text(path) as fh:
        first = fh.readline().strip()
    return "clearinghouse" if "," in first else "live_snapshot"


def load_live_5min_snapshots(
    paths: str | Path | list[str | Path],
    meta: pd.DataFrame,
    station_ids: list[int] | set[int] | None = None,
) -> pd.DataFrame:
    """Load live 5minagg_*.txt snapshots and attach freeway/direction/lane type from metadata.

    Returns the same columns as load_station_5min(), so build_speed_grid works unchanged.
    """
    if isinstance(paths, (str, Path)):
        paths = [paths]
    wanted = None if station_ids is None else {int(s) for s in station_ids}
    frames = []
    for path in paths:
        with _open_text(path) as fh:
            stamp = fh.readline().strip()
            df = pd.read_csv(fh, header=None, names=LIVE_5MIN_COLUMNS, dtype=str)
        if df.shape[1] != len(LIVE_5MIN_COLUMNS):
            raise ValueError(
                f"{Path(path).name}: expected {len(LIVE_5MIN_COLUMNS)} fields per row in a live "
                f"5-minute snapshot, found {df.shape[1]}."
            )
        df["timestamp"] = pd.to_datetime(stamp, format="%m/%d/%Y %H:%M:%S", errors="coerce")
        df["station"] = pd.to_numeric(df["station"], errors="coerce")
        if wanted is not None:
            df = df[df["station"].isin(wanted)]
        frames.append(df)
    data = pd.concat(frames, ignore_index=True) if frames else pd.DataFrame()
    if data.empty:
        return pd.DataFrame(columns=STATION_5MIN_CORE_COLUMNS + ["speed_kmh"])
    data = data.dropna(subset=["timestamp", "station"])
    data["station"] = data["station"].astype(int)
    for col in ("samples", "pct_observed", "total_flow", "avg_occupancy", "avg_speed"):
        data[col] = pd.to_numeric(data[col], errors="coerce")

    lookup = meta.drop_duplicates("ID").set_index("ID")
    data["district"] = data["station"].map(lookup["District"]) if "District" in lookup else np.nan
    data["freeway"] = data["station"].map(lookup["Fwy"])
    data["direction"] = data["station"].map(lookup["Dir"])
    data["lane_type"] = data["station"].map(lookup["Type"])
    data["station_length"] = np.nan
    data = data[STATION_5MIN_CORE_COLUMNS]
    data["speed_kmh"] = data["avg_speed"] * MPH_TO_KMH
    return data.sort_values(["timestamp", "station"]).reset_index(drop=True)


def load_station_files(
    paths: str | Path | list[str | Path],
    meta: pd.DataFrame,
    station_ids: list[int] | set[int] | None = None,
) -> pd.DataFrame:
    """Load station data in either format (classic Clearinghouse or live snapshots)."""
    if isinstance(paths, (str, Path)):
        paths = [paths]
    paths = [Path(p) for p in paths]
    formats = {detect_station_file_format(p) for p in paths}
    if len(formats) > 1:
        raise ValueError("Mix of classic Clearinghouse files and live snapshots; pass one format at a time.")
    if formats == {"live_snapshot"}:
        return load_live_5min_snapshots(paths, meta, station_ids)
    return load_station_5min(paths, station_ids)


@dataclass
class SpeedGrid:
    """Time x station grids for one direction of the corridor.

    speed_mph, speed_kmh, flow, occupancy: DataFrames indexed by timestamp,
    one column per station, columns ordered south -> north by Abs_PM.
    stations: the station table (same order as the columns).
    """

    speed_mph: pd.DataFrame
    speed_kmh: pd.DataFrame
    flow: pd.DataFrame
    occupancy: pd.DataFrame
    pct_observed: pd.DataFrame
    stations: pd.DataFrame
    direction: str

    @property
    def postmiles(self) -> np.ndarray:
        return self.stations["Abs_PM"].to_numpy(dtype=float)


def build_speed_grid(
    data: pd.DataFrame,
    stations: pd.DataFrame,
    direction: str,
    min_pct_observed: float | None = None,
) -> SpeedGrid:
    """Pivot 5-minute rows into (time x station) matrices for the selected stations.

    min_pct_observed: if set, speed cells whose % Observed is below this value
    are set to NaN (treated as missing). Default None keeps everything, because
    in the December 2026 District 7 file most corridor rows had % Observed = 0
    while still reporting speeds; check this on your own download before using it.
    """
    ids = [int(s) for s in stations["ID"]]
    sub = data[data["station"].isin(ids) & (data["direction"] == direction.upper())].copy()
    if sub.empty:
        raise ValueError(
            f"No 5-minute rows found for the {len(ids)} selected {direction}B stations. "
            "Check that the metadata and station files are from the same period."
        )

    def pivot(col: str) -> pd.DataFrame:
        table = sub.pivot_table(index="timestamp", columns="station", values=col, aggfunc="mean")
        full_index = pd.date_range(table.index.min(), table.index.max(), freq="5min")
        return table.reindex(index=full_index, columns=ids)

    speed_mph = pivot("avg_speed")
    pct = pivot("pct_observed")
    if min_pct_observed is not None:
        speed_mph = speed_mph.where(pct >= min_pct_observed)

    stations = stations.set_index("ID").loc[ids].reset_index()
    return SpeedGrid(
        speed_mph=speed_mph,
        speed_kmh=speed_mph * MPH_TO_KMH,
        flow=pivot("total_flow"),
        occupancy=pivot("avg_occupancy"),
        pct_observed=pct,
        stations=stations,
        direction=direction.upper(),
    )


def summarize_observation_health(grid: SpeedGrid, min_obs: float = 50.0) -> dict[str, float | int]:
    """Summarize live vs. PeMS-imputed (0% observed) coverage for a SpeedGrid."""
    pct = grid.pct_observed
    spd = grid.speed_kmh
    total_cells = int(spd.size)
    non_null = spd.notna()
    obs_gt0 = (pct > 0) & non_null
    imputed = ((pct.fillna(0.0) <= 0.0) & non_null)
    st_any_obs = int((pct.fillna(0.0).max(axis=0) > 0.0).sum())
    st_live = int((pct.fillna(0.0).mean(axis=0) >= min_obs).sum())
    mean_obs = float(pct.fillna(0.0).to_numpy(dtype=float).mean()) if total_cells else 0.0
    return {
        "n_stations": int(len(grid.stations)),
        "stations_any_obs": st_any_obs,
        "stations_live": st_live,
        "total_cells": total_cells,
        "cells_any_obs": int(obs_gt0.sum().sum()),
        "cells_imputed": int(imputed.sum().sum()),
        "imputed_pct": (100.0 * int(imputed.sum().sum()) / total_cells) if total_cells else 0.0,
        "mean_pct_observed": mean_obs,
    }


def filter_live_stations(grid: SpeedGrid, min_valid_fraction: float = 0.8) -> SpeedGrid:
    """Return a SpeedGrid keeping only stations with at least min_valid_fraction non-NaN speeds."""
    keep_cols = [c for c in grid.speed_kmh.columns if float(grid.speed_kmh[c].notna().mean()) >= min_valid_fraction]
    stations = grid.stations[grid.stations["ID"].isin(keep_cols)].copy()
    stations = stations.set_index("ID").loc[keep_cols].reset_index()
    return SpeedGrid(
        speed_mph=grid.speed_mph[keep_cols].copy(),
        speed_kmh=grid.speed_kmh[keep_cols].copy(),
        flow=grid.flow[keep_cols].copy(),
        occupancy=grid.occupancy[keep_cols].copy(),
        pct_observed=grid.pct_observed[keep_cols].copy(),
        stations=stations,
        direction=grid.direction,
    )


# ---------------------------------------------------------------------------
# 3. CHP incidents
# ---------------------------------------------------------------------------
def load_chp_incidents(paths: str | Path | list[str | Path] | None) -> pd.DataFrame:
    """Load PeMS CHP incident files (headerless CSV). Returns one row per incident.

    Columns kept: incident_id, timestamp, description, freeway, direction,
    state_pm, abs_pm, duration_min, end_time.
    """
    cols = [
        "incident_id", "timestamp", "description", "freeway", "direction",
        "state_pm", "abs_pm", "duration_min", "end_time",
    ]
    if paths is None:
        return pd.DataFrame(columns=cols)
    if isinstance(paths, (str, Path)):
        paths = [paths]

    frames = []
    for path in paths:
        raw = pd.read_csv(path, header=None, dtype=str, skip_blank_lines=True)
        # Tolerate a header row if a future export adds one.
        if len(raw) and not str(raw.iloc[0, 0]).strip().isdigit():
            raw = raw.iloc[1:].reset_index(drop=True)
        if raw.shape[1] < len(CHP_COLUMNS):
            raise ValueError(
                f"{Path(path).name}: expected {len(CHP_COLUMNS)} CHP incident columns, "
                f"found {raw.shape[1]}. Check the file format (see README)."
            )
        raw = raw.iloc[:, : len(CHP_COLUMNS)]
        raw.columns = CHP_COLUMNS
        frames.append(raw)

    inc = pd.concat(frames, ignore_index=True) if frames else pd.DataFrame(columns=CHP_COLUMNS)
    out = pd.DataFrame()
    out["incident_id"] = inc["incident_id"].astype(str).str.strip()
    out["timestamp"] = pd.to_datetime(inc["timestamp"].str.strip(), format="%m/%d/%Y %H:%M:%S", errors="coerce")
    # Some exports omit seconds; try a looser parse for those rows.
    bad = out["timestamp"].isna() & inc["timestamp"].notna()
    if bad.any():
        out.loc[bad, "timestamp"] = pd.to_datetime(inc.loc[bad, "timestamp"], errors="coerce")
    out["description"] = inc["description"].fillna("").str.strip()
    out["freeway"] = pd.to_numeric(inc["freeway"], errors="coerce")
    out["direction"] = inc["direction"].fillna("").str.strip().str.upper().str[:1]
    out["state_pm"] = inc["state_pm"].map(parse_state_pm)
    out["abs_pm"] = pd.to_numeric(inc["abs_pm"], errors="coerce")
    out["duration_min"] = pd.to_numeric(inc["duration_min"], errors="coerce").fillna(0.0)
    out["end_time"] = out["timestamp"] + pd.to_timedelta(out["duration_min"], unit="min")
    out = out.dropna(subset=["timestamp"]).reset_index(drop=True)
    return out


def filter_incidents(
    incidents: pd.DataFrame,
    direction: str,
    pm_min: float = DEFAULT_PM_MIN,
    pm_max: float = DEFAULT_PM_MAX,
    pm_margin: float = 2.0,
    freeway: int = FREEWAY,
) -> pd.DataFrame:
    """Keep I-405 incidents in the same direction near the corridor.

    Incidents with a blank direction are kept (they could be on either side).
    pm_min/pm_max are ABSOLUTE postmiles; the window is widened by pm_margin so
    an incident just outside the corridor can still mask cells inside it.
    """
    if incidents.empty:
        return incidents.copy()
    direction = direction.upper()
    keep = (
        (incidents["freeway"] == freeway)
        & incidents["direction"].isin([direction, ""])
        & (
            incidents["abs_pm"].between(pm_min - pm_margin, pm_max + pm_margin)
            | incidents["abs_pm"].isna()
        )
    )
    return incidents.loc[keep].reset_index(drop=True)


def build_incident_mask(
    times: pd.DatetimeIndex,
    postmiles: np.ndarray,
    incidents: pd.DataFrame,
    space_buffer_mi: float = 1.0,
    time_buffer_min: float = 30.0,
) -> np.ndarray:
    """Boolean (time x station) mask: True where a cell is near a CHP incident.

    A cell (t, x) is masked by an incident at postmile p lasting [t0, t1] when
        |x - p| <= space_buffer_mi   and   t0 - time_buffer <= t <= t1 + time_buffer.
    Incidents without an absolute postmile cannot be placed and are skipped.
    """
    mask = np.zeros((len(times), len(postmiles)), dtype=bool)
    if incidents is None or incidents.empty:
        return mask
    times = pd.DatetimeIndex(times)
    dt = pd.Timedelta(minutes=time_buffer_min)
    for _, inc in incidents.iterrows():
        if pd.isna(inc["abs_pm"]):
            continue
        near_space = np.abs(postmiles - float(inc["abs_pm"])) <= space_buffer_mi
        in_time = (times >= inc["timestamp"] - dt) & (times <= inc["end_time"] + dt)
        mask |= np.outer(in_time, near_space)
    return mask


# ---------------------------------------------------------------------------
# Synthetic PeMS-format files (for tests and the --synthetic-test self-check)
# ---------------------------------------------------------------------------
SYNTHETIC_LABEL = "SYNTHETIC"


def make_synthetic_pems_files(folder: str | Path) -> dict[str, Path]:
    """Write SYNTHETIC metadata, 5-minute and CHP incident files in PeMS layout.

    These are made-up numbers for testing the parsers. They are NOT real PeMS
    data and NOT real I-405 measurements. Station names start with 'SYNTHETIC'.
    """
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    meta_path = folder / "SYNTHETIC_d07_text_meta.txt"
    station_path = folder / "SYNTHETIC_d07_text_station_5min.txt.gz"
    incident_path = folder / "SYNTHETIC_all_text_chp_incidents_day.txt"

    header = ["ID", "Fwy", "Dir", "District", "County", "City", "State_PM", "Abs_PM",
              "Latitude", "Longitude", "Length", "Type", "Lanes", "Name",
              "User_ID_1", "User_ID_2", "User_ID_3", "User_ID_4"]
    rows = []
    sid = 900001
    for direction in ("N", "S"):
        for abs_pm in np.round(np.arange(52.0, 64.51, 0.5), 3):
            rows.append([sid, 405, direction, 7, 37, "", f"{abs_pm - 23.77:.2f}", f"{abs_pm:.3f}",
                         "", "", 0.5, "ML", 5, f"SYNTHETIC {direction}B {abs_pm:.1f}", 0, "", "", ""])
            sid += 1
    # Distractors that the filter must drop: HOV station, on-ramp, other freeway.
    rows.append([sid, 405, "N", 7, 37, "", "30.00", "53.770", "", "", 0.5, "HV", 1, "SYNTHETIC HOV", 0, "", "", ""])
    rows.append([sid + 1, 405, "S", 7, 37, "", "30.00", "53.770", "", "", 0.2, "OR", 1, "SYNTHETIC RAMP", 0, "", "", ""])
    rows.append([sid + 2, 10, "E", 7, 37, "", "30.00", "55.000", "", "", 0.5, "ML", 4, "SYNTHETIC I-10", 0, "", "", ""])
    with open(meta_path, "w", encoding="utf-8") as fh:
        fh.write("\t".join(header) + "\n")
        for r in rows:
            fh.write("\t".join(str(v) for v in r) + "\n")

    station_ids = [r[0] for r in rows]
    times = pd.date_range("2026-01-05 00:00", periods=288, freq="5min")
    with gzip.open(station_path, "wt", encoding="utf-8") as fh:
        for t in times:
            for s in station_ids:
                fh.write(
                    f"{t.strftime('%m/%d/%Y %H:%M:%S')},{s},7,405,N,ML,0.5,50,100,600,0.05,65"
                    + ",0" * 40 + "\n"
                )

    incidents = [
        # id, cc, num, timestamp, desc, location, area, zoom, tb, lat, lon, district, county, city, fwy, dir, state_pm, abs_pm, severity, duration
        ["1001", "1125", "1", "01/05/2026 08:10:00", "SYNTHETIC collision, with comma", "SYNTHETIC", "LA", "", "", "", "", "7", "37", "", "405", "N", "31.0", "54.77", "1", "25"],
        ["1002", "1125", "2", "01/05/2026 09:00:00", "SYNTHETIC other freeway", "SYNTHETIC", "LA", "", "", "", "", "7", "37", "", "10", "E", "30.0", "55.00", "1", "10"],
    ]
    with open(incident_path, "w", encoding="utf-8", newline="") as fh:
        import csv
        csv.writer(fh).writerows(incidents)

    return {"meta": meta_path, "station": station_path, "incidents": incident_path}
