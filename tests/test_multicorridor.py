"""Unit tests for the Phase 1 multi-corridor audit (synthetic fixtures only).

These tests never read data/raw, which is git-ignored and absent in CI.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pandas as pd
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "phase1_pems"))

import corridor_audit as ca  # noqa: E402
import pems_loader as pl  # noqa: E402


def make_meta() -> pd.DataFrame:
    rows = []
    sid = 1000

    def add(district, fwy, direction, pms, county="37", lane_type="ML"):
        nonlocal sid
        for pm in pms:
            sid += 1
            rows.append({
                "ID": sid, "Fwy": fwy, "Dir": direction, "District": district, "County": county,
                "Abs_PM": pm, "State_PM": pm, "Type": lane_type, "Name": f"SYNTHETIC {sid}",
            })

    add("7", 10, "E", np.arange(1.0, 13.0))
    add("7", 10, "W", np.arange(1.0, 13.0))
    add("8", 10, "E", np.arange(50.0, 55.0))          # other district, must be excluded
    add("7", 10, "E", [3.5], lane_type="OR")           # ramp, must be excluded
    add("7", 210, "E", np.arange(2.0, 10.0))
    add("7", 210, "W", np.arange(2.0, 10.0))
    add("7", 101, "N", np.arange(1.0, 9.0))
    add("7", 101, "S", np.arange(1.0, 9.0))
    add("7", 405, "N", [40.0, 53.3, 55.0, 60.0, 63.2, 70.0])
    add("7", 405, "S", [40.0, 53.3, 55.0, 60.0, 63.2, 70.0])
    add("12", 405, "N", [0.5, 5.0, 11.0, 20.0])
    add("7", 405, "N", [24.5])                         # D7 station inside the D12 window
    meta = pd.DataFrame(rows)
    meta["ID"] = meta["ID"].astype("Int64")
    meta["Fwy"] = meta["Fwy"].astype("Int64")
    return meta


def make_day(meta: pd.DataFrame, date: str, observed: dict[int, float], base_speed_mph: float = 65.0,
             slow: dict[int, list[tuple[str, str, float]]] | None = None) -> pd.DataFrame:
    """Synthetic 5-minute rows for every metadata station.

    observed maps station ID -> % observed (default 0). slow maps station ID to
    (start, end, speed mph) windows.
    """
    times = pd.date_range(f"{date} 00:00", periods=288, freq="5min")
    frames = []
    for _, st in meta.iterrows():
        sid = int(st["ID"])
        speed = np.full(len(times), base_speed_mph)
        for start, end, v in (slow or {}).get(sid, []):
            mask = (times >= pd.Timestamp(f"{date} {start}")) & (times < pd.Timestamp(f"{date} {end}"))
            speed[mask] = v
        frames.append(pd.DataFrame({
            "timestamp": times,
            "station": sid,
            "district": int(st["District"]),
            "freeway": int(st["Fwy"]),
            "direction": st["Dir"],
            "lane_type": st["Type"],
            "station_length": 0.5,
            "samples": 100,
            "pct_observed": observed.get(sid, 0.0),
            "total_flow": 500.0,
            "avg_occupancy": 0.05,
            "avg_speed": speed,
        }))
    data = pd.concat(frames, ignore_index=True)
    data["speed_kmh"] = data["avg_speed"] * pl.MPH_TO_KMH
    return data


def corridor(key: str) -> ca.Corridor:
    return next(c for c in ca.CORRIDORS if c.key == key)


def test_corridor_config_covers_requested_freeways_and_both_directions():
    keys = {c.key for c in ca.CORRIDORS}
    assert {"D7_I10", "D7_I210", "D7_US101", "D7_I405_Sepulveda_Pass", "D12_I405_Orange_County"} <= keys
    assert corridor("D7_I10").directions == ("E", "W")
    assert corridor("D7_I210").directions == ("E", "W")
    assert corridor("D7_US101").directions == ("N", "S")
    assert ca.DATES == ["2026_11_17", "2026_11_18", "2026_12_01", "2026_12_02", "2026_12_09"]


def test_direction_mapping_for_east_west_traffic():
    assert ca.detector_direction("E") == "N"
    assert ca.detector_direction("W") == "S"
    assert ca.detector_direction("N") == "N"
    assert ca.detector_direction("S") == "S"
    assert ca.direction_label("E") == "EB" and ca.direction_label("W") == "WB"
    with pytest.raises(ValueError):
        ca.detector_direction("X")


def test_select_corridor_stations_filters_district_type_and_sorts():
    meta = make_meta()
    eb = ca.select_corridor_stations(meta, corridor("D7_I10"), "E")
    assert len(eb) == 12
    assert set(eb["District"]) == {"7"}
    assert set(eb["Type"]) == {"ML"}
    assert list(eb["Abs_PM"]) == sorted(eb["Abs_PM"])
    with pytest.raises(ValueError):
        ca.select_corridor_stations(meta, corridor("D7_I10"), "N")


def test_i405_windows_match_existing_analysis():
    meta = make_meta()
    sep = ca.select_corridor_stations(meta, corridor("D7_I405_Sepulveda_Pass"), "N")
    assert list(sep["Abs_PM"]) == [53.3, 55.0, 60.0, 63.2]
    d12 = ca.select_corridor_stations(meta, corridor("D12_I405_Orange_County"), "N")
    # Existing D12 selection keeps the District 7 station at Abs PM 24.5.
    assert list(d12["Abs_PM"]) == [0.5, 5.0, 11.0, 20.0, 24.5]
    via_loader = pl.select_corridor_stations(meta, "N", pm_min=0.0, pm_max=25.0)
    assert list(d12["ID"]) == list(via_loader["ID"])


def test_offline_corridor_records_health_and_skips_detector():
    meta = make_meta()
    st = ca.select_corridor_stations(meta, corridor("D7_US101"), "N")
    data = make_day(meta, "2026-11-17", observed={}, slow={int(s): [("08:00", "09:00", 15.0)] for s in st["ID"]})
    row, waves, live = ca.audit_corridor_day(data, st, corridor("D7_US101"), "N", "2026-11-17")
    assert row["sensors_live"] is False
    assert row["n_stations_used"] == 0
    assert row["imputed_cells_pct_all"] == 100.0
    assert row["filter_mode"] == "offline_no_live_stations_detector_not_run"
    assert np.isnan(row["n_candidate_upstream"])
    assert np.isnan(row["n_components_total"])
    assert live is None and waves.empty


def test_live_rule_keeps_only_observed_stations():
    meta = make_meta()
    st = ca.select_corridor_stations(meta, corridor("D7_I210"), "E")
    ids = [int(s) for s in st["ID"]]
    observed = {ids[0]: 100.0, ids[1]: 60.0, ids[2]: 25.0}  # 25% is below the 50% rule
    data = make_day(meta, "2026-11-17", observed)
    row, _, live = ca.audit_corridor_day(data, st, corridor("D7_I210"), "E", "2026-11-17")
    assert row["sensors_live"] is True
    assert row["n_stations_used"] == 2
    assert row["n_stations_live50"] == 2
    assert row["n_stations_any_obs"] == 3
    assert set(int(s) for s in live.stations["ID"]) == {ids[0], ids[1]}
    assert row["filter_mode"] == "live_only_pct_obs>=50_fewer_than_3_stations"
    assert row["imputed_cells_pct_used"] == 0.0


def _backward_wave_day(meta, direction, observed_value=100.0):
    """Paint a slowdown that moves toward increasing postmile over time.

    For westbound traffic that is upstream (backward); for eastbound it is downstream.
    """
    st = ca.select_corridor_stations(meta, corridor("D7_I10"), direction)
    ids = [int(s) for s in st["ID"]]
    slow = {}
    for k, sid in enumerate(ids[:8]):
        start = pd.Timestamp("2026-11-18 07:00") + pd.Timedelta(minutes=5 * k)
        slow[sid] = [(start.strftime("%H:%M"), (start + pd.Timedelta(minutes=20)).strftime("%H:%M"), 15.0)]
    data = make_day(meta, "2026-11-18", {sid: observed_value for sid in ids}, slow=slow)
    return st, data


def test_westbound_backward_wave_is_upstream_candidate():
    meta = make_meta()
    st, data = _backward_wave_day(meta, "W")
    row, waves, _ = ca.audit_corridor_day(data, st, corridor("D7_I10"), "W", "2026-11-18")
    assert row["direction"] == "WB"
    assert row["n_candidate_upstream"] == 1
    speed = float(row["candidate_upstream_speeds_kmh"])
    # 1 mile per 5 minutes toward increasing postmile = 12 mph = 19.3 km/h, upstream for WB.
    assert -25.0 <= speed <= -10.0
    assert set(waves["direction"]) == {"WB"}


def test_eastbound_same_pattern_is_not_upstream():
    meta = make_meta()
    st, data = _backward_wave_day(meta, "E")
    row, waves, _ = ca.audit_corridor_day(data, st, corridor("D7_I10"), "E", "2026-11-18")
    assert row["direction"] == "EB"
    assert row["n_candidate_upstream"] == 0
    assert row["n_downstream"] == 1
    assert (waves["upstream_speed_kmh"] > 0).all()


def test_imputed_wave_on_offline_stations_is_not_counted():
    meta = make_meta()
    st, data = _backward_wave_day(meta, "W", observed_value=0.0)
    row, waves, live = ca.audit_corridor_day(data, st, corridor("D7_I10"), "W", "2026-11-18")
    assert row["sensors_live"] is False
    assert np.isnan(row["n_candidate_upstream"])
    assert waves.empty and live is None


def test_comparison_aggregates_days_and_marks_offline():
    meta = make_meta()
    rows = []
    us101 = corridor("D7_US101")
    st = ca.select_corridor_stations(meta, us101, "S")
    for date in ("2026-11-17", "2026-11-18"):
        row, _, _ = ca.audit_corridor_day(make_day(meta, date, {}), st, us101, "S", date)
        rows.append(row)
    i10 = corridor("D7_I10")
    st10 = ca.select_corridor_stations(meta, i10, "W")
    ids = [int(s) for s in st10["ID"]]
    for date, obs in (("2026-11-17", 100.0), ("2026-11-18", 80.0)):
        row, _, _ = ca.audit_corridor_day(make_day(meta, date, {s: obs for s in ids}), st10, i10, "W", date)
        rows.append(row)
    comp = ca.build_comparison(pd.DataFrame(rows))
    off = comp[(comp["corridor"] == "D7_US101")].iloc[0]
    assert off["status"] == "offline_all_days"
    assert off["n_days_live"] == 0
    assert pd.isna(off["n_candidate_upstream"])
    live = comp[comp["corridor"] == "D7_I10"].iloc[0]
    assert live["status"] == "live"
    assert live["direction"] == "WB"
    assert live["n_stations_used"] == "12"
    assert live["mean_pct_observed_used"] == "80.00-100.00"
    assert live["n_candidate_upstream"] == 0
