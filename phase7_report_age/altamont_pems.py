"""Phase 7 Part D + Extra Checks D18-D20: Altamont Pass PeMS sensor audit.

Audits the Mountain House commute corridor (I-205 -> I-580 over Altamont Pass)
across Caltrans PeMS District 10 (San Joaquin County) and District 4 (Alameda
County), reusing phase1_pems/pems_loader.py and the exact same live-sensor rule
as phase1_pems/corridor_audit.py.

Dates (checked before downloading):
- Primary normal week: Mon Dec 7 – Fri Dec 11, 2026
- Second normal week (D19): Mon Dec 14 – Fri Dec 18, 2026
- Weekend (D19): Sat Dec 5 – Sun Dec 6, 2026
"""

from __future__ import annotations

import gzip
import json
from pathlib import Path
import sys
from typing import Any

import numpy as np
import pandas as pd

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "phase1_pems"))
import pems_loader as pl  # noqa: E402

RAW_DIR = REPO_ROOT / "data" / "raw" / "pems_altamont"
OUT_JSON = REPO_ROOT / "results" / "phase7" / "altamont_pems_audit.json"
LA_COMP_CSV = REPO_ROOT / "results" / "phase1_multicorridor" / "comparison.csv"

WEEK1 = ["2026_12_07", "2026_12_08", "2026_12_09", "2026_12_10", "2026_12_11"]
WEEK2 = ["2026_12_14", "2026_12_15", "2026_12_16", "2026_12_17", "2026_12_18"]
WEEKEND = ["2026_12_05", "2026_12_06"]

# Route bounding boxes (Mountain House -> Tracy -> Altamont Pass -> Livermore/Dublin)
# Verified against Caltrans Abs_PM:
#   I-205 San Joaquin (D10): county line (Tracy/I-580 split) ~ Abs_PM 0.0 to I-5 ~ 13.0
#   I-580 San Joaquin (D10) + Alameda (D4): ~ Abs_PM 0.0 (Livermore/Dublin ~ 18-32) to ~ 70.0
# We filter by county + lat/lon corridor bbox around Mountain House–Tracy–Livermore–Dublin
# so we cleanly cover I-205 + I-580 Altamont Pass without unrelated segments.
LAT_MIN, LAT_MAX = 37.65, 37.80
LON_MIN, LON_MAX = -121.95, -121.25  # Dublin/I-680 (-121.93) to I-5 junction (-121.30)


def _read_5min_core(path: Path) -> pd.DataFrame:
    """Read the 12 core columns of a PeMS 5-minute station file (.txt.gz)."""
    cols = list(range(12))
    names = pl.STATION_5MIN_CORE_COLUMNS
    with gzip.open(path, "rt") as fh:
        df = pd.read_csv(fh, header=None, usecols=cols, names=names, low_memory=False)
    df["station"] = pd.to_numeric(df["station"], errors="coerce").astype("Int64")
    df["pct_observed"] = pd.to_numeric(df["pct_observed"], errors="coerce")
    df["avg_speed"] = pd.to_numeric(df["avg_speed"], errors="coerce")
    df["total_flow"] = pd.to_numeric(df["total_flow"], errors="coerce")
    df["timestamp"] = pd.to_datetime(df["timestamp"], format="%m/%d/%Y %H:%M:%S", errors="coerce")
    return df


def _load_corridor_meta() -> pd.DataFrame:
    """Load D4 + D10 mainline stations along I-205 & I-580 (Mountain House to Dublin)."""
    xml_path = RAW_DIR / "vds_config.xml"
    meta = pl._load_vds_config_xml(xml_path)
    meta["Latitude"] = pd.to_numeric(meta["Latitude"], errors="coerce")
    meta["Longitude"] = pd.to_numeric(meta["Longitude"], errors="coerce")
    keep = (
        meta["District"].astype(str).isin(["4", "10"])
        & meta["Fwy"].isin([205, 580])
        & (meta["Type"] == pl.MAINLINE)
        & meta["Dir"].isin(["E", "W"])
        & meta["Abs_PM"].notna()
        & meta["Latitude"].between(LAT_MIN, LAT_MAX)
        & meta["Longitude"].between(LON_MIN, LON_MAX)
    )
    out = meta.loc[keep].copy()
    # Order west -> east by longitude for unified I-580 + I-205 strip
    out = out.sort_values(["Dir", "Longitude", "ID"]).reset_index(drop=True)
    return out


def _audit_period(
    meta: pd.DataFrame,
    dates: list[str],
    label: str,
    pct_thresholds: tuple[float, ...] = (50.0, 75.0, 100.0),
) -> dict[str, Any]:
    frames = []
    for d in dates:
        for dist in ("d04", "d10"):
            p = RAW_DIR / f"{dist}_text_station_5min_{d}.txt.gz"
            if p.exists():
                sub = _read_5min_core(p)
                sub = sub[sub["station"].isin(meta["ID"])]
                sub["date"] = d
                frames.append(sub)
    df = pd.concat(frames, ignore_index=True)

    # Per-station stats
    st_rows = []
    for r in meta.itertuples(index=False):
        s_df = df[df["station"] == r.ID]
        n_rows = len(s_df)
        mean_obs = float(s_df["pct_observed"].mean()) if n_rows > 0 else 0.0
        obs_by_thr = {}
        live_by_thr = {}
        for thr in pct_thresholds:
            frac = float((s_df["pct_observed"] >= thr).mean()) if n_rows > 0 else 0.0
            obs_by_thr[str(int(thr))] = round(100.0 * frac, 2)
            live_by_thr[str(int(thr))] = bool(frac >= 0.80)
        st_rows.append({
            "id": int(r.ID),
            "district": str(r.District),
            "fwy": int(r.Fwy),
            "dir": str(r.Dir),
            "abs_pm": round(float(r.Abs_PM), 3),
            "lat": round(float(r.Latitude), 5),
            "lon": round(float(r.Longitude), 5),
            "name": str(r.Name),
            "n_rows": int(n_rows),
            "mean_pct_observed": round(mean_obs, 2),
            "pct_imputed": round(100.0 - mean_obs, 2),
            "cell_share_ge_thr": obs_by_thr,
            "live_at_thr": live_by_thr,
        })

    # Per-direction summary (by threshold + gap analysis using haversine along sorted stations)
    def _hav_km(lat1, lon1, lat2, lon2):
        r = 6371.0
        p1, p2 = np.radians(lat1), np.radians(lat2)
        dp, dl = np.radians(lat2 - lat1), np.radians(lon2 - lon1)
        a = np.sin(dp / 2) ** 2 + np.cos(p1) * np.cos(p2) * np.sin(dl / 2) ** 2
        return float(2 * r * np.arcsin(np.sqrt(a)))

    by_dir = {}
    for direction in ("W", "E"):
        sr = [x for x in st_rows if x["dir"] == direction]
        by_thr = {}
        for thr in pct_thresholds:
            tk = str(int(thr))
            gaps = []
            n_live_tot = 0
            # Compute gaps SEPARATELY along each freeway (I-205, I-580) by Abs_PM
            # so parallel highways are never connected across space.
            for fwy_num in (205, 580):
                live_f = sorted(
                    [x for x in sr if x["fwy"] == fwy_num and x["live_at_thr"][tk]],
                    key=lambda x: x["abs_pm"],
                )
                n_live_tot += len(live_f)
                for a, b in zip(live_f[:-1], live_f[1:]):
                    g_mi = abs(float(b["abs_pm"]) - float(a["abs_pm"]))
                    g_km = g_mi * 1.609344
                    gaps.append({
                        "from_id": a["id"], "from_fwy": a["fwy"], "from_pm": a["abs_pm"], "from_name": a["name"],
                        "to_id": b["id"], "to_fwy": b["fwy"], "to_pm": b["abs_pm"], "to_name": b["name"],
                        "gap_km": round(g_km, 2), "gap_mi": round(g_mi, 2),
                    })
            gaps_sorted = sorted(gaps, key=lambda g: g["gap_km"], reverse=True)
            by_thr[tk] = {
                "n_stations_total": len(sr),
                "n_live_stations": n_live_tot,
                "live_station_share_pct": round(100.0 * n_live_tot / max(len(sr), 1), 1),
                "max_gap_km": gaps_sorted[0]["gap_km"] if gaps_sorted else None,
                "max_gap_mi": gaps_sorted[0]["gap_mi"] if gaps_sorted else None,
                "median_gap_km": round(float(np.median([g["gap_km"] for g in gaps])), 2) if gaps else None,
                "top5_gaps": gaps_sorted[:5],
            }
        # Split by freeway/district for clarity
        by_seg = {}
        for seg_name, pred in [
            ("D10_I205", lambda x: x["district"] == "10" and x["fwy"] == 205),
            ("D10_I580", lambda x: x["district"] == "10" and x["fwy"] == 580),
            ("D4_I580", lambda x: x["district"] == "4" and x["fwy"] == 580),
        ]:
            sub = [x for x in sr if pred(x)]
            if sub:
                by_seg[seg_name] = {
                    "n_stations": len(sub),
                    "mean_pct_observed": round(float(np.mean([x["mean_pct_observed"] for x in sub])), 2),
                    "live_50_count": sum(1 for x in sub if x["live_at_thr"]["50"]),
                }
        by_dir[direction] = {
            "n_stations": len(sr),
            "mean_pct_observed_all": round(float(np.mean([x["mean_pct_observed"] for x in sr])), 2) if sr else 0.0,
            "by_threshold": by_thr,
            "by_segment": by_seg,
        }

    # Morning WB (05:00-10:00) and evening EB (14:00-20:00) congestion onset on live stations (>=50% obs)
    onset = {"WB_morning": [], "EB_evening": []}
    for d in dates:
        for tag, direction, h0, h1 in [("WB_morning", "W", 5, 10), ("EB_evening", "E", 14, 20)]:
            live_ids = {x["id"] for x in st_rows if x["dir"] == direction and x["live_at_thr"]["50"]}
            sub = df[(df["date"] == d) & (df["station"].isin(live_ids)) & (df["pct_observed"] >= 50.0)].copy()
            sub["hour"] = sub["timestamp"].dt.hour
            sub = sub[(sub["hour"] >= h0) & (sub["hour"] < h1)]
            slow = sub[sub["avg_speed"] < 40.0]  # < 40 mph (~64 km/h)
            if len(slow) > 0:
                first = slow.sort_values("timestamp").iloc[0]
                st_info = next((x for x in st_rows if x["id"] == int(first["station"])), None)
                onset[tag].append({
                    "date": d,
                    "first_slow_time": str(first["timestamp"].strftime("%H:%M")),
                    "station": int(first["station"]),
                    "fwy": st_info["fwy"] if st_info else None,
                    "abs_pm": st_info["abs_pm"] if st_info else None,
                    "name": st_info["name"] if st_info else "",
                    "speed_mph": round(float(first["avg_speed"]), 1),
                    "n_slow_cells": int(len(slow)),
                })
            else:
                onset[tag].append({"date": d, "first_slow_time": None, "n_slow_cells": 0})

    return {
        "label": label,
        "dates": dates,
        "n_stations_total": len(st_rows),
        "mean_pct_observed_overall": round(float(np.mean([x["mean_pct_observed"] for x in st_rows])), 2) if st_rows else 0.0,
        "by_direction": by_dir,
        "congestion_onset": onset,
        "stations": st_rows,
    }


def main() -> None:
    meta = _load_corridor_meta()
    print(f"[altamont] Found {len(meta)} mainline stations along I-205 / I-580 (Mountain House to Dublin).")
    print(meta.groupby(["District", "Fwy", "Dir"]).size())

    res_w1 = _audit_period(meta, WEEK1, "Week 1 (Mon Dec 7 - Fri Dec 11, 2026)")
    res_w2 = _audit_period(meta, WEEK2, "Week 2 (Mon Dec 14 - Fri Dec 18, 2026)")
    res_we = _audit_period(meta, WEEKEND, "Weekend (Sat Dec 5 - Sun Dec 6, 2026)")

    la_comp = []
    if LA_COMP_CSV.exists():
        la_comp = pd.read_csv(LA_COMP_CSV).to_dict(orient="records")

    out = {
        "corridor": "Mountain House commute: I-205 (D10) -> I-580 Altamont Pass (D10 + D4) to Dublin",
        "note": "5-minute PeMS data is too slow to resolve individual stop-and-go waves; this audit reports sensor coverage only.",
        "bbox": {"lat": [LAT_MIN, LAT_MAX], "lon": [LON_MIN, LON_MAX]},
        "primary_week": res_w1,
        "second_week_extra_d19": res_w2,
        "weekend_extra_d19": res_we,
        "la_comparison_ref": la_comp,
    }
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    OUT_JSON.write_text(json.dumps(out, indent=2) + "\n")

    for tag, r in [("W1", res_w1), ("W2", res_w2), ("WE", res_we)]:
        print(f"\n[{tag}] overall mean % observed = {r['mean_pct_observed_overall']:.1f}% ({r['n_stations_total']} stations)")
        for d in ("W", "E"):
            bd = r["by_direction"][d]
            t50 = bd["by_threshold"]["50"]
            t75 = bd["by_threshold"]["75"]
            t100 = bd["by_threshold"]["100"]
            print(f"  {d}B: obs={bd['mean_pct_observed_all']:.1f}% | live@50={t50['n_live_stations']}/{t50['n_stations_total']} ({t50['live_station_share_pct']:.1f}%, max_gap={t50['max_gap_mi']} mi) | live@75={t75['n_live_stations']} | live@100={t100['n_live_stations']}")
            print(f"       segments: {bd['by_segment']}")
    print(f"\nSaved {OUT_JSON.name} ({OUT_JSON.stat().st_size/1024:.1f} KB).")


if __name__ == "__main__":
    main()
