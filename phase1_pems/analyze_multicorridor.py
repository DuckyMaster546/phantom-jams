"""
Real Nov-Dec 2026 multi-corridor PeMS audit: I-10, I-210 and US-101 next to I-405.

Reads the five downloaded weekday snapshots (2026-11-17, 2026-11-18, 2026-12-01,
2026-12-02, 2026-12-09) for District 7 and District 12 plus vds_config.xml, and
applies the existing live-sensor rule and direction-aware wave detector to each
corridor and direction (see corridor_audit.py for the rule and the E/W mapping).

Outputs in results/phase1_multicorridor/:
  summary.csv                     one row per corridor, day and direction
  comparison.csv                  one row per corridor and direction, over 5 days
  waves.csv                       live-station components touching >= 3 stations
  station_health.csv              per-station daily mean % observed
  us101_by_county.csv             US-101 health split into LA and Ventura counties
  pct_observed_heatmap.png        mean % observed (all stations) by day
  live_station_share_heatmap.png  share of stations kept as live, by day
  live_speed_heatmaps_2026_12_02.png  live-only speed heatmaps, 2026-12-02
"""

from __future__ import annotations

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.dates as mdates  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import corridor_audit as ca  # noqa: E402
import pems_loader as pl  # noqa: E402
import wave_detector as wd  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parent.parent
RAW_DIR = REPO_ROOT / "data" / "raw"
OUT_DIR = REPO_ROOT / "results" / "phase1_multicorridor"
PLOT_DATE = "2026_12_02"

COUNTY_NAMES = {"37": "Los Angeles", "59": "Orange", "111": "Ventura", "71": "San Bernardino"}


def _edges(times: pd.DatetimeIndex, postmiles: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    if len(postmiles) > 1:
        mids = (postmiles[:-1] + postmiles[1:]) / 2.0
        y = np.concatenate([[postmiles[0] - (mids[0] - postmiles[0])], mids,
                            [postmiles[-1] + (postmiles[-1] - mids[-1])]])
    else:
        y = np.array([postmiles[0] - 0.25, postmiles[0] + 0.25])
    x = np.concatenate([times.values, [(times[-1] + pd.Timedelta(minutes=5)).to_datetime64()]])
    return x, y


def plot_matrix(table: pd.DataFrame, title: str, cbar_label: str, out_path: Path, fmt: str) -> None:
    fig, ax = plt.subplots(figsize=(8.6, 0.48 * len(table) + 1.8))
    values = table.to_numpy(dtype=float)
    im = ax.imshow(values, cmap="YlGnBu", vmin=0, vmax=100, aspect="auto")
    ax.set_xticks(range(table.shape[1]))
    ax.set_xticklabels([c.replace("_", "-") for c in table.columns], fontsize=9)
    ax.set_yticks(range(table.shape[0]))
    ax.set_yticklabels(table.index, fontsize=9)
    for i in range(values.shape[0]):
        for j in range(values.shape[1]):
            v = values[i, j]
            txt = "n/a" if not np.isfinite(v) else fmt.format(v)
            ax.text(j, i, txt, ha="center", va="center", fontsize=8.5,
                    color="white" if np.isfinite(v) and v > 55 else "black")
    cbar = fig.colorbar(im, ax=ax, fraction=0.04, pad=0.02)
    cbar.set_label(cbar_label)
    ax.set_title(title, fontsize=11, fontweight="bold", loc="left")
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def plot_speed_panels(panels: list[tuple[str, pl.SpeedGrid | None, pd.DataFrame, str]], date_label: str,
                      out_path: Path) -> None:
    n = len(panels)
    fig, axes = plt.subplots(n, 1, figsize=(13.5, 2.9 * n), sharex=True, gridspec_kw={"hspace": 0.45})
    cmap = plt.get_cmap("RdYlGn").copy()
    cmap.set_bad("lightgrey")
    mesh = None
    for ax, (title, grid, waves, note) in zip(np.atleast_1d(axes), panels):
        if grid is None:
            ax.text(0.5, 0.5, note, ha="center", va="center", transform=ax.transAxes, fontsize=10)
            ax.set_title(title, fontsize=10, fontweight="bold", loc="left")
            ax.set_xticks([])
            ax.set_yticks([])
            continue
        x, y = _edges(grid.speed_kmh.index, grid.postmiles)
        mesh = ax.pcolormesh(x, y, np.ma.masked_invalid(grid.speed_kmh.to_numpy(dtype=float)).T,
                             cmap=cmap, vmin=0, vmax=110, shading="flat")
        if len(waves):
            for _, w in waves.iterrows():
                if w["status"] in ("candidate_phantom", "incident_linked", "stationary", "downstream"):
                    color = {"candidate_phantom": "blue", "incident_linked": "purple"}.get(w["status"], "#111111")
                    xs = [pd.Timestamp(w["start_time"]), pd.Timestamp(w["end_time"]) - pd.Timedelta(minutes=5)]
                    ax.plot(xs, [w["fit_start_pm"], w["fit_end_pm"]], color=color, lw=2.0,
                            ls="-" if w["status"] == "candidate_phantom" else "--")
                    ax.annotate(f"{w['status']}: {w['upstream_speed_kmh']:.2f} km/h",
                                (xs[1], w["fit_end_pm"]), textcoords="offset points", xytext=(5, 0),
                                fontsize=8, color=color,
                                bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=color, alpha=0.85))
        ax.set_title(title, fontsize=10, fontweight="bold", loc="left")
        ax.set_ylabel("Abs PM (mi)")
        ax.xaxis.set_major_formatter(mdates.DateFormatter("%H:%M"))
        ax.xaxis.set_major_locator(mdates.HourLocator(byhour=[0, 3, 6, 9, 12, 15, 18, 21]))
    np.atleast_1d(axes)[-1].set_xlabel(f"Local time on {date_label} (PST)")
    if mesh is not None:
        cbar = fig.colorbar(mesh, ax=list(np.atleast_1d(axes)), pad=0.015, fraction=0.02, aspect=40)
        cbar.set_label("Speed on live cells (km/h)")
    fig.suptitle(f"Live-only stations (>=50% observed): District 7 I-10, I-210, US-101 and District 12 I-405, {date_label}",
                 fontsize=12, fontweight="bold")
    fig.savefig(out_path, dpi=140, bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    meta = pl.load_metadata(RAW_DIR / "vds_config.xml")
    cfg = wd.DetectorConfig()

    summary_rows: list[dict] = []
    wave_frames: list[pd.DataFrame] = []
    station_rows: list[dict] = []
    county_rows: list[dict] = []
    plot_panels: dict[tuple[str, str], tuple[pl.SpeedGrid | None, pd.DataFrame]] = {}

    day_cache: dict[tuple[str, str], pd.DataFrame] = {}

    def day_data(file_district: str, date: str) -> pd.DataFrame:
        key = (file_district, date)
        if key not in day_cache:
            day_cache[key] = pl.load_station_5min([RAW_DIR / f"d{file_district}_text_station_5min_{date}.txt.gz"])
        return day_cache[key]

    for date in ca.DATES:
        date_iso = date.replace("_", "-")
        for corridor in ca.CORRIDORS:
            data_all = day_data(corridor.file_district, date)
            for direction in corridor.directions:
                stations = ca.select_corridor_stations(meta, corridor, direction)
                data = data_all[data_all["station"].isin(set(int(s) for s in stations["ID"]))]
                row, waves_big, live = ca.audit_corridor_day(data, stations, corridor, direction, date_iso, cfg)
                summary_rows.append(row)
                if len(waves_big):
                    wave_frames.append(waves_big)

                raw = pl.build_speed_grid(data, stations, direction, min_pct_observed=None)
                st_mean = raw.pct_observed.fillna(0.0).mean(axis=0)
                lookup = stations.set_index("ID")
                for sid, val in st_mean.items():
                    station_rows.append({
                        "corridor": corridor.key,
                        "date": date_iso,
                        "direction": ca.direction_label(direction),
                        "station": int(sid),
                        "abs_pm": round(float(lookup.loc[sid, "Abs_PM"]), 3),
                        "county": COUNTY_NAMES.get(str(lookup.loc[sid, "County"]), str(lookup.loc[sid, "County"])),
                        "name": lookup.loc[sid, "Name"],
                        "mean_pct_observed": round(float(val), 2),
                        "live50": bool(val >= ca.LIVE_MIN_PCT_OBSERVED),
                    })

                if corridor.key == "D7_US101":
                    for county_id, county_name in ((ca.LA_COUNTY_ID, "Los Angeles"), (ca.VENTURA_COUNTY_ID, "Ventura")):
                        sub_st = stations[stations["County"].astype(str) == county_id].reset_index(drop=True)
                        if sub_st.empty:
                            continue
                        sub = ca.Corridor(f"D7_US101_{county_name.replace(' ', '_')}_County", county_name, "7", "07",
                                          101, corridor.directions)
                        crow, _, _ = ca.audit_corridor_day(
                            data[data["station"].isin(set(int(s) for s in sub_st["ID"]))], sub_st, sub, direction,
                            date_iso, cfg)
                        crow["county"] = county_name
                        county_rows.append(crow)

                if date == PLOT_DATE:
                    plot_panels[(corridor.key, direction)] = (live, waves_big)

    summary = pd.DataFrame(summary_rows)
    summary.to_csv(OUT_DIR / "summary.csv", index=False)
    comparison = ca.build_comparison(summary)
    comparison.to_csv(OUT_DIR / "comparison.csv", index=False)
    waves = pd.concat(wave_frames, ignore_index=True) if wave_frames else pd.DataFrame()
    waves.to_csv(OUT_DIR / "waves.csv", index=False)
    pd.DataFrame(station_rows).to_csv(OUT_DIR / "station_health.csv", index=False)
    county = pd.DataFrame(county_rows)
    cols = ["county"] + [c for c in county.columns if c != "county"]
    county[cols].to_csv(OUT_DIR / "us101_by_county.csv", index=False)

    # Heatmaps
    summary = summary.assign(row_label=summary["corridor"] + " " + summary["direction"])
    order = list(dict.fromkeys(summary["row_label"]))
    obs = summary.pivot(index="row_label", columns="date", values="mean_pct_observed_all").loc[order]
    share = summary.assign(share=100.0 * summary["n_stations_used"] / summary["n_stations_total"])
    share = share.pivot(index="row_label", columns="date", values="share").loc[order]
    plot_matrix(obs, "Mean % observed, all mainline stations (0 = imputed)", "Mean % observed",
                OUT_DIR / "pct_observed_heatmap.png", "{:.1f}")
    plot_matrix(share, "Share of mainline stations kept as live (>=50% observed rule)", "% of stations kept",
                OUT_DIR / "live_station_share_heatmap.png", "{:.0f}")

    panels = []
    for corridor in ca.CORRIDORS:
        if corridor.key == "D7_I405_Sepulveda_Pass":
            continue
        for direction in corridor.directions:
            live, waves_big = plot_panels[(corridor.key, direction)]
            label = ca.direction_label(direction)
            if live is None:
                panels.append((f"{corridor.label} {label}", None, pd.DataFrame(), "No live stations"))
                continue
            title = (f"{corridor.label} {label}: {len(live.stations)} live stations, "
                     f"Abs PM {live.postmiles.min():.2f}-{live.postmiles.max():.2f}")
            panels.append((title, live, waves_big, ""))
    plot_speed_panels(panels, PLOT_DATE.replace("_", "-"), OUT_DIR / "live_speed_heatmaps_2026_12_02.png")

    pd.set_option("display.width", 250)
    pd.set_option("display.max_columns", 40)
    print(summary.drop(columns=["row_label"]).to_string(index=False))
    print()
    print(comparison.to_string(index=False))
    print()
    print(county[cols].to_string(index=False))
    if len(waves):
        show = ["corridor", "date", "direction", "start_time", "end_time", "duration_min", "n_stations",
                "pm_min", "pm_max", "upstream_speed_kmh", "r_squared", "status"]
        print()
        print(waves[waves["status"] != "too_small_or_irregular"][show].to_string(index=False))


if __name__ == "__main__":
    main()
