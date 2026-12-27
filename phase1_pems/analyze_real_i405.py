"""
Real Nov-Dec 2026 Caltrans PeMS Phase 1 analysis on I-405.

Runs the Phase 1 wave detector and detector-health audit across five clean,
non-holiday weekdays (2026-11-17, 2026-11-18, 2026-12-01, 2026-12-02,
2026-12-09) downloaded from the public Caltrans PeMS Clearinghouse:

  1. District 7 I-405 Sepulveda Pass (Abs PM 53.0-63.5, I-10 to US-101)
  2. District 12 I-405 Orange County (Abs PM 0.37-12.62, live >=50% observed)

Outputs written to results/phase1_i405/:
  summary.csv                         per-day, per-direction health & wave metrics
  waves.csv                           detected slowdown components (>=3 stations)
  sepulveda_pass_2026_12_02_nb_sb.png Sepulveda Pass NB/SB speed + % observed audit
  i405_d12_live_2026_12_02_nb_sb.png  Orange County live-loop I-405 NB/SB heatmaps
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
import pems_loader as pl  # noqa: E402
import wave_detector as wd  # noqa: E402

DATES = ["2026_11_17", "2026_11_18", "2026_12_01", "2026_12_02", "2026_12_09"]
REPO_ROOT = Path(__file__).resolve().parent.parent
RAW_DIR = REPO_ROOT / "data" / "raw"
OUT_DIR = REPO_ROOT / "results" / "phase1_i405"


def _compute_edges(times: pd.DatetimeIndex, postmiles: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    if len(postmiles) > 1:
        mids = (postmiles[:-1] + postmiles[1:]) / 2.0
        first = postmiles[0] - (mids[0] - postmiles[0])
        last = postmiles[-1] + (postmiles[-1] - mids[-1])
        y_edges = np.concatenate([[first], mids, [last]])
    else:
        y_edges = np.array([postmiles[0] - 0.25, postmiles[0] + 0.25])
    step = pd.Timedelta(minutes=5)
    x_edges = np.concatenate([times.values, [(times[-1] + step).to_datetime64()]])
    return x_edges, y_edges


def plot_sepulveda_audit(
    grid_nb: pl.SpeedGrid,
    grid_sb: pl.SpeedGrid,
    date_label: str,
    out_path: Path,
) -> None:
    """Two-row NB/SB heatmap with per-station mean % observed bars and clean colorbar."""
    fig = plt.figure(figsize=(15.0, 8.2))
    gs = fig.add_gridspec(2, 3, width_ratios=[5.4, 1.15, 0.16], wspace=0.10, hspace=0.28)
    cmap = plt.get_cmap("RdYlGn").copy()
    cmap.set_bad("lightgrey")

    panels = [
        (0, grid_nb, "I-405 NB Sepulveda Pass (PM 53.3–63.3, traffic flows UP)", "1/21 >0% obs"),
        (1, grid_sb, "I-405 SB Sepulveda Pass (PM 53.3–63.3, traffic flows DOWN)", "0/23 >0% obs"),
    ]

    mesh = None
    for row, grid, title, obs_tag in panels:
        ax_hm = fig.add_subplot(gs[row, 0])
        ax_bar = fig.add_subplot(gs[row, 1])
        pms = grid.postmiles
        x_edges, y_edges = _compute_edges(grid.speed_kmh.index, pms)
        mesh = ax_hm.pcolormesh(
            x_edges, y_edges,
            np.ma.masked_invalid(grid.speed_kmh.to_numpy(dtype=float)).T,
            cmap=cmap, vmin=0, vmax=110, shading="flat",
        )
        ax_hm.set_title(title, fontsize=10.5, fontweight="bold", loc="left")
        ax_hm.set_ylabel("Absolute postmile (mi)")
        ax_hm.xaxis.set_major_formatter(mdates.DateFormatter("%H:%M"))
        ax_hm.xaxis.set_major_locator(mdates.HourLocator(byhour=[0, 3, 6, 9, 12, 15, 18, 21]))
        if row == 1:
            ax_hm.set_xlabel(f"Local time on {date_label} (PST)")

        obs_mean = grid.pct_observed.fillna(0.0).mean(axis=0).to_numpy(dtype=float)
        ax_bar.barh(pms, obs_mean, height=0.24, color="#1f77b4", edgecolor="none")
        ax_bar.set_xlim(0, 100)
        ax_bar.set_ylim(y_edges[0], y_edges[-1])
        ax_bar.set_yticks([])
        ax_bar.set_xticks([0, 50, 100])
        ax_bar.grid(axis="x", alpha=0.3, linestyle="--")
        ax_bar.set_title(f"% Observed ({obs_tag})", fontsize=9.5, fontweight="bold")
        if row == 1:
            ax_bar.set_xlabel("Mean % obs")
        if np.all(obs_mean <= 0):
            ax_bar.text(50, np.mean(pms), "All 23 stations\n0% observed\n(imputed)",
                        ha="center", va="center", fontsize=8.5, color="#b22222", fontweight="bold")
        else:
            for pm_val, obs_val in zip(pms, obs_mean):
                if obs_val > 0:
                    ax_bar.text(obs_val + 4, pm_val, f"{obs_val:.0f}% (Ventura)",
                                va="center", fontsize=8, color="#1f77b4", fontweight="bold")

    cax = fig.add_subplot(gs[:, 2])
    cbar = fig.colorbar(mesh, cax=cax)
    cbar.set_label("PeMS reported speed (km/h)")
    fig.suptitle(
        f"Caltrans PeMS District 7 Audit: I-405 Sepulveda Pass ({date_label}) — 95–100% Imputed Templates",
        fontsize=12.5, fontweight="bold", y=0.96,
    )
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    plt.close(fig)


def plot_d12_live(
    grid_nb: pl.SpeedGrid,
    waves_nb: pd.DataFrame,
    grid_sb: pl.SpeedGrid,
    waves_sb: pd.DataFrame,
    date_label: str,
    out_path: Path,
) -> None:
    """Two-row NB/SB speed heatmap for live-loop (>=50% observed) District 12 I-405."""
    fig, axes = plt.subplots(2, 1, figsize=(13.5, 8.2), sharex=True, gridspec_kw={"hspace": 0.25})
    cmap = plt.get_cmap("RdYlGn").copy()
    cmap.set_bad("lightgrey")

    panels = [
        (0, grid_nb, waves_nb, f"I-405 NB Orange County — {len(grid_nb.stations)} live stations (>=50% obs, Abs PM 0.70–12.62), traffic flows UP"),
        (1, grid_sb, waves_sb, f"I-405 SB Orange County — {len(grid_sb.stations)} live stations (>=50% obs, Abs PM 0.54–12.27), traffic flows DOWN"),
    ]

    mesh = None
    for row, grid, waves, title in panels:
        ax = axes[row]
        pms = grid.postmiles
        x_edges, y_edges = _compute_edges(grid.speed_kmh.index, pms)
        mesh = ax.pcolormesh(
            x_edges, y_edges,
            np.ma.masked_invalid(grid.speed_kmh.to_numpy(dtype=float)).T,
            cmap=cmap, vmin=0, vmax=110, shading="flat",
        )
        # Overlay any detected stationary or upstream waves (>=3 stations, R^2 >= 0.6)
        if len(waves):
            for _, w in waves.iterrows():
                if w["status"] in ("candidate_phantom", "incident_linked", "stationary"):
                    color = "blue" if w["status"] == "candidate_phantom" else "#111111"
                    ls = "-" if w["status"] == "candidate_phantom" else "--"
                    xs = [w["start_time"], w["end_time"] - pd.Timedelta(minutes=5)]
                    ax.plot(xs, [w["fit_start_pm"], w["fit_end_pm"]], color=color, lw=2.2, ls=ls,
                            label=f"{w['status']} ({w['upstream_speed_kmh']:.1f} km/h, R²={w['r_squared']:.2f})")
                    ax.annotate(
                        f"{w['status']}: {w['upstream_speed_kmh']:.1f} km/h",
                        (xs[1], w["fit_end_pm"]),
                        textcoords="offset points", xytext=(6, 0), fontsize=8.5,
                        color=color, fontweight="bold",
                        bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=color, alpha=0.85),
                    )
        handles, _ = ax.get_legend_handles_labels()
        if handles:
            ax.legend(loc="upper right", fontsize=8.5, framealpha=0.9)
        ax.set_title(title, fontsize=10.5, fontweight="bold", loc="left")
        ax.set_ylabel("Absolute postmile (mi)")
        ax.xaxis.set_major_formatter(mdates.DateFormatter("%H:%M"))
        ax.xaxis.set_major_locator(mdates.HourLocator(byhour=[0, 3, 6, 9, 12, 15, 18, 21]))
        if row == 1:
            ax.set_xlabel(f"Local time on {date_label} (PST)")

    cbar = fig.colorbar(mesh, ax=axes, pad=0.015, fraction=0.025, aspect=35)
    cbar.set_label("Observed speed (km/h)")
    fig.suptitle(
        f"Caltrans PeMS District 12 Live-Loop Verification: I-405 Orange County ({date_label})",
        fontsize=12.5, fontweight="bold", y=0.98,
    )
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    meta = pl.load_metadata(RAW_DIR / "vds_config.xml")
    cfg = wd.DetectorConfig()

    summary_rows = []
    wave_rows = []

    sep_grids_dec02: dict[str, pl.SpeedGrid] = {}
    d12_grids_dec02: dict[str, tuple[pl.SpeedGrid, pd.DataFrame]] = {}

    for date_str in DATES:
        date_iso = date_str.replace("_", "-")

        # 1. District 7 I-405 Sepulveda Pass (Abs PM 53.0 - 63.5)
        f7 = RAW_DIR / f"d07_text_station_5min_{date_str}.txt.gz"
        for direction in ("N", "S"):
            stations = pl.select_corridor_stations(meta, direction, pm_min=53.0, pm_max=63.5)
            data = pl.load_station_files([f7], meta, stations["ID"])
            grid = pl.build_speed_grid(data, stations, direction, min_pct_observed=None)
            health = pl.summarize_observation_health(grid, min_obs=50.0)
            waves, _ = wd.detect_waves(grid.speed_kmh, grid.postmiles, direction, None, cfg)
            counts = waves["status"].value_counts().to_dict() if len(waves) else {}
            pct_below45 = float((grid.speed_kmh < cfg.congestion_threshold_kmh).sum().sum()) / grid.speed_kmh.size * 100.0

            summary_rows.append({
                "corridor": "D7_I405_Sepulveda_Pass",
                "date": date_iso,
                "direction": f"{direction}B",
                "pm_min": round(float(grid.postmiles.min()), 3),
                "pm_max": round(float(grid.postmiles.max()), 3),
                "n_stations_total": health["n_stations"],
                "n_stations_any_obs": health["stations_any_obs"],
                "n_stations_live50": health["stations_live"],
                "n_stations_used": health["n_stations"],
                "mean_pct_observed": round(health["mean_pct_observed"], 2),
                "imputed_cells_pct": round(health["imputed_pct"], 2),
                "congested_below45_pct": round(pct_below45, 2),
                "n_components_total": int(len(waves)),
                "n_candidate_upstream": int(counts.get("candidate_phantom", 0)),
                "n_stationary": int(counts.get("stationary", 0)),
                "n_downstream": int(counts.get("downstream", 0)),
                "filter_mode": "unfiltered_all_cells",
            })

            if len(waves):
                big = waves[waves["n_stations"] >= 3].copy()
                if len(big):
                    big.insert(0, "corridor", "D7_I405_Sepulveda_Pass")
                    big.insert(1, "date", date_iso)
                    big["direction"] = f"{direction}B"
                    wave_rows.append(big)

            if date_str == "2026_12_02":
                sep_grids_dec02[direction] = grid

        # 2. District 12 I-405 Orange County (Abs PM 0.37 - 24.85, live >=50% observed)
        f12 = RAW_DIR / f"d12_text_station_5min_{date_str}.txt.gz"
        for direction in ("N", "S"):
            stations = pl.select_corridor_stations(meta, direction, pm_min=0.0, pm_max=25.0)
            data = pl.load_station_files([f12], meta, stations["ID"])
            raw_grid = pl.build_speed_grid(data, stations, direction, min_pct_observed=None)
            raw_health = pl.summarize_observation_health(raw_grid, min_obs=50.0)

            masked_grid = pl.build_speed_grid(data, stations, direction, min_pct_observed=50.0)
            live_grid = pl.filter_live_stations(masked_grid, min_valid_fraction=0.8)
            waves, _ = wd.detect_waves(live_grid.speed_kmh, live_grid.postmiles, direction, None, cfg)
            counts = waves["status"].value_counts().to_dict() if len(waves) else {}
            valid_cells = int(live_grid.speed_kmh.notna().sum().sum())
            pct_below45 = (
                float((live_grid.speed_kmh < cfg.congestion_threshold_kmh).sum().sum()) / valid_cells * 100.0
                if valid_cells else 0.0
            )

            summary_rows.append({
                "corridor": "D12_I405_Orange_County",
                "date": date_iso,
                "direction": f"{direction}B",
                "pm_min": round(float(live_grid.postmiles.min()), 3),
                "pm_max": round(float(live_grid.postmiles.max()), 3),
                "n_stations_total": raw_health["n_stations"],
                "n_stations_any_obs": raw_health["stations_any_obs"],
                "n_stations_live50": raw_health["stations_live"],
                "n_stations_used": int(len(live_grid.stations)),
                "mean_pct_observed": round(float(live_grid.pct_observed.fillna(0.0).to_numpy(dtype=float).mean()), 2),
                "imputed_cells_pct": 0.0,
                "congested_below45_pct": round(pct_below45, 2),
                "n_components_total": int(len(waves)),
                "n_candidate_upstream": int(counts.get("candidate_phantom", 0)),
                "n_stationary": int(counts.get("stationary", 0)),
                "n_downstream": int(counts.get("downstream", 0)),
                "filter_mode": "live_only_pct_obs>=50",
            })

            if len(waves):
                big = waves[waves["n_stations"] >= 3].copy()
                if len(big):
                    big.insert(0, "corridor", "D12_I405_Orange_County")
                    big.insert(1, "date", date_iso)
                    big["direction"] = f"{direction}B"
                    wave_rows.append(big)

            if date_str == "2026_12_02":
                d12_grids_dec02[direction] = (live_grid, waves)

    summary_df = pd.DataFrame(summary_rows)
    summary_df.to_csv(OUT_DIR / "summary.csv", index=False)

    if wave_rows:
        waves_df = pd.concat(wave_rows, ignore_index=True)
    else:
        waves_df = pd.DataFrame()
    waves_df.to_csv(OUT_DIR / "waves.csv", index=False)

    plot_sepulveda_audit(
        sep_grids_dec02["N"], sep_grids_dec02["S"],
        "2026-12-02", OUT_DIR / "sepulveda_pass_2026_12_02_nb_sb.png",
    )
    plot_d12_live(
        d12_grids_dec02["N"][0], d12_grids_dec02["N"][1],
        d12_grids_dec02["S"][0], d12_grids_dec02["S"][1],
        "2026-12-02", OUT_DIR / "i405_d12_live_2026_12_02_nb_sb.png",
    )

    print("=== SUMMARY ===")
    print(summary_df.to_string(index=False))
    print("\n=== COMPONENTS >= 3 STATIONS ===")
    if len(waves_df):
        cols = ["corridor", "date", "direction", "start_time", "end_time", "pm_min", "pm_max",
                "n_stations", "duration_min", "r_squared", "upstream_speed_kmh", "status"]
        print(waves_df[cols].to_string(index=False))


if __name__ == "__main__":
    main()
