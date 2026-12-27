"""
Phase 1 command-line runner -- "Find the jams" on I-405 through the Sepulveda Pass
==================================================================================

Real PeMS files (classic Clearinghouse station files OR live 5minagg snapshots):

  python phase1_pems/run_phase1.py \
      --meta data/vds_config.xml \
      --station "data/station_5min/d07_text_station_5min_*.txt.gz" \
      --incidents "data/chp/all_text_chp_incidents_*.txt.gz" \
      --dir N --out phase1_pems/outputs/nb

Self-check on a SYNTHETIC test grid (no PeMS download needed):

  python phase1_pems/run_phase1.py --synthetic-test

Outputs in --out:
  stations.csv          the corridor stations used (id, name, postmiles)
  speed_kmh.csv         time x station speed grid (km/h)
  waves.csv             every detected slowdown component with its classification
  incidents.csv         CHP incidents kept for this direction (if provided)
  time_space_speed.png  time-space speed heatmap with wave tracks overlaid
  summary.txt           counts and settings
"""

from __future__ import annotations

import argparse
import glob
import sys
import tempfile
from pathlib import Path

import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pems_loader as pl  # noqa: E402
import wave_detector as wd  # noqa: E402


def expand_paths(patterns: list[str] | None) -> list[Path]:
    """Expand file paths, directories and wildcards into a sorted list of files."""
    files: list[Path] = []
    for pattern in patterns or []:
        p = Path(pattern)
        if p.is_dir():
            files += sorted(f for f in p.iterdir() if f.suffix in (".txt", ".gz", ".csv"))
        else:
            matches = sorted(glob.glob(pattern))
            if not matches:
                raise FileNotFoundError(f"No files match {pattern!r}")
            files += [Path(m) for m in matches]
    return files


def run_pipeline(
    grid: pl.SpeedGrid,
    incidents: pd.DataFrame,
    out_dir: Path,
    cfg: wd.DetectorConfig,
    space_buffer_mi: float,
    time_buffer_min: float,
    title: str,
    synthetic: bool,
    incidents_provided: bool,
) -> pd.DataFrame:
    out_dir.mkdir(parents=True, exist_ok=True)
    mask = pl.build_incident_mask(
        grid.speed_kmh.index, grid.postmiles, incidents, space_buffer_mi, time_buffer_min
    )
    waves, _ = wd.detect_waves(grid.speed_kmh, grid.postmiles, grid.direction, mask, cfg)

    cols = ["ID", "Name", "Dir", "Type", "State_PM", "Abs_PM"]
    grid.stations[[c for c in cols if c in grid.stations.columns]].to_csv(out_dir / "stations.csv", index=False)
    grid.speed_kmh.to_csv(out_dir / "speed_kmh.csv")
    waves.to_csv(out_dir / "waves.csv", index=False)
    if incidents_provided:
        incidents.to_csv(out_dir / "incidents.csv", index=False)

    wd.plot_time_space(
        grid.speed_kmh, grid.postmiles, grid.direction, waves,
        incidents if incidents_provided else None,
        out_dir / "time_space_speed.png", title=title, synthetic=synthetic,
    )

    counts = waves["status"].value_counts().to_dict() if len(waves) else {}
    lines = []
    if synthetic:
        lines.append("SYNTHETIC TEST DATA -- not real I-405 measurements.")
    lines += [
        f"Direction: {grid.direction}B",
        f"Stations: {len(grid.stations)}  (Abs_PM {grid.postmiles.min():.3f} to {grid.postmiles.max():.3f})",
        f"Time range: {grid.speed_kmh.index.min()} to {grid.speed_kmh.index.max()}  ({len(grid.speed_kmh)} rows)",
        f"Missing speed cells: {int(grid.speed_kmh.isna().sum().sum())}",
    ]
    if not synthetic:
        health = pl.summarize_observation_health(grid)
        lines += [
            f"Live stations (>0% observed): {health['stations_any_obs']}/{health['n_stations']} "
            f"(>=50% observed: {health['stations_live']}/{health['n_stations']})",
            f"Mean % observed: {health['mean_pct_observed']:.1f}%  "
            f"(PeMS-imputed 0%-observed cells: {health['cells_imputed']}/{health['total_cells']} = {health['imputed_pct']:.1f}%)",
        ]
        if health["imputed_pct"] > 50.0:
            lines.append(
                "WARNING: >50% of cells have 0% observed (PeMS cluster-imputed templates); "
                "imputed profiles suppress real stop-and-go wave propagation."
            )
    lines += [
        f"Congestion threshold: {cfg.congestion_threshold_kmh} km/h",
        f"Upstream band: {cfg.upstream_min_kmh} to {cfg.upstream_max_kmh} km/h (negative = backward)",
        f"Incident buffers: +/-{space_buffer_mi} mi, +/-{time_buffer_min} min",
        f"CHP incidents provided: {'yes' if incidents_provided else 'NO (candidate waves are NOT checked against incidents)'}",
        f"CHP incidents kept for this direction/corridor: {len(incidents)}",
        "Slowdown components by status:",
    ]
    for k in sorted(counts):
        lines.append(f"  {k}: {counts[k]}")
    if not counts:
        lines.append("  (none)")
    summary = "\n".join(lines)
    (out_dir / "summary.txt").write_text(summary + "\n", encoding="utf-8")
    print(summary)
    if len(waves):
        show = ["wave_id", "start_time", "end_time", "pm_min", "pm_max", "upstream_speed_kmh", "status"]
        print()
        print(waves[show].to_string(index=False))
    print(f"\nWrote outputs to {out_dir}")
    return waves


def run_synthetic(out_dir: Path, cfg: wd.DetectorConfig, args) -> None:
    """End-to-end self-check on SYNTHETIC data, including the PeMS-format parsers."""
    print("=" * 70)
    print("SYNTHETIC TEST -- all data below is made up, not real I-405 measurements")
    print("=" * 70)

    # 1. Parser check on synthetic files written in the PeMS layouts.
    with tempfile.TemporaryDirectory() as tmp:
        paths = pl.make_synthetic_pems_files(tmp)
        meta = pl.load_metadata(paths["meta"])
        stations = pl.select_corridor_stations(meta, "N")
        data = pl.load_station_files([paths["station"]], meta, stations["ID"])
        inc = pl.load_chp_incidents([paths["incidents"]])
        print(f"Parser check (synthetic PeMS-format files): {len(stations)} NB mainline stations "
              f"selected, {len(data)} station rows read, {len(inc)} incidents read.")

    # 2. Detector check on synthetic grids, northbound and southbound.
    ok = True
    for direction in ("N", "S"):
        speed, postmiles, incidents = wd.make_synthetic_grid(direction)
        stations = pd.DataFrame({
            "ID": list(speed.columns), "Name": "SYNTHETIC", "Dir": direction, "Type": "ML",
            "State_PM": postmiles - 23.77, "Abs_PM": postmiles,
        })
        grid = pl.SpeedGrid(
            speed_mph=speed / pl.MPH_TO_KMH, speed_kmh=speed, flow=speed * 0, occupancy=speed * 0,
            pct_observed=speed * 0, stations=stations, direction=direction,
        )
        print(f"\n--- SYNTHETIC {direction}B grid ---")
        waves = run_pipeline(
            grid, incidents, out_dir / f"synthetic_{direction.lower()}b", cfg,
            args.incident_space_mi, args.incident_time_min,
            title=f"SYNTHETIC TEST GRID ({direction}B) -- not real I-405 data",
            synthetic=True, incidents_provided=True,
        )
        cand = waves[waves["status"] == "candidate_phantom"]
        linked = waves[waves["status"] == "incident_linked"]
        recovered = len(cand) == 1 and abs(cand["upstream_speed_kmh"].iloc[0] - (-16.0)) < 1.0
        rejected = not waves[waves["kind"].isin(["stationary", "downstream"])]["status"].isin(
            ["candidate_phantom", "incident_linked"]).any()
        passed = recovered and len(linked) == 1 and rejected
        ok &= passed
        if len(cand):
            print(f"Injected -16.0 km/h upstream wave recovered as {cand['upstream_speed_kmh'].iloc[0]:.2f} km/h")
        print(f"SYNTHETIC {direction}B check: {'PASS' if passed else 'FAIL'}")
    print("\nSYNTHETIC self-test:", "PASS" if ok else "FAIL")
    if not ok:
        sys.exit(1)


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Phase 1: find backward-moving stop-and-go waves in PeMS data.")
    p.add_argument("--meta", help="Station metadata: d07_text_meta_*.txt or vds_config.xml")
    p.add_argument("--station", nargs="+", help="Station 5-minute files, folders or wildcards "
                   "(classic d07_text_station_5min_* or live 5minagg_*.txt)")
    p.add_argument("--incidents", nargs="+", help="CHP incident files, folders or wildcards (optional)")
    p.add_argument("--dir", choices=["N", "S"], default="N", help="Direction of I-405 (default N)")
    p.add_argument("--out", default=None, help="Output folder")
    p.add_argument("--pm-min", type=float, default=pl.DEFAULT_PM_MIN, help="Corridor start postmile")
    p.add_argument("--pm-max", type=float, default=pl.DEFAULT_PM_MAX, help="Corridor end postmile")
    p.add_argument("--pm-column", choices=["Abs_PM", "State_PM"], default=pl.DEFAULT_PM_COLUMN,
                   help="Which postmile --pm-min/--pm-max refer to (default Abs_PM)")
    p.add_argument("--threshold-kmh", type=float, default=45.0, help="Congested if speed below this")
    p.add_argument("--upstream-min", type=float, default=-25.0, help="Most negative upstream speed")
    p.add_argument("--upstream-max", type=float, default=-10.0, help="Least negative upstream speed")
    p.add_argument("--incident-space-mi", type=float, default=1.0, help="Incident mask half-width, miles")
    p.add_argument("--incident-time-min", type=float, default=30.0, help="Incident mask buffer, minutes")
    p.add_argument("--min-pct-observed", type=float, default=None,
                   help="Treat speed cells with %% Observed below this as missing (default: keep all)")
    p.add_argument("--synthetic-test", action="store_true", help="Run the pipeline on SYNTHETIC test data")
    return p


def main(argv: list[str] | None = None) -> None:
    args = build_parser().parse_args(argv)
    cfg = wd.DetectorConfig(
        congestion_threshold_kmh=args.threshold_kmh,
        upstream_min_kmh=args.upstream_min,
        upstream_max_kmh=args.upstream_max,
    )
    default_out = Path(__file__).resolve().parent / "outputs"

    if args.synthetic_test:
        run_synthetic(Path(args.out) if args.out else default_out, cfg, args)
        return

    if not args.meta or not args.station:
        build_parser().error("--meta and --station are required (or use --synthetic-test)")

    meta = pl.load_metadata(args.meta)
    stations = pl.select_corridor_stations(
        meta, args.dir, args.pm_min, args.pm_max, args.pm_column
    )
    if stations.empty:
        sys.exit("No I-405 mainline stations found in that postmile window. Check --pm-min/--pm-max/--pm-column.")
    station_files = expand_paths(args.station)
    data = pl.load_station_files(station_files, meta, stations["ID"])
    grid = pl.build_speed_grid(data, stations, args.dir, args.min_pct_observed)

    incidents_provided = bool(args.incidents)
    if incidents_provided:
        incidents = pl.load_chp_incidents(expand_paths(args.incidents))
        incidents = pl.filter_incidents(incidents, args.dir, pm_margin=args.incident_space_mi + 1.0)
        # Keep incidents that overlap the data period (with the buffer).
        buf = pd.Timedelta(minutes=args.incident_time_min)
        t_min, t_max = grid.speed_kmh.index.min() - buf, grid.speed_kmh.index.max() + buf
        incidents = incidents[(incidents["end_time"] >= t_min) & (incidents["timestamp"] <= t_max)]
        incidents = incidents.reset_index(drop=True)
    else:
        incidents = pl.load_chp_incidents(None)
        print("WARNING: no --incidents given, so upstream waves cannot be checked against CHP incidents.")

    out_dir = Path(args.out) if args.out else default_out / f"real_{args.dir.lower()}b"
    run_pipeline(
        grid, incidents, out_dir, cfg, args.incident_space_mi, args.incident_time_min,
        title=f"I-405 Sepulveda Pass, PeMS 5-minute speeds ({len(station_files)} file(s))",
        synthetic=False, incidents_provided=incidents_provided,
    )


if __name__ == "__main__":
    main()
