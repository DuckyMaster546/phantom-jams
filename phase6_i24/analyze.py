"""Milestone 1 analysis: overlap audit, Edie speed fields, wave measurement, and plots.

Reuses ``phase5_trajectories.wave_validation.measure_waves`` unmodified. Runs
separately on each well-covered stretch of road (never across the Pole 25 gap)
and reports sensitivity to grid size ``(1 s, 10 m)``, ``(5 s, 20 m)``, and
``(5 s, 50 m)`` (never 10 s steps because ``measure_waves`` uses lags
10, 15, 20, 25, 30 s).
"""

from __future__ import annotations

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pyarrow.parquet as pq

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase5_trajectories.wave_validation import measure_waves
from phase6_i24.loader import (
    DEFAULT_X_REF_FT,
    LOCAL_TZ,
    MAINLINE_LANES,
    format_local_time,
    travel_m_to_mile,
)
from phase6_i24.speed_field import (
    build_edie_fields_from_parquet,
    find_well_covered_stretches,
    select_congested_window,
)

RESULTS_DIR = REPO_ROOT / "results" / "phase6_i24"
REPORTS_DIR = REPO_ROOT / "reports"
SENSITIVITY_GRIDS: tuple[tuple[float, float], ...] = (
    (1.0, 10.0),
    (5.0, 20.0),
    (5.0, 50.0),
)
DEFAULT_MIN_CELL_COV = 0.15  # 1-min x 20 m check: pole 25 drops near 0
CONGESTED_SPEED_THRESH_KMH = 65.0
MIN_STRETCH_LENGTH_M = 500.0


def audit_same_lane_overlaps(chunk_paths: list[Path], sample_stride_frames: int = 10) -> dict[str, Any]:
    """Measure physically overlapping distinct tracks in the same lane at 1 Hz.

    ``travel_m`` tracks the **back** (rear bumper) of the vehicle increasing in
    the driving direction. When observations at the same ``(frame_id, lane_id)``
    are sorted by ``travel_m``, ``i`` is the vehicle behind and ``i + 1`` is the
    vehicle ahead. Their bodies overlap physically when the back-to-back
    distance is less than the length of the vehicle behind:

        travel_m[i + 1] - travel_m[i] < length_m[i]

    (fallback 4.5 m if length is missing).
    """
    cols = ["frame_id", "lane_id", "track_id", "travel_m", "length_m"]
    total_obs_sampled = 0
    total_pairs_checked = 0
    overlapping_pairs_bumper = 0
    overlapping_pairs_3m = 0
    overlapping_track_ids: set[int] = set()
    frames_with_overlap = 0
    total_lane_frames = 0

    for cp in chunk_paths:
        pf = pq.ParquetFile(cp)
        chunks_t = []
        for rg_i in range(pf.num_row_groups):
            tbl = pf.read_row_group(rg_i, columns=cols)
            f = tbl["frame_id"].to_numpy(zero_copy_only=False)
            ln = tbl["lane_id"].to_numpy(zero_copy_only=False)
            m = (f % sample_stride_frames == 0) & (ln >= 1) & (ln <= 4)
            if not np.any(m):
                continue
            chunks_t.append(
                (
                    f[m],
                    ln[m],
                    tbl["track_id"].to_numpy(zero_copy_only=False)[m],
                    tbl["travel_m"].to_numpy(zero_copy_only=False)[m],
                    tbl["length_m"].to_numpy(zero_copy_only=False)[m],
                )
            )
        if not chunks_t:
            continue
        f_all = np.concatenate([c[0] for c in chunks_t])
        ln_all = np.concatenate([c[1] for c in chunks_t])
        tid_all = np.concatenate([c[2] for c in chunks_t])
        x_all = np.concatenate([c[3] for c in chunks_t])
        len_all = np.concatenate([c[4] for c in chunks_t])
        len_all = np.where(np.isfinite(len_all) & (len_all > 0), len_all, 4.5)

        total_obs_sampled += int(len(f_all))
        order = np.lexsort((x_all, ln_all, f_all))
        f_all = f_all[order]
        ln_all = ln_all[order]
        tid_all = tid_all[order]
        x_all = x_all[order]
        len_all = len_all[order]

        same_fl = (f_all[1:] == f_all[:-1]) & (ln_all[1:] == ln_all[:-1])
        diff_tid = tid_all[1:] != tid_all[:-1]
        cand = same_fl & diff_tid
        total_pairs_checked += int(np.sum(cand))

        if len(f_all):
            starts = np.concatenate(([True], ~same_fl))
            total_lane_frames += int(np.sum(starts))

        dx = x_all[1:] - x_all[:-1]
        # x_all[:-1] is the vehicle behind; overlap iff back-to-back distance < rear vehicle's length.
        rear_len = len_all[:-1]
        ov_b = cand & (dx < rear_len)
        ov_3 = cand & (dx < 3.0)
        overlapping_pairs_bumper += int(np.sum(ov_b))
        overlapping_pairs_3m += int(np.sum(ov_3))

        if np.any(ov_b):
            idx = np.flatnonzero(ov_b)
            overlapping_track_ids.update(tid_all[idx].tolist())
            overlapping_track_ids.update(tid_all[idx + 1].tolist())
            ov_fl = set(zip(f_all[idx].tolist(), ln_all[idx].tolist()))
            frames_with_overlap += len(ov_fl)

    return {
        "sample_stride_frames": sample_stride_frames,
        "sample_rate_hz": round(10.0 / sample_stride_frames, 2),
        "observations_sampled_lanes_1_4": int(total_obs_sampled),
        "lane_frames_checked": int(total_lane_frames),
        "lane_frames_with_overlap": int(frames_with_overlap),
        "lane_frames_with_overlap_pct": round(100.0 * frames_with_overlap / max(total_lane_frames, 1), 3),
        "adjacent_pairs_checked": int(total_pairs_checked),
        "overlapping_pairs_bumper_to_bumper": int(overlapping_pairs_bumper),
        "overlapping_pairs_bumper_pct": round(100.0 * overlapping_pairs_bumper / max(total_pairs_checked, 1), 3),
        "overlapping_pairs_within_3m": int(overlapping_pairs_3m),
        "overlapping_pairs_within_3m_pct": round(100.0 * overlapping_pairs_3m / max(total_pairs_checked, 1), 3),
        "unique_tracks_involved_in_overlap": int(len(overlapping_track_ids)),
    }


def _coverage_profile(obs_mask_3d: np.ndarray, dx_m: float, x_min_m: float, x_ref_ft: float, bin_m: float = 100.0) -> list[dict]:
    """Summarize cell coverage by 100 m road segment (identifying Pole 25 gap)."""
    n_lanes, n_t, n_x = obs_mask_3d.shape
    step = max(1, int(round(bin_m / dx_m)))
    out = []
    for xi in range(0, n_x, step):
        xj = min(n_x, xi + step)
        x0 = x_min_m + xi * dx_m
        x1 = x_min_m + xj * dx_m
        mile_e = float(travel_m_to_mile(x0, x_ref_ft=x_ref_ft))
        mile_w = float(travel_m_to_mile(x1, x_ref_ft=x_ref_ft))
        per_lane = [round(float(obs_mask_3d[li, :, xi:xj].mean()), 4) for li in range(n_lanes)]
        out.append(
            {
                "x_start_m": round(x0, 1),
                "x_end_m": round(x1, 1),
                "mile_west": round(mile_w, 3),
                "mile_east": round(mile_e, 3),
                "mean_coverage": round(float(obs_mask_3d[:, :, xi:xj].mean()), 4),
                "per_lane_coverage": per_lane,
            }
        )
    return out


def _plot_timespace(
    speed_mps_3d: np.ndarray,
    dt_s: float,
    dx_m: float,
    t_min_s: float,
    x_min_m: float,
    t0_epoch_s: float,
    x_ref_ft: float,
    congested_window: dict,
    stretches: list[dict],
    date_str: str,
    out_path: Path,
) -> None:
    """Plot 4-lane WB space-time speed field (Nashville time vs mile marker, gaps gray)."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    n_lanes, n_t, n_x = speed_mps_3d.shape

    # Convert axes to hours since t0_epoch_s (labeled HH:MM CST) and mile markers.
    # For WB, travel_m increases westbound (mile decreases). Flip x-axis so mile
    # markers increase UPWARD on the y-axis!
    mile_top = float(travel_m_to_mile(x_min_m, x_ref_ft=x_ref_ft))
    mile_bot = float(travel_m_to_mile(x_min_m + n_x * dx_m, x_ref_ft=x_ref_ft))
    t_start_h = t_min_s / 3600.0
    t_end_h = (t_min_s + n_t * dt_s) / 3600.0

    cmap = plt.get_cmap("RdYlBu").copy()
    cmap.set_bad(color="#BFBFBF")  # honest neutral gray for unobserved gaps (Pole 25)

    fig, axes = plt.subplots(4, 1, figsize=(13.5, 11.5), sharex=True, sharey=True, constrained_layout=True)
    lane_names = {
        1: "Lane 1 (HOV, leftmost)",
        2: "Lane 2",
        3: "Lane 3",
        4: "Lane 4 (rightmost)",
    }

    cw_t0_h = congested_window["t_start_s"] / 3600.0
    cw_t1_h = congested_window["t_end_s"] / 3600.0

    im = None
    for li, ax in enumerate(axes):
        g_kmh = (speed_mps_3d[li].T * 3.6)  # shape (n_x, n_t), row 0 = east end (highest mile)
        # With origin='upper', row 0 is at the top (mile_top) and row n_x-1 at bottom (mile_bot).
        im = ax.imshow(
            g_kmh,
            origin="upper",
            aspect="auto",
            extent=[t_start_h, t_end_h, mile_bot, mile_top],
            cmap=cmap,
            vmin=0.0,
            vmax=120.0,
            interpolation="nearest",
        )
        ax.axvline(cw_t0_h, color="black", linestyle="--", linewidth=1.2, alpha=0.85)
        ax.axvline(cw_t1_h, color="black", linestyle="--", linewidth=1.2, alpha=0.85)
        cov_pct = 100.0 * float(np.isfinite(g_kmh).mean())
        ax.set_title(f"{lane_names[li + 1]}  (observed cells: {cov_pct:.1f}%)", fontsize=10.5, fontweight="bold", loc="left")
        ax.set_ylabel("Mile marker", fontsize=10)

    # Time ticks every 30 minutes labeled in Nashville local time (America/Chicago)
    tick_start = np.ceil(t_start_h * 2.0) / 2.0
    tick_vals = np.arange(tick_start, t_end_h + 1e-6, 0.5)
    tick_labels = [format_local_time(t0_epoch_s + h * 3600.0, "%H:%M") for h in tick_vals]
    axes[-1].set_xticks(tick_vals)
    axes[-1].set_xticklabels(tick_labels)
    axes[-1].set_xlabel(f"Nashville local time ({LOCAL_TZ.key}, {date_str})", fontsize=10.5)

    cbar = fig.colorbar(im, ax=axes, shrink=0.85, pad=0.015)
    cbar.set_label("Space-mean speed (km/h, Edie's definition)", fontsize=10.5)

    fig.suptitle(
        f"I-24 MOTION Westbound — {date_str} ({dt_s:g} s × {dx_m:g} m Edie grids; gray = unobserved / camera gap)",
        fontsize=12.5,
        fontweight="bold",
    )
    fig.savefig(out_path, dpi=120)
    plt.close(fig)


def _plot_coverage(profile: list[dict], stretches: list[dict], date_str: str, out_path: Path) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    miles = np.array([0.5 * (p["mile_west"] + p["mile_east"]) for p in profile])
    fig, ax = plt.subplots(figsize=(11, 4.2), constrained_layout=True)
    for li in range(4):
        cov = np.array([p["per_lane_coverage"][li] * 100.0 for p in profile])
        ax.plot(miles, cov, lw=1.6, label=f"Lane {li + 1}")
    for s in stretches:
        mw, me = s["mile_range_west_to_east"]
        ax.axvspan(mw, me, color="#2ca02c", alpha=0.08)
    ax.set_xlabel("I-24 Westbound mile marker")
    ax.set_ylabel("Observed cell coverage (%)")
    ax.set_title(f"I-24 MOTION WB cell coverage by mile marker — {date_str} (green = stretches used for wave measurement)")
    ax.grid(True, alpha=0.3)
    ax.legend()
    ax.set_ylim(0, 105)
    fig.savefig(out_path, dpi=160)
    plt.close(fig)


def run_analysis(cache_dir: Path, results_dir: Path = RESULTS_DIR) -> dict[str, Any]:
    results_dir.mkdir(parents=True, exist_ok=True)
    manifest = json.loads((cache_dir / "manifest.json").read_text())
    chunk_paths = [cache_dir / c["file"] for c in manifest["chunks"]]
    date_str = manifest["date"]
    t0_epoch_s = float(manifest["t0_epoch_s"])
    x_ref_ft = float(manifest["x_ref_ft"])

    print(f"[i24_analyze] Running 1 Hz same-lane overlap audit across {len(chunk_paths)} chunks...", flush=True)
    overlap_audit = audit_same_lane_overlaps(chunk_paths, sample_stride_frames=10)

    # Determine full morning time and space bounds from loader manifest.
    wb_t_min, wb_t_max = manifest["loader_audit"]["wb_time_range_epoch_s"]
    t_min_s = float(np.floor((wb_t_min - t0_epoch_s) / 60.0) * 60.0)
    t_max_s = float(np.ceil((wb_t_max - t0_epoch_s) / 60.0) * 60.0)
    raw_x_min_ft, raw_x_max_ft = manifest["loader_audit"]["wb_raw_x_range_ft"]
    x_min_m = float(np.floor(((x_ref_ft - raw_x_max_ft) * 0.3048) / 50.0) * 50.0)
    x_max_m = float(np.ceil(((x_ref_ft - raw_x_min_ft) * 0.3048) / 50.0) * 50.0)

    print(
        f"[i24_analyze] Building Edie speed grids {SENSITIVITY_GRIDS} for "
        f"t=[{t_min_s:.0f}, {t_max_s:.0f}] s, x=[{x_min_m:.0f}, {x_max_m:.0f}] m...",
        flush=True,
    )
    fields = build_edie_fields_from_parquet(
        chunk_paths=chunk_paths,
        grid_specs=SENSITIVITY_GRIDS,
        t_min_s=t_min_s,
        t_max_s=t_max_s,
        x_min_m=x_min_m,
        x_max_m=x_max_m,
        lanes=MAINLINE_LANES,
    )
    fields_by_spec = {(f.dt_s, f.dx_m): f for f in fields}

    # Use (5 s, 20 m) grid to detect camera gaps and pre-registered congested window.
    ref_field = fields_by_spec[(5.0, 20.0)]
    cov_profile = _coverage_profile(ref_field.observed_mask, ref_field.dx_m, x_min_m, x_ref_ft, bin_m=100.0)
    stretches_ref = find_well_covered_stretches(
        ref_field.observed_mask,
        dx_m=ref_field.dx_m,
        x_min_m=x_min_m,
        x_ref_ft=x_ref_ft,
        min_spatial_cov=DEFAULT_MIN_CELL_COV,
        min_length_m=MIN_STRETCH_LENGTH_M,
    )
    congested = select_congested_window(
        ref_field.speed_mps,
        dt_s=ref_field.dt_s,
        t_min_s=t_min_s,
        stretches=stretches_ref,
        speed_thresh_kmh=CONGESTED_SPEED_THRESH_KMH,
        bin_s=60.0,
    )
    cw_t0_s = congested["t_start_s"]
    cw_t1_s = congested["t_end_s"]
    cw_local = [
        format_local_time(t0_epoch_s + cw_t0_s, "%H:%M:%S %Z"),
        format_local_time(t0_epoch_s + cw_t1_s, "%H:%M:%S %Z"),
    ]
    print(
        f"[i24_analyze] Pre-registered congested window: {cw_local[0]} to {cw_local[1]} "
        f"({congested['duration_min']:.1f} min) | {len(stretches_ref)} well-covered stretches.",
        flush=True,
    )

    # Identify gap locations (bins < DEFAULT_MIN_CELL_COV between first and last observed bin)
    low_cov_bins = [
        p for p in cov_profile if p["mean_coverage"] < DEFAULT_MIN_CELL_COV
    ]

    # Measure waves across all 3 grid sizes on each (lane, stretch), never across gaps.
    wave_results: dict[str, list[dict]] = {}
    for dt_s, dx_m in SENSITIVITY_GRIDS:
        f = fields_by_spec[(dt_s, dx_m)]
        spec_key = f"{dt_s:g}s_{dx_m:g}m"
        ti0 = max(0, int(round((cw_t0_s - t_min_s) / dt_s)))
        ti1 = min(f.n_t, int(round((cw_t1_s - t_min_s) / dt_s)))
        recs = []
        for s_idx, st_ref in enumerate(stretches_ref):
            xi0 = max(0, int(round((st_ref["x_start_m"] - x_min_m) / dx_m)))
            xi1 = min(f.n_x, int(round((st_ref["x_end_m"] - x_min_m) / dx_m)))
            for li, lane in enumerate(MAINLINE_LANES):
                sub_speed = f.speed_mps[li, ti0:ti1, xi0:xi1].astype(np.float64)
                sub_obs = f.observed_mask[li, ti0:ti1, xi0:xi1]
                cov = float(sub_obs.mean())
                wm = measure_waves(
                    sub_speed,
                    dt_s=dt_s,
                    dx_m=dx_m,
                    periodic=False,
                    grid_coverage=cov,
                )
                wm_diag = measure_waves(
                    sub_speed,
                    dt_s=dt_s,
                    dx_m=dx_m,
                    periodic=False,
                    speed_range_kmh=(-35.0, 35.0),
                    grid_coverage=cov,
                )
                recs.append(
                    {
                        "grid": spec_key,
                        "dt_s": dt_s,
                        "dx_m": dx_m,
                        "lane": int(lane),
                        "stretch_idx": int(s_idx),
                        "mile_range_west_to_east": st_ref["mile_range_west_to_east"],
                        "length_m": st_ref["length_m"],
                        **asdict(wm),
                        "diag_full_range_raw_wave_speed_kmh": wm_diag.raw_wave_speed_kmh,
                        "diag_full_range_corr_peak": wm_diag.wave_corr_peak,
                    }
                )
        wave_results[spec_key] = recs

    # Save figures
    ts_fig = results_dir / f"timespace_{date_str}.png"
    cov_fig = results_dir / f"coverage_{date_str}.png"
    _plot_timespace(
        speed_mps_3d=ref_field.speed_mps,
        dt_s=ref_field.dt_s,
        dx_m=ref_field.dx_m,
        t_min_s=t_min_s,
        x_min_m=x_min_m,
        t0_epoch_s=t0_epoch_s,
        x_ref_ft=x_ref_ft,
        congested_window=congested,
        stretches=stretches_ref,
        date_str=date_str,
        out_path=ts_fig,
    )
    _plot_coverage(cov_profile, stretches_ref, date_str, cov_fig)

    # Field cell stats
    field_stats = {}
    for dt_s, dx_m in SENSITIVITY_GRIDS:
        f = fields_by_spec[(dt_s, dx_m)]
        obs_vals = f.speed_mps[f.observed_mask]
        field_stats[f"{dt_s:g}s_{dx_m:g}m"] = {
            "shape": [len(MAINLINE_LANES), f.n_t, f.n_x],
            "overall_observed_pct": round(100.0 * float(f.observed_mask.mean()), 2),
            "per_lane_observed_pct": [
                round(100.0 * float(f.observed_mask[li].mean()), 2) for li in range(len(MAINLINE_LANES))
            ],
            "total_steps_used": int(f.total_steps_used),
            "negative_dx_steps": int(f.negative_dx_steps),
            "outside_lane_steps": int(f.outside_lane_steps),
            "non_contiguous_steps_skipped": int(f.non_contiguous_steps_skipped),
            "cells_speed_lt_0_mps": int(np.sum(obs_vals < 0.0)),
            "cells_speed_gt_55_mps": int(np.sum(obs_vals > 55.0)),
        }

    # Combine into audit JSON
    audit_payload = {
        "dataset": manifest["dataset"],
        "date": date_str,
        "timezone": manifest["timezone"],
        "source_zip": manifest["source_zip"],
        "source_zip_bytes": manifest["source_zip_bytes"],
        "runtime": manifest["runtime"],
        "loader_audit": manifest["loader_audit"],
        "overlap_audit": overlap_audit,
        "edie_field_stats": field_stats,
        "coverage_threshold_for_stretches": DEFAULT_MIN_CELL_COV,
        "well_covered_stretches": stretches_ref,
        "low_coverage_100m_bins": low_cov_bins,
        "coverage_profile_100m": cov_profile,
    }
    audit_out = results_dir / f"audit_{date_str}.json"
    audit_out.write_text(json.dumps(audit_payload, indent=2) + "\n")

    waves_payload = {
        "date": date_str,
        "direction": "westbound",
        "congested_window": {
            **{k: v for k, v in congested.items() if k != "minute_medians_kmh"},
            "local_range": cw_local,
        },
        "well_covered_stretches": stretches_ref,
        "us101_reference": {
            "source": "results/phase5/wave_validation.csv",
            "real_us101_period3_wave_speed_kmh": -15.4,
            "real_us101_period3_ci95_half": 1.466,
            "sim_calibrated_50_wave_speed_kmh": -15.958,
            "sim_calibrated_50_ci95_half": 0.416,
        },
        "grid_sensitivity_results": wave_results,
        "figures": {
            "timespace": str(ts_fig.relative_to(REPO_ROOT)),
            "coverage": str(cov_fig.relative_to(REPO_ROOT)),
        },
    }
    waves_out = results_dir / f"waves_{date_str}.json"
    waves_out.write_text(json.dumps(waves_payload, indent=2) + "\n")
    print(f"[i24_analyze] Wrote {audit_out}, {waves_out}, {ts_fig}, {cov_fig}", flush=True)
    return {"audit": audit_payload, "waves": waves_payload}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Analyze cached I-24 Parquet chunks and measure waves.")
    parser.add_argument("--cache-dir", type=Path, required=True, help="Parquet cache directory created by phase6_i24.loader")
    parser.add_argument("--results-dir", type=Path, default=RESULTS_DIR)
    args = parser.parse_args(argv)
    run_analysis(cache_dir=args.cache_dir, results_dir=args.results_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
