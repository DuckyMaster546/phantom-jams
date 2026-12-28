"""Phase 5 Part 3B: All-human density sweep (40-80 veh/km, default vs calibrated).

Runs 30 paired seeds (42-71) on the 1-lane 2,000 m periodic corridor at
densities 40, 50, 60, 70, and 80 veh/km (80, 100, 120, 140, 160 cars) for
both old default IDM drivers and US-101-calibrated IDM drivers using the
exact same unified wave-measurement pipeline from wave_validation.py.

Identifies the lowest density where calibrated US-101 drivers reliably form
stop-and-go waves (needed for Phase 5 Part 3D benchmark reruns).

Usage
-----
    python phase5_trajectories/density_sweep.py

Writes:
    results/phase5/density_sweep.json
    results/phase5/density_sweep.csv
    phase5_trajectories/figures/density_sweep.png
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
import json
import os
from pathlib import Path
import sys
from typing import Sequence

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase5_trajectories.wave_validation import (
    RESULTS_DIR,
    SIM_DURATION_S,
    SIM_ROAD_LENGTH_M,
    SIM_SEEDS,
    SIM_WARMUP_S,
    run_one_sim_wave,
    summarize_group,
)

DENSITIES_VEH_PER_KM = (40, 50, 60, 70, 80)
DRIVER_MODES = ("default", "calibrated")
JSON_OUT = RESULTS_DIR / "density_sweep.json"
CSV_OUT = RESULTS_DIR / "density_sweep.csv"
FIG_OUT = HERE / "figures" / "density_sweep.png"


def identify_calibrated_jam_density(
    calibrated_rows: list[dict],
    min_wave_detected_pct: float = 95.0,
    min_speed_std_kmh: float = 10.0,
    min_jam_fraction: float = 0.15,
) -> dict:
    """Identify the lowest density where calibrated drivers reliably form jams.

    A density qualifies as a reliable jam regime when at least
    min_wave_detected_pct of seeds produce a detected backward wave AND mean
    speed std is at least min_speed_std_kmh (excluding near-uniform flow).
    If multiple qualify, we also note the peak speed-std density.
    """
    qualifying = [
        r for r in sorted(calibrated_rows, key=lambda x: x["density_veh_per_km_target"])
        if (r["wave_detected_pct"] >= min_wave_detected_pct)
        and ((r["speed_std_kmh"]["mean"] or 0.0) >= min_speed_std_kmh)
        and ((r["jam_fraction"]["mean"] or 0.0) >= min_jam_fraction)
    ]
    if qualifying:
        chosen = qualifying[0]
        peak = max(qualifying, key=lambda x: x["speed_std_kmh"]["mean"] or 0.0)
        return {
            "recommended_jam_density_veh_per_km": int(chosen["density_veh_per_km_target"]),
            "peak_jam_density_veh_per_km": int(peak["density_veh_per_km_target"]),
            "criteria": {
                "min_wave_detected_pct": min_wave_detected_pct,
                "min_speed_std_kmh": min_speed_std_kmh,
                "min_jam_fraction": min_jam_fraction,
            },
            "rationale": (
                f"At {chosen['density_veh_per_km_target']} veh/km, calibrated US-101 drivers "
                f"form backward waves in {chosen['wave_detected_pct']:.1f}% of seeds "
                f"(speed std {chosen['speed_std_kmh']['mean']:.1f} km/h, "
                f"jam fraction {chosen['jam_fraction']['mean']*100:.1f}%, "
                f"hard brakes {chosen['hard_brake_events']['mean']:.1f}/run). "
                f"Peak speed std among tested densities occurs at {peak['density_veh_per_km_target']} veh/km "
                f"({peak['speed_std_kmh']['mean']:.1f} km/h)."
            ),
        }
    peak = max(calibrated_rows, key=lambda x: x["speed_std_kmh"]["mean"] or 0.0)
    return {
        "recommended_jam_density_veh_per_km": int(peak["density_veh_per_km_target"]),
        "peak_jam_density_veh_per_km": int(peak["density_veh_per_km_target"]),
        "criteria": {
            "min_wave_detected_pct": min_wave_detected_pct,
            "min_speed_std_kmh": min_speed_std_kmh,
            "min_jam_fraction": min_jam_fraction,
        },
        "rationale": (
            f"No tested density met both thresholds; selecting peak speed std density "
            f"{peak['density_veh_per_km_target']} veh/km ({peak['speed_std_kmh']['mean']:.1f} km/h)."
        ),
    }


def early_window_rows(calibrated_rows: list[dict]) -> list[dict]:
    """Project calibrated summaries onto the PR #21 early window t in [200, 600] s."""
    out = []
    for r in calibrated_rows:
        e = r["early_window_400s"]
        out.append({
            "density_veh_per_km_target": r["density_veh_per_km_target"],
            "wave_detected_pct": e["wave_detected_pct"],
            "speed_std_kmh": e["speed_std_kmh"],
            "jam_fraction": e["jam_fraction"],
            "hard_brake_events": r["hard_brake_events"],
        })
    return out


def make_density_sweep_figure(rows: list[dict], jam_info: dict, out_path: Path = FIG_OUT) -> None:
    """Plot 2x2 comparison of default vs calibrated drivers across 40-80 veh/km."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    def_rows = sorted([r for r in rows if r["driver_params"] == "default"], key=lambda x: x["density_veh_per_km_target"])
    cal_rows = sorted([r for r in rows if r["driver_params"] == "calibrated"], key=lambda x: x["density_veh_per_km_target"])
    dens = np.array([r["density_veh_per_km_target"] for r in def_rows], dtype=float)
    rec_d = jam_info["recommended_jam_density_veh_per_km"]

    fig, axes = plt.subplots(2, 2, figsize=(12.2, 8.2), constrained_layout=True)
    c_def = "#d62728"
    c_cal = "#1f77b4"

    # Panel A: Speed Std (km/h)
    ax = axes[0, 0]
    ax.errorbar(dens, [r["speed_std_kmh"]["mean"] for r in def_rows], yerr=[r["speed_std_kmh"]["ci95_half"] for r in def_rows], marker="o", lw=2, capsize=4, color=c_def, label="Old default IDM")
    ax.errorbar(dens, [r["speed_std_kmh"]["mean"] for r in cal_rows], yerr=[r["speed_std_kmh"]["ci95_half"] for r in cal_rows], marker="s", lw=2, capsize=4, color=c_cal, label="Calibrated US-101 IDM")
    ax.axvline(rec_d, color=c_cal, ls="--", alpha=0.5, label=f"Calibrated jam density ({rec_d} veh/km)")
    ax.set_title("A. Speed Variability (Speed Std)", fontweight="bold")
    ax.set_xlabel("Density (veh/km)")
    ax.set_ylabel("Speed Std (km/h)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8.5)

    # Panel B: Hard Brakes / Run
    ax = axes[0, 1]
    ax.errorbar(dens, [r["hard_brake_events"]["mean"] for r in def_rows], yerr=[r["hard_brake_events"]["ci95_half"] for r in def_rows], marker="o", lw=2, capsize=4, color=c_def, label="Old default IDM")
    ax.errorbar(dens, [r["hard_brake_events"]["mean"] for r in cal_rows], yerr=[r["hard_brake_events"]["ci95_half"] for r in cal_rows], marker="s", lw=2, capsize=4, color=c_cal, label="Calibrated US-101 IDM")
    ax.axvline(rec_d, color=c_cal, ls="--", alpha=0.5)
    ax.set_title("B. Hard Braking Events (canonical 220 s window)", fontweight="bold")
    ax.set_xlabel("Density (veh/km)")
    ax.set_ylabel("Hard Brakes / Run")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8.5)

    # Panel C: % Seeds with Backward Waves & Jam Fraction
    ax = axes[1, 0]
    ax.plot(dens, [r["wave_detected_pct"] for r in def_rows], marker="o", lw=2, color=c_def, label="Default: % seeds w/ wave")
    ax.plot(dens, [r["wave_detected_pct"] for r in cal_rows], marker="s", lw=2, color=c_cal, label="Calibrated: % seeds w/ wave")
    ax.plot(dens, [(r["jam_fraction"]["mean"] or 0.0) * 100.0 for r in def_rows], marker="^", lw=1.6, ls=":", color=c_def, alpha=0.8, label="Default: jam cells (<20 km/h) %")
    ax.plot(dens, [(r["jam_fraction"]["mean"] or 0.0) * 100.0 for r in cal_rows], marker="v", lw=1.6, ls=":", color=c_cal, alpha=0.8, label="Calibrated: jam cells (<20 km/h) %")
    ax.axvline(rec_d, color=c_cal, ls="--", alpha=0.5)
    ax.set_title("C. Backward Wave Prevalence & Jam Fraction", fontweight="bold")
    ax.set_xlabel("Density (veh/km)")
    ax.set_ylabel("Percentage (%)")
    ax.set_ylim(-3, 108)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)

    # Panel D: Backward Wave Speed (km/h)
    ax = axes[1, 1]
    def_d = [r["density_veh_per_km_target"] for r in def_rows if r["wave_speed_kmh"]["mean"] is not None]
    def_c = [r["wave_speed_kmh"]["mean"] for r in def_rows if r["wave_speed_kmh"]["mean"] is not None]
    def_e = [r["wave_speed_kmh"]["ci95_half"] for r in def_rows if r["wave_speed_kmh"]["mean"] is not None]
    cal_d = [r["density_veh_per_km_target"] for r in cal_rows if r["wave_speed_kmh"]["mean"] is not None]
    cal_c = [r["wave_speed_kmh"]["mean"] for r in cal_rows if r["wave_speed_kmh"]["mean"] is not None]
    cal_e = [r["wave_speed_kmh"]["ci95_half"] for r in cal_rows if r["wave_speed_kmh"]["mean"] is not None]
    ax.errorbar(def_d, def_c, yerr=def_e, marker="o", lw=2, capsize=4, color=c_def, label="Old default IDM")
    ax.errorbar(cal_d, cal_c, yerr=cal_e, marker="s", lw=2, capsize=4, color=c_cal, label="Calibrated US-101 IDM")
    ax.axhspan(-16.5, -14.5, color="#2ca02c", alpha=0.18, label="Real US-101 Periods 2-3 (-15.2 to -15.5 km/h)")
    ax.axvline(rec_d, color=c_cal, ls="--", alpha=0.5)
    ax.set_title("D. Backward Wave Speed (Detected Seeds)", fontweight="bold")
    ax.set_xlabel("Density (veh/km)")
    ax.set_ylabel("Wave Speed (km/h, negative = upstream)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)

    fig.suptitle(
        "Phase 5 Density Sweep (40-80 veh/km, 30 Paired Seeds, All-Human 1-Lane Loop)",
        fontsize=13,
        fontweight="bold",
    )
    fig.savefig(out_path, dpi=180)
    plt.close(fig)


def run_density_sweep(
    densities: Sequence[int] = DENSITIES_VEH_PER_KM,
    seeds: Sequence[int] = SIM_SEEDS,
    n_workers: int | None = None,
) -> dict:
    """Run the 40-80 veh/km all-human density sweep for default and calibrated drivers."""
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    if n_workers is None:
        n_workers = min(8, max(1, (os.cpu_count() or 2) - 1))

    print(f"[density_sweep] Running {len(densities)} densities x 2 modes x {len(seeds)} seeds on {n_workers} workers...")
    rows: list[dict] = []
    raw_by_key: dict[str, list[dict]] = {}
    with ProcessPoolExecutor(max_workers=n_workers) as pool:
        for mode in DRIVER_MODES:
            for dens in densities:
                n_cars = int(round(dens * (SIM_ROAD_LENGTH_M / 1000.0)))
                tasks = [
                    (int(s), n_cars, mode, SIM_ROAD_LENGTH_M, SIM_DURATION_S, SIM_WARMUP_S)
                    for s in seeds
                ]
                recs = list(pool.map(run_one_sim_wave, tasks))
                key = f"{mode}_{dens}"
                raw_by_key[key] = recs
                summary = summarize_group(f"{mode} @ {dens} veh/km", recs)
                summary["driver_params"] = mode
                summary["density_veh_per_km_target"] = int(dens)
                summary["n_cars"] = n_cars
                rows.append(summary)

    cal_rows = [r for r in rows if r["driver_params"] == "calibrated"]
    jam_info = identify_calibrated_jam_density(cal_rows)
    jam_info_early = identify_calibrated_jam_density(early_window_rows(cal_rows))
    jam_info["window"] = f"long wave window t in [{SIM_WARMUP_S:.0f}, {SIM_DURATION_S:.0f}] s"
    jam_info_early["window"] = "early window t in [200, 600] s (the PR #21 window)"
    make_density_sweep_figure(rows, jam_info, out_path=FIG_OUT)

    payload = {
        "metadata": {
            "densities_veh_per_km": list(densities),
            "driver_modes": list(DRIVER_MODES),
            "sim_seeds": [int(seeds[0]), int(seeds[-1]), len(seeds)],
            "sim_duration_s": SIM_DURATION_S,
            "sim_warmup_s": SIM_WARMUP_S,
            "sim_road_length_m": SIM_ROAD_LENGTH_M,
            "vehicle_metric_window": "canonical highway_env.py window: 420 s run, scored t in [200, 420] s",
            "wave_metric_window_s": [SIM_WARMUP_S, SIM_DURATION_S],
            "metric_families": (
                "vehicle_* and hard_brake_events are vehicle-weighted SimResult metrics on the "
                "canonical window (sim-only tables). grid_* / mean_speed_kmh, speed_std_kmh, "
                "speed_drop_kmh, jam_fraction and wave_speed_kmh are space-time grid metrics over "
                "the long wave window. oscillation_period_s is a diagnostic only (ring lap time)."
            ),
        },
        "calibrated_jam_density": jam_info,
        "calibrated_jam_density_early_window": jam_info_early,
        "summaries": rows,
        "seed_records": raw_by_key,
    }
    JSON_OUT.write_text(json.dumps(payload, indent=2) + "\n")

    with CSV_OUT.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "driver_params",
            "density_veh_per_km",
            "n_cars",
            "vehicle_mean_speed_kmh_canonical_mean",
            "vehicle_speed_std_kmh_canonical_mean",
            "hard_brakes_canonical_mean",
            "grid_mean_speed_kmh_mean",
            "grid_speed_std_kmh_mean",
            "grid_speed_std_kmh_ci95_half",
            "speed_drop_kmh_mean",
            "jam_fraction_pct_mean",
            "wave_detected_pct",
            "wave_speed_kmh_mean",
            "wave_speed_kmh_ci95_half",
            "period_diagnostic_s_mean",
            "period_diagnostic_s_ci95_half",
            "period_cycles_mean",
            "period_low_confidence",
            "total_collisions",
        ])
        for r in rows:
            writer.writerow([
                r["driver_params"],
                r["density_veh_per_km_target"],
                r["n_cars"],
                r["vehicle_mean_speed_kmh"]["mean"],
                r["vehicle_speed_std_kmh"]["mean"],
                r["hard_brake_events"]["mean"],
                r["mean_speed_kmh"]["mean"],
                r["speed_std_kmh"]["mean"],
                r["speed_std_kmh"]["ci95_half"],
                r["speed_drop_kmh"]["mean"],
                round((r["jam_fraction"]["mean"] or 0.0) * 100.0, 2),
                r["wave_detected_pct"],
                r["wave_speed_kmh"]["mean"],
                r["wave_speed_kmh"]["ci95_half"],
                r["oscillation_period_s"]["mean"],
                r["oscillation_period_s"]["ci95_half"],
                r["period_cycles"]["mean"],
                r["period_low_confidence"],
                r["total_collisions"],
            ])

    print(f"[density_sweep] Wrote {JSON_OUT}, {CSV_OUT}, and {FIG_OUT}")
    return payload


def main() -> None:
    parser = argparse.ArgumentParser(description="Phase 5 Part 3B: All-human density sweep (40-80 veh/km)")
    parser.add_argument("--workers", type=int, default=None)
    args = parser.parse_args()
    payload = run_density_sweep(n_workers=args.workers)
    print("\n=== DENSITY SWEEP SUMMARY (30 paired seeds) ===")
    for r in payload["summaries"]:
        ws = r["wave_speed_kmh"]
        ws_str = f"{ws['mean']:.1f} +/- {ws['ci95_half']:.1f}" if ws["mean"] is not None else "n/a"
        print(
            f"{r['driver_params']:10s} @ {r['density_veh_per_km_target']:2d} veh/km | "
            f"v={r['mean_speed_kmh']['mean']:5.1f} | std={r['speed_std_kmh']['mean']:5.1f} | "
            f"amp={r['speed_drop_kmh']['mean']:5.1f} | hb={r['hard_brake_events']['mean']:6.1f} | "
            f"jam={r['jam_fraction']['mean']*100:5.1f}% | det={r['wave_detected_pct']:5.1f}% | c={ws_str}"
        )
    print("\nCalibrated jam density (long window):", payload["calibrated_jam_density"]["rationale"])
    print("Calibrated jam density (early 400 s window):", payload["calibrated_jam_density_early_window"]["rationale"])


if __name__ == "__main__":
    main()
