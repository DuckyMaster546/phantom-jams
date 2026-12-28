"""Part 1 follow-up checks on NGSIM US-101:
1. Over-smoothing sensitivity across sEMA widths T = 0.5, 1.0, 1.5 s.
2. Post-smoothing gap sanity on all passenger-car leader-follower pairs.
3. Vehicle-class breakdown (cars-only vs trucks/motorcycles/mixed pairs).

Usage
-----
    python phase5_trajectories/smoothing_check.py

Writes:
    phase5_trajectories/results/ngsim_smoothing_sensitivity.json
    phase5_trajectories/figures/ngsim_smoothing_sensitivity.png
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase5_trajectories.loader import (
    DEFAULT_RAW,
    DT_S,
    MAINLINE_LANES,
    MIN_PAIR_FRAMES,
    PASSENGER_CAR_CLASS,
    add_kinematics,
    load_raw,
)

HERE = Path(__file__).resolve().parent
OUT_JSON = HERE / "results" / "ngsim_smoothing_sensitivity.json"
OUT_FIG = HERE / "figures" / "ngsim_smoothing_sensitivity.png"
T_VALUES = (0.5, 1.0, 1.5)
CHOSEN_T_S = 1.0
MIN_CLEAN_GAP_M = 1.0

CLASS_NAMES = {1: "motorcycle", 2: "auto", 3: "truck"}


def summarize_accel_and_waves(df: pd.DataFrame, T_s: float) -> dict:
    """Compute signed/absolute accel/decel percentiles and wave speed-drop amplitude."""
    a = df["a_smooth_mps2"].to_numpy(dtype=float)
    a = a[np.isfinite(a)]
    abs_a = np.abs(a)
    decel = -a[a < 0.0]
    accel = a[a > 0.0]

    ml = df[df["lane_id"].isin(MAINLINE_LANES)]
    v_kmh = ml["v_smooth_mps"].to_numpy(dtype=float) * 3.6
    v_kmh = v_kmh[np.isfinite(v_kmh)]

    grp_v = ml.groupby(["period", "vehicle_id"])["v_smooth_mps"].agg(["min", "max", "count"])
    sng = grp_v[(grp_v["count"] >= 200) & (grp_v["min"] < 5.0) & (grp_v["max"] > 10.0)]
    amp_kmh = (sng["max"] - sng["min"]).to_numpy(dtype=float) * 3.6

    return {
        "T_s": float(T_s),
        "signed_a_mps2": {
            "min": float(np.min(a)),
            "p0.1": float(np.quantile(a, 0.001)),
            "p1": float(np.quantile(a, 0.01)),
            "p5": float(np.quantile(a, 0.05)),
            "p50": float(np.quantile(a, 0.50)),
            "p95": float(np.quantile(a, 0.95)),
            "p99": float(np.quantile(a, 0.99)),
            "p99.9": float(np.quantile(a, 0.999)),
            "max": float(np.max(a)),
        },
        "abs_a_mps2": {
            "p50": float(np.quantile(abs_a, 0.50)),
            "p95": float(np.quantile(abs_a, 0.95)),
            "p99": float(np.quantile(abs_a, 0.99)),
            "p99.9": float(np.quantile(abs_a, 0.999)),
            "max": float(np.max(abs_a)),
            "std": float(np.std(a)),
            "fraction_above_4": float(np.mean(abs_a > 4.0)),
        },
        "decel_magnitude_mps2": {
            "p50": float(np.quantile(decel, 0.50)),
            "p95": float(np.quantile(decel, 0.95)),
            "p99": float(np.quantile(decel, 0.99)),
            "p99.9": float(np.quantile(decel, 0.999)),
            "max": float(np.max(decel)),
        },
        "accel_magnitude_mps2": {
            "p50": float(np.quantile(accel, 0.50)),
            "p95": float(np.quantile(accel, 0.95)),
            "p99": float(np.quantile(accel, 0.99)),
            "p99.9": float(np.quantile(accel, 0.999)),
            "max": float(np.max(accel)),
        },
        "wave_speed_drop_kmh": {
            "stop_and_go_vehicle_count": int(len(sng)),
            "median": float(np.median(amp_kmh)),
            "iqr": [float(np.quantile(amp_kmh, 0.25)), float(np.quantile(amp_kmh, 0.75))],
            "mainline_p95_minus_p05": float(np.quantile(v_kmh, 0.95) - np.quantile(v_kmh, 0.05)),
        },
    }


def analyze_pairs_class_and_gaps(df: pd.DataFrame, min_clean_gap_m: float = MIN_CLEAN_GAP_M) -> dict:
    """Compute vehicle-class pair breakdown and post-smoothing gap sanity on cars-only pairs."""
    cols = [
        "period", "vehicle_id", "global_time", "lane_id", "v_class",
        "y_m", "y_smooth_m", "length_m", "preceding",
    ]
    d = df[cols].copy()
    leaders = d[
        ["period", "global_time", "vehicle_id", "lane_id", "v_class", "y_m", "y_smooth_m", "length_m"]
    ].rename(
        columns={
            "vehicle_id": "leader_id",
            "lane_id": "leader_lane",
            "v_class": "leader_class",
            "y_m": "leader_y_m",
            "y_smooth_m": "leader_y_smooth_m",
            "length_m": "leader_length_m",
        }
    )
    m = d.rename(columns={"vehicle_id": "follower_id", "preceding": "leader_id"})
    m = m[m["leader_id"] > 0].merge(leaders, on=["period", "global_time", "leader_id"], how="inner")

    gap_raw = m["leader_y_m"] - m["leader_length_m"] - m["y_m"]
    gap_sm = m["leader_y_smooth_m"] - m["leader_length_m"] - m["y_smooth_m"]
    ok = m["lane_id"].isin(MAINLINE_LANES) & (m["leader_lane"] == m["lane_id"]) & (gap_raw > 0.0)
    m = m[ok].copy()
    m["gap_raw_m"] = gap_raw[ok]
    m["gap_smooth_m"] = gap_sm[ok]
    m = m.sort_values(["period", "follower_id", "global_time"]).reset_index(drop=True)

    same = (
        (m["period"] == m["period"].shift())
        & (m["follower_id"] == m["follower_id"].shift())
        & (m["leader_id"] == m["leader_id"].shift())
        & (m["lane_id"] == m["lane_id"].shift())
        & ((m["global_time"] - m["global_time"].shift()) == 100)
    )
    m["run_id"] = (~same).cumsum()
    runs = m.groupby("run_id").agg(
        period=("period", "first"),
        follower_id=("follower_id", "first"),
        leader_id=("leader_id", "first"),
        n_frames=("global_time", "size"),
        follower_class=("v_class", "first"),
        leader_class=("leader_class", "first"),
        min_gap_raw_m=("gap_raw_m", "min"),
        min_gap_smooth_m=("gap_smooth_m", "min"),
    )
    runs = runs[runs["n_frames"] >= MIN_PAIR_FRAMES].reset_index(drop=True)

    pair_class_counts = {}
    for (fc, lc), cnt in runs.groupby(["follower_class", "leader_class"]).size().items():
        key = f"{CLASS_NAMES.get(int(fc), str(fc))}_following_{CLASS_NAMES.get(int(lc), str(lc))}"
        pair_class_counts[key] = int(cnt)

    cars = runs[
        (runs["follower_class"] == PASSENGER_CAR_CLASS)
        & (runs["leader_class"] == PASSENGER_CAR_CLASS)
    ]
    truck_involved = int(((runs["follower_class"] == 3) | (runs["leader_class"] == 3)).sum())
    moto_involved = int(((runs["follower_class"] == 1) | (runs["leader_class"] == 1)).sum())
    non_car_excluded = int(len(runs) - len(cars))

    n_le_0 = int((cars["min_gap_smooth_m"] <= 0.0).sum())
    n_lt_1 = int((cars["min_gap_smooth_m"] < min_clean_gap_m).sum())
    n_clean = int((cars["min_gap_smooth_m"] >= min_clean_gap_m).sum())
    clean_cars = cars[cars["min_gap_smooth_m"] >= min_clean_gap_m]

    return {
        "vehicle_class_breakdown": {
            "all_class_pairs": int(len(runs)),
            "cars_only_pairs": int(len(cars)),
            "non_car_excluded_pairs": non_car_excluded,
            "truck_involved_pairs": truck_involved,
            "motorcycle_involved_pairs": moto_involved,
            "by_pair_type": pair_class_counts,
        },
        "gap_sanity_cars_only_after_smoothing": {
            "cars_only_before_gap_filter": int(len(cars)),
            "min_gap_smooth_m_overall": float(cars["min_gap_smooth_m"].min()),
            "pairs_with_min_gap_le_0m": n_le_0,
            "pairs_with_min_gap_lt_1m": n_lt_1,
            "pairs_with_raw_min_gap_lt_1m": int((cars["min_gap_raw_m"] < min_clean_gap_m).sum()),
            "action": f"Dropped all {n_lt_1} pairs with smoothed min_gap < {min_clean_gap_m:.1f} m (includes all {n_le_0} pairs with min_gap <= 0 m).",
            "clean_cars_only_pairs": n_clean,
            "clean_unique_followers": int(clean_cars.groupby(["period", "follower_id"]).ngroups),
            "clean_min_gap_m": float(clean_cars["min_gap_smooth_m"].min()),
        },
    }


def make_comparison_figure(
    dfs_by_T: dict[float, pd.DataFrame],
    sample_key: tuple[int, int],
    out_path: Path,
) -> None:
    """Plot accel distributions and one stop-and-go speed/accel trace across T = 0.5, 1.0, 1.5 s."""
    fig, axes = plt.subplots(1, 3, figsize=(14.5, 4.4), dpi=160)
    colors = {0.5: "#d95f02", 1.0: "#1b9e77", 1.5: "#7570b3"}
    styles = {0.5: "-", 1.0: "-", 1.5: "--"}

    # Panel A: Signed acceleration distribution (log density)
    ax = axes[0]
    bins = np.linspace(-4.5, 4.5, 181)
    centers = 0.5 * (bins[:-1] + bins[1:])
    for T in T_VALUES:
        a = dfs_by_T[T]["a_smooth_mps2"].to_numpy(dtype=float)
        a = a[np.isfinite(a)]
        hist, _ = np.histogram(a, bins=bins, density=True)
        hist = np.maximum(hist, 1e-6)
        lw = 2.1 if T == CHOSEN_T_S else 1.5
        label = f"T = {T:.1f} s (chosen)" if T == CHOSEN_T_S else f"T = {T:.1f} s"
        ax.semilogy(centers, hist, color=colors[T], linestyle=styles[T], linewidth=lw, label=label)
    ax.axvline(-2.0, color="#666666", linestyle=":", linewidth=1.0, label="Hard brake (-2 m/s²)")
    ax.set_xlabel("Smoothed acceleration (m/s²)")
    ax.set_ylabel("Probability density (log scale)")
    ax.set_title("A. Acceleration distribution across T")
    ax.set_xlim(-4.5, 4.5)
    ax.grid(True, alpha=0.25)
    ax.legend(fontsize=8.5, frameon=False)

    # Panel B & C: One stop-and-go vehicle's speed & acceleration traces
    period, vid = sample_key
    ax_v, ax_a = axes[1], axes[2]
    # Raw speed (from v_vel_mps / position diff) as light background
    sub0 = dfs_by_T[1.0]
    sub0 = sub0[(sub0["period"] == period) & (sub0["vehicle_id"] == vid)].sort_values("global_time")
    t_rel = (sub0["global_time"].to_numpy(dtype=float) - float(sub0["global_time"].iloc[0])) / 1000.0
    ax_v.plot(t_rel, sub0["v_raw_mps"].to_numpy() * 3.6, color="#bbbbbb", linewidth=0.8, alpha=0.7, label="Raw diff")
    ax_a.plot(t_rel, np.clip(sub0["a_raw_mps2"].to_numpy(), -6, 6), color="#cccccc", linewidth=0.6, alpha=0.6, label="Raw diff (clipped)")

    for T in T_VALUES:
        sub = dfs_by_T[T]
        sub = sub[(sub["period"] == period) & (sub["vehicle_id"] == vid)].sort_values("global_time")
        lw = 2.0 if T == CHOSEN_T_S else 1.4
        label = f"T = {T:.1f} s (chosen)" if T == CHOSEN_T_S else f"T = {T:.1f} s"
        ax_v.plot(t_rel, sub["v_smooth_mps"].to_numpy() * 3.6, color=colors[T], linestyle=styles[T], linewidth=lw, label=label)
        ax_a.plot(t_rel, sub["a_smooth_mps2"].to_numpy(), color=colors[T], linestyle=styles[T], linewidth=lw, label=label)

    ax_v.set_xlabel("Time in trajectory (s)")
    ax_v.set_ylabel("Speed (km/h)")
    ax_v.set_title(f"B. Stop-and-go speed trace (P{period}, veh {vid})")
    ax_v.grid(True, alpha=0.25)
    ax_v.legend(fontsize=8.0, frameon=False, loc="best")

    ax_a.axhline(0.0, color="#888888", linewidth=0.8)
    ax_a.axhline(-2.0, color="#666666", linestyle=":", linewidth=1.0)
    ax_a.set_xlabel("Time in trajectory (s)")
    ax_a.set_ylabel("Acceleration (m/s²)")
    ax_a.set_title(f"C. Acceleration trace (P{period}, veh {vid})")
    ax_a.set_ylim(-5.0, 4.0)
    ax_a.grid(True, alpha=0.25)
    ax_a.legend(fontsize=8.0, frameon=False, loc="best")

    fig.suptitle(
        "NGSIM US-101 sEMA Smoothing Sensitivity Check (T = 0.5, 1.0, 1.5 s)",
        fontsize=12.0,
        fontweight="bold",
        y=1.02,
    )
    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def run_check(raw_path: Path = DEFAULT_RAW, out_json: Path = OUT_JSON, out_fig: Path = OUT_FIG) -> dict:
    df_raw, _ = load_raw(raw_path)
    dfs_by_T = {}
    by_T_summary = {}
    for T in T_VALUES:
        df_t = add_kinematics(df_raw.copy(), T=T)
        dfs_by_T[T] = df_t
        by_T_summary[f"{T:.1f}"] = summarize_accel_and_waves(df_t, T)

    pair_checks = analyze_pairs_class_and_gaps(dfs_by_T[CHOSEN_T_S], min_clean_gap_m=MIN_CLEAN_GAP_M)

    # Pick a clear stop-and-go vehicle from Period 2 (e.g., vehicle 406 from loader summary, or best S&G)
    sample_key = (2, 406)
    sub_check = dfs_by_T[1.0]
    if len(sub_check[(sub_check["period"] == 2) & (sub_check["vehicle_id"] == 406)]) < 200:
        ml = sub_check[sub_check["lane_id"].isin(MAINLINE_LANES)]
        grp = ml.groupby(["period", "vehicle_id"])["v_smooth_mps"].agg(["min", "max", "count"])
        cand = grp[(grp["count"] >= 400) & (grp["min"] < 2.0) & (grp["max"] > 14.0)]
        sample_key = tuple(int(x) for x in cand.index[0])

    make_comparison_figure(dfs_by_T, sample_key, out_fig)

    out = {
        "chosen_T_s": CHOSEN_T_S,
        "choice_reason": (
            "T = 1.0 s removes unphysical NGSIM camera-tracking spikes that T = 0.5 s still passes "
            "(min accel -26.6 m/s^2 and max +15.8 m/s^2 at T = 0.5 s, vs -9.2 / +6.3 m/s^2 and "
            "0.0038% frames above 4 m/s^2 at T = 1.0 s), while avoiding the heavier braking-peak "
            "blunting of T = 1.5 s (p99.9 |a| = 1.83 m/s^2). Stop-and-go wave speed-drop amplitude "
            "changes by only 1.5 km/h (3.2%, 45.4 vs 47.0 km/h median) between T = 0.5 s and T = 1.0 s, "
            "and IDM calibration fits closed-loop spacing (position), not acceleration."
        ),
        "sample_vehicle": {"period": sample_key[0], "vehicle_id": sample_key[1]},
        "by_T_s": by_T_summary,
        **pair_checks,
    }
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(out, indent=2) + "\n")
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description="Run NGSIM US-101 smoothing sensitivity & gap/class checks.")
    parser.add_argument("--raw", type=Path, default=DEFAULT_RAW)
    parser.add_argument("--out-json", type=Path, default=OUT_JSON)
    parser.add_argument("--out-fig", type=Path, default=OUT_FIG)
    args = parser.parse_args()
    out = run_check(args.raw, args.out_json, args.out_fig)
    print(json.dumps({
        "chosen_T_s": out["chosen_T_s"],
        "clean_cars_only_pairs": out["gap_sanity_cars_only_after_smoothing"]["clean_cars_only_pairs"],
        "pairs_dropped_gap_lt_1m": out["gap_sanity_cars_only_after_smoothing"]["pairs_with_min_gap_lt_1m"],
        "pairs_gap_le_0m": out["gap_sanity_cars_only_after_smoothing"]["pairs_with_min_gap_le_0m"],
        "out_json": str(args.out_json),
        "out_fig": str(args.out_fig),
    }, indent=2))


if __name__ == "__main__":
    main()
