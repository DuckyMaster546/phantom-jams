"""NGSIM US-101 trajectory loader, smoothing, and leader-follower pair extraction.

Steps
-----
1. Read ``data/raw/ngsim_us101.csv`` (downloaded by ``download_ngsim.py``).
2. Drop exact duplicate rows. The public Socrata export repeats some rows
   exactly; see ``checksums.json`` for the counts.
3. Identify the three 15-minute recording periods. Vehicle IDs restart in each
   period (dataset metadata: "REPEATS ARE NOT ASSOCIATED"), so a vehicle is
   keyed by ``(period, vehicle_id)``. The period is recovered from the frame
   clock ``global_time - 100 * frame_id``, which is constant within a period.
4. Convert imperial units to SI.
5. Smooth the longitudinal position with the symmetric exponential moving
   average (sEMA) of Thiemann, Treiber and Kesting (2008), then differentiate
   with central differences to get speed and acceleration.
6. Extract lane-wise leader-follower pairs on mainline lanes 1-5.

Smoothing
---------
Thiemann et al., "Estimating Acceleration and Lane-Changing Dynamics from Next
Generation Simulation Trajectory Data", Transportation Research Record 2088,
2008, doi:10.3141/2088-10 (also arXiv:0804.0108). With smoothing width T and
step dt, Delta = T / dt and

    y_s(i) = sum_k y(i + k) exp(-|k| / Delta) / sum_k exp(-|k| / Delta),
    k = -D..D,  D = 3 Delta.

Thiemann et al. shrink D near trajectory ends so the window stays symmetric,
which leaves the endpoints unsmoothed. Here the trajectory is instead padded
at both ends by odd reflection (2*y_end - y_mirrored), which keeps the window
full and symmetric and keeps a constant-speed trajectory unchanged. We use
T = 1.0 s (Delta = 10 frames at 10 Hz).

Speed and acceleration come from central differences of the smoothed position:

    v(i) = (y_s(i+1) - y_s(i-1)) / (2 dt)
    a(i) = (y_s(i+1) - 2 y_s(i) + y_s(i-1)) / dt^2

so the three series are physically consistent. One-sided differences are used
at the two endpoints.

Usage
-----
    python phase5_trajectories/loader.py

writes ``results/ngsim_us101_summary.json`` and
``figures/ngsim_smoothing_before_after.png``.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parent
DEFAULT_RAW = REPO_ROOT / "data" / "raw" / "ngsim_us101.csv"
SUMMARY_PATH = HERE / "results" / "ngsim_us101_summary.json"
FIGURE_PATH = HERE / "figures" / "ngsim_smoothing_before_after.png"

FT_TO_M = 0.3048
DT_S = 0.1
SMOOTHING_T_S = 1.0
MAINLINE_LANES = (1, 2, 3, 4, 5)
PASSENGER_CAR_CLASS = 2  # v_Class: 1 = motorcycle, 2 = auto, 3 = truck
MIN_PAIR_FRAMES = 150  # 150 frames at 10 Hz = 14.9 s between first and last sample
PERIOD_LABELS = {
    0: "period_1",
    1: "period_2",
    2: "period_3",
}


# ---------------------------------------------------------------- units
def ft_to_m(x):
    return np.asarray(x, dtype=float) * FT_TO_M if not np.isscalar(x) else float(x) * FT_TO_M


def ms_to_s(t):
    return np.asarray(t, dtype=float) / 1000.0 if not np.isscalar(t) else float(t) / 1000.0


# ---------------------------------------------------------------- loading
def load_raw(path: Path = DEFAULT_RAW) -> tuple[pd.DataFrame, dict]:
    """Read the raw CSV, drop exact duplicates, assign periods, convert to SI."""
    df = pd.read_csv(path)
    rows_downloaded = int(len(df))
    df = df.drop_duplicates().copy()
    rows_unique = int(len(df))

    clock = df["global_time"] - 100 * df["frame_id"]
    origins = sorted(clock.unique())
    period_of = {origin: i + 1 for i, origin in enumerate(origins)}
    df["period"] = clock.map(period_of).astype(int)

    df = df.sort_values(["period", "vehicle_id", "global_time"]).reset_index(drop=True)

    df["y_m"] = df["local_y"] * FT_TO_M
    df["x_m"] = df["local_x"] * FT_TO_M
    df["length_m"] = df["v_length"] * FT_TO_M
    df["v_vel_mps"] = df["v_vel"] * FT_TO_M
    df["v_acc_mps2"] = df["v_acc"] * FT_TO_M
    df["space_headway_m"] = df["space_headway"] * FT_TO_M
    t0 = df.groupby("period")["global_time"].transform("min")
    df["t_s"] = (df["global_time"] - t0) / 1000.0

    info = {
        "rows_downloaded": rows_downloaded,
        "exact_duplicate_rows_dropped": rows_downloaded - rows_unique,
        "rows_after_dropping_exact_duplicates": rows_unique,
        "period_frame_clock_origins_ms": [int(o) for o in origins],
    }
    return df, info


# ---------------------------------------------------------------- smoothing
def sema_smooth(y: np.ndarray, T: float = SMOOTHING_T_S, dt: float = DT_S) -> np.ndarray:
    """Symmetric exponential moving average with odd-reflection padding."""
    y = np.asarray(y, dtype=float)
    n = len(y)
    if n < 3:
        return y.copy()
    delta = T / dt
    D = int(np.ceil(3 * delta))
    p = min(D, n - 1)
    left = 2.0 * y[0] - y[p:0:-1]
    right = 2.0 * y[-1] - y[-2 : -p - 2 : -1]
    padded = np.concatenate([left, y, right])
    k = np.arange(-D, D + 1)
    w = np.exp(-np.abs(k) / delta)
    w /= w.sum()
    out = np.empty(n)
    for i in range(n):
        c = p + i
        out[i] = np.dot(w, padded[c - D : c + D + 1])
    return out


def central_derivatives(y: np.ndarray, dt: float = DT_S) -> tuple[np.ndarray, np.ndarray]:
    """Speed and acceleration from central differences (one-sided at ends)."""
    y = np.asarray(y, dtype=float)
    n = len(y)
    v = np.full(n, np.nan)
    a = np.full(n, np.nan)
    if n < 3:
        return v, a
    v[1:-1] = (y[2:] - y[:-2]) / (2.0 * dt)
    a[1:-1] = (y[2:] - 2.0 * y[1:-1] + y[:-2]) / dt**2
    v[0] = (y[1] - y[0]) / dt
    v[-1] = (y[-1] - y[-2]) / dt
    a[0] = a[1]
    a[-1] = a[-2]
    return v, a


def jerk(a: np.ndarray, dt: float = DT_S) -> np.ndarray:
    a = np.asarray(a, dtype=float)
    j = np.full(len(a), np.nan)
    if len(a) >= 3:
        j[1:-1] = (a[2:] - a[:-2]) / (2.0 * dt)
    return j


def add_kinematics(df: pd.DataFrame, T: float = SMOOTHING_T_S) -> pd.DataFrame:
    """Add raw and smoothed position, speed and acceleration columns (SI)."""
    df = df.sort_values(["period", "vehicle_id", "global_time"]).reset_index(drop=True)
    n = len(df)
    cols = {c: np.full(n, np.nan) for c in ("y_smooth_m", "v_raw_mps", "a_raw_mps2", "v_smooth_mps", "a_smooth_mps2")}
    for _, idx in df.groupby(["period", "vehicle_id"], sort=False).indices.items():
        y = df["y_m"].to_numpy()[idx]
        ys = sema_smooth(y, T=T)
        vr, ar = central_derivatives(y)
        vs, as_ = central_derivatives(ys)
        cols["y_smooth_m"][idx] = ys
        cols["v_raw_mps"][idx] = vr
        cols["a_raw_mps2"][idx] = ar
        cols["v_smooth_mps"][idx] = vs
        cols["a_smooth_mps2"][idx] = as_
    for c, values in cols.items():
        df[c] = values
    return df


# ---------------------------------------------------------------- pairs
def extract_leader_follower_pairs(
    df: pd.DataFrame,
    min_frames: int = MIN_PAIR_FRAMES,
    lanes: tuple[int, ...] = MAINLINE_LANES,
    vehicle_class: int | None = PASSENGER_CAR_CLASS,
    dt_ms: int = 100,
) -> pd.DataFrame:
    """Lane-wise leader-follower runs that stay together for >= min_frames.

    A run is a maximal sequence of consecutive frames (step dt_ms) in which
    - the follower's NGSIM ``preceding`` leader is the same vehicle,
    - follower and leader are both in the same lane, and that lane is one of
      ``lanes``,
    - neither vehicle changes lane during the run (implied by a constant lane),
    - the bumper-to-bumper gap (leader front minus leader length minus
      follower front) is positive,
    - both vehicles have ``vehicle_class`` (None keeps every class).
    Runs shorter than ``min_frames`` frames are dropped.
    """
    cols = ["period", "vehicle_id", "global_time", "lane_id", "v_class", "y_m", "length_m", "preceding"]
    d = df[cols].copy()
    leaders = d[["period", "global_time", "vehicle_id", "lane_id", "v_class", "y_m", "length_m"]].rename(
        columns={
            "vehicle_id": "leader_id",
            "lane_id": "leader_lane",
            "v_class": "leader_class",
            "y_m": "leader_y_m",
            "length_m": "leader_length_m",
        }
    )
    m = d.rename(columns={"vehicle_id": "follower_id", "preceding": "leader_id"})
    m = m[m["leader_id"] > 0]
    m = m.merge(leaders, on=["period", "global_time", "leader_id"], how="inner")

    gap = m["leader_y_m"] - m["leader_length_m"] - m["y_m"]
    ok = (
        m["lane_id"].isin(lanes)
        & (m["leader_lane"] == m["lane_id"])
        & (gap > 0)
    )
    if vehicle_class is not None:
        ok &= (m["v_class"] == vehicle_class) & (m["leader_class"] == vehicle_class)
    m = m[ok].copy()
    m["gap_m"] = gap[ok]
    m = m.sort_values(["period", "follower_id", "global_time"]).reset_index(drop=True)

    same_as_prev = (
        (m["period"] == m["period"].shift())
        & (m["follower_id"] == m["follower_id"].shift())
        & (m["leader_id"] == m["leader_id"].shift())
        & (m["lane_id"] == m["lane_id"].shift())
        & ((m["global_time"] - m["global_time"].shift()) == dt_ms)
    )
    m["run_id"] = (~same_as_prev).cumsum()

    runs = m.groupby("run_id").agg(
        period=("period", "first"),
        follower_id=("follower_id", "first"),
        leader_id=("leader_id", "first"),
        lane_id=("lane_id", "first"),
        start_time_ms=("global_time", "min"),
        end_time_ms=("global_time", "max"),
        n_frames=("global_time", "size"),
        min_gap_m=("gap_m", "min"),
        mean_gap_m=("gap_m", "mean"),
    )
    runs = runs[runs["n_frames"] >= min_frames].reset_index(drop=True)
    runs["duration_s"] = (runs["end_time_ms"] - runs["start_time_ms"]) / 1000.0
    return runs


# ---------------------------------------------------------------- summary + figure
def _stats(x: np.ndarray) -> dict:
    x = np.abs(np.asarray(x, dtype=float))
    x = x[np.isfinite(x)]
    return {
        "max_abs": float(np.max(x)),
        "p99_9_abs": float(np.quantile(x, 0.999)),
        "p99_abs": float(np.quantile(x, 0.99)),
        "std": float(np.std(x)),
        "fraction_abs_above_4": float(np.mean(x > 4.0)),
    }


def local_time_strings(df: pd.DataFrame) -> dict:
    out = {}
    for p, grp in df.groupby("period"):
        t0 = pd.to_datetime(grp["global_time"].min(), unit="ms", utc=True).tz_convert("America/Los_Angeles")
        t1 = pd.to_datetime(grp["global_time"].max(), unit="ms", utc=True).tz_convert("America/Los_Angeles")
        out[str(int(p))] = {
            "start_local": t0.strftime("%Y-%m-%d %H:%M:%S %Z"),
            "end_local": t1.strftime("%Y-%m-%d %H:%M:%S %Z"),
            "rows": int(len(grp)),
            "vehicle_ids": int(grp["vehicle_id"].nunique()),
        }
    return out


def build_summary(df: pd.DataFrame, info: dict, pairs: pd.DataFrame) -> dict:
    lane_counts = {str(int(k)): int(v) for k, v in df["lane_id"].value_counts().sort_index().items()}
    class_counts = {str(int(k)): int(v) for k, v in df["v_class"].value_counts().sort_index().items()}
    trajectories = int(df.groupby(["period", "vehicle_id"]).ngroups)

    jr = []
    js = []
    for _, idx in df.groupby(["period", "vehicle_id"], sort=False).indices.items():
        jr.append(jerk(df["a_raw_mps2"].to_numpy()[idx]))
        js.append(jerk(df["a_smooth_mps2"].to_numpy()[idx]))
    jr = np.concatenate(jr)
    js = np.concatenate(js)

    raw_a = _stats(df["a_raw_mps2"].to_numpy())
    sm_a = _stats(df["a_smooth_mps2"].to_numpy())
    published_a = _stats(df["v_acc_mps2"].to_numpy())

    pair_by_period = {str(int(k)): int(v) for k, v in pairs["period"].value_counts().sort_index().items()}
    pair_by_lane = {str(int(k)): int(v) for k, v in pairs["lane_id"].value_counts().sort_index().items()}

    return {
        "dataset": "NGSIM US-101 (data.transportation.gov 8ect-6jqj, location = 'us-101')",
        "rows": info,
        "unique_vehicle_ids_across_periods": int(df["vehicle_id"].nunique()),
        "vehicle_trajectories_period_and_id": trajectories,
        "note_vehicle_ids": (
            "Vehicle IDs restart in each of the three recording periods and repeats are not the "
            "same vehicle, so trajectories are counted by (period, vehicle_id)."
        ),
        "recording_periods": local_time_strings(df),
        "rows_by_lane": lane_counts,
        "lane_note": (
            "Lanes 1-5 are the mainline lanes (1 = farthest left). Lane 6 is the auxiliary lane, "
            "lane 7 the Ventura Blvd on-ramp, lane 8 the Cahuenga Blvd off-ramp."
        ),
        "rows_by_vehicle_class": class_counts,
        "vehicle_class_note": "v_Class: 1 = motorcycle, 2 = auto, 3 = truck.",
        "smoothing": {
            "method": "symmetric exponential moving average (Thiemann, Treiber and Kesting 2008) on longitudinal position, odd-reflection padding at trajectory ends, then central differences",
            "T_s": SMOOTHING_T_S,
            "dt_s": DT_S,
        },
        "acceleration_mps2": {
            "raw_from_position": raw_a,
            "smoothed": sm_a,
            "published_v_acc_column": published_a,
            "published_v_acc_note": "The published v_Acc column is bounded; raw_from_position is the second central difference of the unsmoothed Local_Y.",
        },
        "jerk_mps3": {
            "raw_from_position": _stats(jr),
            "smoothed": _stats(js),
        },
        "leader_follower_pairs": {
            "definition": (
                "Same mainline lane (1-5), same leader (NGSIM preceding field), consecutive 0.1 s frames, "
                "no lane change by follower or leader, positive bumper gap, both vehicles passenger cars (v_Class 2), "
                f"at least {MIN_PAIR_FRAMES} frames."
            ),
            "min_frames": MIN_PAIR_FRAMES,
            "count": int(len(pairs)),
            "by_period": pair_by_period,
            "by_lane": pair_by_lane,
            "median_duration_s": float(pairs["duration_s"].median()) if len(pairs) else None,
            "unique_followers": int(pairs.groupby(["period", "follower_id"]).ngroups) if len(pairs) else 0,
        },
    }


def choose_example_vehicles(df: pd.DataFrame, n: int = 4) -> list[tuple[int, int]]:
    """Pick long passenger-car trajectories with large raw acceleration spikes."""
    rows = []
    for (p, vid), g in df.groupby(["period", "vehicle_id"], sort=True):
        if len(g) < 400 or (g["v_class"] != PASSENGER_CAR_CLASS).any():
            continue
        if not g["lane_id"].isin(MAINLINE_LANES).all():
            continue
        rows.append((float(np.nanmax(np.abs(g["a_raw_mps2"].to_numpy()))), int(p), int(vid)))
    rows.sort(key=lambda r: (-r[0], r[1], r[2]))
    chosen = []
    used_periods = set()
    for _, p, vid in rows:
        if p in used_periods:
            continue
        chosen.append((p, vid))
        used_periods.add(p)
        if len(chosen) == n:
            break
    for _, p, vid in rows:
        if len(chosen) == n:
            break
        if (p, vid) not in chosen:
            chosen.append((p, vid))
    return chosen


def plot_before_after(df: pd.DataFrame, vehicles: list[tuple[int, int]], out: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(len(vehicles), 2, figsize=(11, 2.6 * len(vehicles)), sharex=False)
    for row, (p, vid) in enumerate(vehicles):
        g = df[(df["period"] == p) & (df["vehicle_id"] == vid)].sort_values("global_time")
        t = (g["global_time"].to_numpy() - g["global_time"].iloc[0]) / 1000.0
        ax_v, ax_a = axes[row]
        ax_v.plot(t, g["v_raw_mps"], color="0.6", lw=0.8, label="raw (from position)")
        ax_v.plot(t, g["v_smooth_mps"], color="C0", lw=1.4, label="smoothed")
        ax_v.set_ylabel("speed (m/s)")
        ax_v.set_title(f"Period {p}, vehicle {vid}: speed", fontsize=10)
        ax_a.plot(t, g["a_raw_mps2"], color="0.6", lw=0.8, label="raw (from position)")
        ax_a.plot(t, g["a_smooth_mps2"], color="C3", lw=1.4, label="smoothed")
        ax_a.set_ylabel("accel. (m/s²)")
        ax_a.set_title(f"Period {p}, vehicle {vid}: acceleration", fontsize=10)
        lim = np.nanquantile(np.abs(g["a_smooth_mps2"]), 1.0) * 3
        ax_a.set_ylim(-max(lim, 6), max(lim, 6))
        if row == 0:
            ax_v.legend(fontsize=8, loc="best")
            ax_a.legend(fontsize=8, loc="best")
        if row == len(vehicles) - 1:
            ax_v.set_xlabel("time since trajectory start (s)")
            ax_a.set_xlabel("time since trajectory start (s)")
    fig.suptitle(
        "NGSIM US-101: raw vs sEMA-smoothed speed and acceleration (T = 1.0 s)", fontsize=12
    )
    fig.tight_layout()
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=130)
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Build the NGSIM US-101 loader summary and smoothing figure.")
    parser.add_argument("--raw", type=Path, default=DEFAULT_RAW)
    parser.add_argument("--summary", type=Path, default=SUMMARY_PATH)
    parser.add_argument("--figure", type=Path, default=FIGURE_PATH)
    args = parser.parse_args(argv)

    df, info = load_raw(args.raw)
    df = add_kinematics(df)
    pairs = extract_leader_follower_pairs(df)
    summary = build_summary(df, info, pairs)
    vehicles = choose_example_vehicles(df)
    summary["figure_vehicles"] = [{"period": p, "vehicle_id": v} for p, v in vehicles]
    plot_before_after(df, vehicles, args.figure)
    args.summary.parent.mkdir(parents=True, exist_ok=True)
    args.summary.write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
