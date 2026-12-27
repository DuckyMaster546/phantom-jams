"""
Backward-moving stop-and-go wave detector -- Phase 1, Phantom Jams on the 405
=============================================================================

Input: a (time x station) speed grid for ONE direction of I-405, with the
stations ordered south -> north by absolute postmile (from pems_loader).

Steps
-----
1. Congestion cells. A cell is "congested" when its speed is below a threshold
   (default 45 km/h, about 28 mph). Missing speeds are never congested.

2. Wave components. Congested cells that touch each other (8-connected: up,
   down, left, right and diagonals) form one component. A stop-and-go wave is a
   diagonal stripe on the time-space plot, and diagonal cells touch at corners,
   so diagonal connections are needed to keep one wave in one piece.

3. Propagation speed. For each component, take the median postmile of its
   congested cells at every time step, then fit a straight line
       postmile = a + b * time
   by least squares. The slope b (miles per hour) times 1.609344 is the
   propagation speed in km/h, measured along increasing postmile:
       b > 0  the slowdown moves northward
       b < 0  the slowdown moves southward
       b ~ 0  the slowdown stays at one place (a fixed bottleneck)

4. Upstream or not. "Upstream" means opposite to the traffic flow.
       Northbound (N): traffic drives toward INCREASING postmile,
                       so upstream = postmile decreasing, slope < 0.
       Southbound (S): traffic drives toward DECREASING postmile,
                       so upstream = postmile increasing, slope > 0.
   We define the upstream-signed speed
       v_upstream = slope_kmh        for northbound
       v_upstream = -slope_kmh       for southbound
   so a backward-moving wave is NEGATIVE in both directions. A wave is an
   upstream stop-and-go wave when v_upstream is inside the band
   [upstream_min_kmh, upstream_max_kmh] (default -25 to -10 km/h; classic
   phantom jams move backward at roughly 15-20 km/h).

5. Incidents. If any cell of the component lies inside the incident mask
   (near a CHP incident in space and time), the wave is "incident-linked".
   An upstream wave that does not overlap any recorded incident is a
   CANDIDATE phantom jam. Candidates still need checking for lane closures
   and other causes that CHP logs may miss.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

MILES_TO_KM = 1.609344


@dataclass
class DetectorConfig:
    congestion_threshold_kmh: float = 45.0
    upstream_min_kmh: float = -25.0   # most negative upstream speed accepted
    upstream_max_kmh: float = -10.0   # least negative upstream speed accepted
    min_duration_min: float = 20.0    # component must last at least this long
    min_stations: int = 3             # and touch at least this many stations
    min_r_squared: float = 0.6        # and be reasonably straight on the plot
    connectivity: int = 8


# ---------------------------------------------------------------------------
# Connected components (8- or 4-connected), no scipy needed
# ---------------------------------------------------------------------------
def label_components(mask: np.ndarray, connectivity: int = 8) -> tuple[np.ndarray, int]:
    """Label connected True cells. Returns (labels, count); 0 = not in any component."""
    mask = np.asarray(mask, dtype=bool)
    labels = np.zeros(mask.shape, dtype=int)
    if connectivity == 8:
        neighbours = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
    elif connectivity == 4:
        neighbours = [(-1, 0), (1, 0), (0, -1), (0, 1)]
    else:
        raise ValueError("connectivity must be 4 or 8")

    n_rows, n_cols = mask.shape
    count = 0
    for r0, c0 in zip(*np.nonzero(mask)):
        if labels[r0, c0]:
            continue
        count += 1
        stack = [(r0, c0)]
        labels[r0, c0] = count
        while stack:
            r, c = stack.pop()
            for dr, dc in neighbours:
                rr, cc = r + dr, c + dc
                if 0 <= rr < n_rows and 0 <= cc < n_cols and mask[rr, cc] and not labels[rr, cc]:
                    labels[rr, cc] = count
                    stack.append((rr, cc))
    return labels, count


def upstream_sign(direction: str) -> float:
    """+1 for northbound, -1 for southbound (see module docstring, step 4)."""
    direction = direction.upper()
    if direction == "N":
        return 1.0
    if direction == "S":
        return -1.0
    raise ValueError(f"direction must be 'N' or 'S', got {direction!r}")


def fit_line(t_hours: np.ndarray, pm: np.ndarray) -> tuple[float, float, float]:
    """Least-squares line pm = a + b * t. Returns (slope b, intercept a, R^2)."""
    b, a = np.polyfit(t_hours, pm, 1)
    pred = a + b * t_hours
    ss_res = float(np.sum((pm - pred) ** 2))
    ss_tot = float(np.sum((pm - pm.mean()) ** 2))
    r2 = 1.0 if ss_tot == 0 else 1.0 - ss_res / ss_tot
    return float(b), float(a), float(r2)


def classify(v_upstream_kmh: float, slope_kmh: float, cfg: DetectorConfig) -> str:
    if cfg.upstream_min_kmh <= v_upstream_kmh <= cfg.upstream_max_kmh:
        return "upstream"
    if abs(slope_kmh) < abs(cfg.upstream_max_kmh):
        return "stationary"
    if v_upstream_kmh > 0:
        return "downstream"
    return "upstream_outside_band"


def detect_waves(
    speed_kmh: pd.DataFrame,
    postmiles: np.ndarray,
    direction: str,
    incident_mask: np.ndarray | None = None,
    cfg: DetectorConfig | None = None,
) -> tuple[pd.DataFrame, np.ndarray]:
    """Find slowdown components and classify them.

    speed_kmh: DataFrame (time x station), columns ordered by increasing postmile.
    postmiles: absolute postmile of each column (miles).
    incident_mask: optional boolean array with the same shape.
    Returns (waves table, component label array).
    """
    cfg = cfg or DetectorConfig()
    sign = upstream_sign(direction)
    speeds = speed_kmh.to_numpy(dtype=float)
    postmiles = np.asarray(postmiles, dtype=float)
    times = pd.DatetimeIndex(speed_kmh.index)

    congested = np.isfinite(speeds) & (speeds < cfg.congestion_threshold_kmh)
    labels, n = label_components(congested, cfg.connectivity)

    if incident_mask is None:
        incident_mask = np.zeros_like(congested)
    incident_mask = np.asarray(incident_mask, dtype=bool)

    t0 = times[0]
    records = []
    for lab in range(1, n + 1):
        cells = labels == lab
        rows, cols = np.nonzero(cells)
        row_first, row_last = rows.min(), rows.max()
        duration_min = (times[row_last] - times[row_first]).total_seconds() / 60.0 + 5.0
        n_stations = len(np.unique(cols))

        # Median postmile per time step, then straight-line fit.
        uniq_rows = np.unique(rows)
        med_pm = np.array([np.median(postmiles[cols[rows == r]]) for r in uniq_rows])
        t_hours = (times[uniq_rows] - t0).total_seconds().to_numpy() / 3600.0
        if len(uniq_rows) >= 2 and np.ptp(t_hours) > 0:
            slope_mph, intercept, r2 = fit_line(t_hours, med_pm)
        else:
            slope_mph, intercept, r2 = 0.0, float(med_pm.mean()), 0.0
        slope_kmh = slope_mph * MILES_TO_KM
        v_up = sign * slope_kmh

        long_enough = (
            duration_min >= cfg.min_duration_min
            and n_stations >= cfg.min_stations
            and r2 >= cfg.min_r_squared
        )
        kind = classify(v_up, slope_kmh, cfg) if long_enough else "too_small_or_irregular"
        incident_linked = bool(incident_mask[cells].any())

        if kind == "upstream":
            status = "incident_linked" if incident_linked else "candidate_phantom"
        else:
            status = kind

        start_t = times[row_first]
        end_t = times[row_last]
        fit_start_pm = intercept + slope_mph * t_hours.min()
        fit_end_pm = intercept + slope_mph * t_hours.max()

        records.append(
            {
                "wave_id": lab,
                "direction": direction.upper(),
                "start_time": start_t,
                "end_time": end_t + pd.Timedelta(minutes=5),
                "duration_min": duration_min,
                "n_cells": int(cells.sum()),
                "n_stations": int(n_stations),
                "pm_min": float(postmiles[cols].min()),
                "pm_max": float(postmiles[cols].max()),
                "min_speed_kmh": float(np.nanmin(speeds[cells])),
                "slope_kmh_along_pm": slope_kmh,
                "upstream_speed_kmh": v_up,
                "r_squared": r2,
                "kind": kind,
                "incident_linked": incident_linked,
                "status": status,
                "fit_start_pm": float(fit_start_pm),
                "fit_end_pm": float(fit_end_pm),
            }
        )

    waves = pd.DataFrame.from_records(records)
    if waves.empty:
        waves = pd.DataFrame(
            columns=[
                "wave_id", "direction", "start_time", "end_time", "duration_min", "n_cells",
                "n_stations", "pm_min", "pm_max", "min_speed_kmh", "slope_kmh_along_pm",
                "upstream_speed_kmh", "r_squared", "kind", "incident_linked", "status",
                "fit_start_pm", "fit_end_pm",
            ]
        )
    return waves, labels


# ---------------------------------------------------------------------------
# Plot
# ---------------------------------------------------------------------------
def plot_time_space(
    speed_kmh: pd.DataFrame,
    postmiles: np.ndarray,
    direction: str,
    waves: pd.DataFrame,
    incidents: pd.DataFrame | None,
    out_path: str | Path,
    title: str,
    synthetic: bool = False,
) -> Path:
    """Time-space speed heatmap with detected wave tracks and incident markers.

    x = time, y = absolute postmile (south at the bottom, north at the top).
    """
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    postmiles = np.asarray(postmiles, dtype=float)
    times = pd.DatetimeIndex(speed_kmh.index)

    # Cell edges for pcolormesh: midpoints between stations, half a step outside.
    if len(postmiles) > 1:
        mids = (postmiles[:-1] + postmiles[1:]) / 2
        first = postmiles[0] - (mids[0] - postmiles[0])
        last = postmiles[-1] + (postmiles[-1] - mids[-1])
        y_edges = np.concatenate([[first], mids, [last]])
    else:
        y_edges = np.array([postmiles[0] - 0.25, postmiles[0] + 0.25])
    step = pd.Timedelta(minutes=5)
    x_edges = np.concatenate([times.values, [(times[-1] + step).to_datetime64()]])

    fig, ax = plt.subplots(figsize=(14, 7))
    cmap = plt.get_cmap("RdYlGn").copy()
    cmap.set_bad("lightgrey")
    mesh = ax.pcolormesh(
        x_edges, y_edges, np.ma.masked_invalid(speed_kmh.to_numpy(dtype=float)).T,
        cmap=cmap, vmin=0, vmax=110, shading="flat",
    )
    cbar = fig.colorbar(mesh, ax=ax, pad=0.01)
    cbar.set_label("Speed (km/h)")

    styles = {
        "candidate_phantom": dict(color="blue", lw=2.5, ls="-"),
        "incident_linked": dict(color="black", lw=2.0, ls="--"),
    }
    labels_done = set()
    for _, w in waves.iterrows():
        if w["status"] not in styles:
            continue
        style = styles[w["status"]]
        label = None
        if w["status"] not in labels_done:
            label = ("Candidate phantom jam" if w["status"] == "candidate_phantom"
                     else "Upstream wave linked to CHP incident")
            labels_done.add(w["status"])
        xs = [w["start_time"], w["end_time"] - pd.Timedelta(minutes=5)]
        ax.plot(xs, [w["fit_start_pm"], w["fit_end_pm"]], label=label, **style)
        ax.annotate(
            f"{w['upstream_speed_kmh']:.1f} km/h",
            (xs[0], w["fit_start_pm"]),
            textcoords="offset points", xytext=(4, 6), fontsize=8, color=style["color"],
        )

    if incidents is not None and len(incidents):
        placed = incidents.dropna(subset=["abs_pm"])
        if len(placed):
            ax.scatter(
                placed["timestamp"], placed["abs_pm"], marker="x", s=70, color="magenta",
                linewidths=2, label="CHP incident", zorder=5,
            )

    flow_note = ("traffic flows UP the plot (toward increasing postmile)" if direction.upper() == "N"
                 else "traffic flows DOWN the plot (toward decreasing postmile)")
    ax.set_xlabel("Time")
    ax.set_ylabel("Absolute postmile (miles)")
    ax.set_title(f"{title}\n{direction.upper()}B: {flow_note}")
    handles, _ = ax.get_legend_handles_labels()
    if handles:
        ax.legend(loc="upper right", fontsize=8)
    fig.autofmt_xdate()

    if synthetic:
        fig.text(
            0.5, 0.5, "SYNTHETIC TEST DATA\nnot real I-405 measurements",
            fontsize=34, color="grey", alpha=0.25, ha="center", va="center", rotation=25,
        )
    fig.tight_layout()
    fig.savefig(out_path, dpi=130)
    plt.close(fig)
    return out_path


# ---------------------------------------------------------------------------
# Synthetic test grid (NOT real data)
# ---------------------------------------------------------------------------
def make_synthetic_grid(
    direction: str = "N",
    wave_speed_kmh: float = -16.0,
    seed: int = 7,
) -> tuple[pd.DataFrame, np.ndarray, pd.DataFrame]:
    """Build a SYNTHETIC one-day (time x station) speed grid with known waves.

    Injected features (all made up, for testing only):
      * upstream wave A at wave_speed_kmh (default -16 km/h), no incident nearby
        -> should be found as a candidate phantom jam
      * upstream wave B at -18 km/h, with a synthetic incident on its track
        -> should be found as incident-linked
      * a stationary bottleneck (slope about 0)  -> should be rejected
      * a downstream-moving slowdown (+30 km/h along traffic) -> rejected
    Returns (speed_kmh DataFrame, postmiles, synthetic incidents table).
    """
    direction = direction.upper()
    rng = np.random.default_rng(seed)
    postmiles = np.round(np.arange(53.0, 63.51, 0.5), 3)
    times = pd.date_range("2026-01-05 00:00", periods=288, freq="5min")
    hours = (times - times[0]).total_seconds().to_numpy() / 3600.0

    free_flow = 100.0
    grid = free_flow + rng.normal(0, 2.0, size=(len(times), len(postmiles)))

    # Travel direction along postmile: +1 northbound, -1 southbound.
    travel = 1.0 if direction == "N" else -1.0

    def paint_moving(start_hour, start_pm, v_upstream, half_width_mi=0.45, slow_kmh=18.0):
        """Paint a slow band whose upstream-signed speed is v_upstream."""
        slope_mph = (upstream_sign(direction) * v_upstream) / MILES_TO_KM  # d(pm)/d(hour)
        for i, h in enumerate(hours):
            if h < start_hour:
                continue
            centre = start_pm + slope_mph * (h - start_hour)
            if centre < postmiles[0] - 1 or centre > postmiles[-1] + 1:
                continue
            near = np.abs(postmiles - centre) <= half_width_mi
            grid[i, near] = slow_kmh + rng.normal(0, 2.0, size=near.sum())

    def paint_downstream(start_hour, start_pm, speed_kmh_along_traffic, half_width_mi=0.45):
        slope_mph = travel * speed_kmh_along_traffic / MILES_TO_KM
        for i, h in enumerate(hours):
            if h < start_hour:
                continue
            centre = start_pm + slope_mph * (h - start_hour)
            if centre < postmiles[0] - 1 or centre > postmiles[-1] + 1:
                continue
            near = np.abs(postmiles - centre) <= half_width_mi
            grid[i, near] = 25.0

    # Upstream wave A: starts near the downstream end of the corridor.
    start_pm_a = 62.5 if direction == "N" else 54.0
    paint_moving(6.0, start_pm_a, wave_speed_kmh)

    # Upstream wave B later in the day.
    start_pm_b = 62.0 if direction == "N" else 54.5
    paint_moving(14.0, start_pm_b, -18.0)

    # Stationary bottleneck: fixed stations, 10:30-12:00.
    fixed = (postmiles >= 57.5) & (postmiles <= 58.5)
    bottleneck_rows = (hours >= 10.5) & (hours < 12.0)
    grid[np.ix_(bottleneck_rows, fixed)] = 22.0

    # Downstream-moving slowdown at 19:00, moving with traffic at 30 km/h.
    start_pm_d = 53.5 if direction == "N" else 63.0
    # The band is wide (half-width 1.2 mi) so the fast-moving stripe stays one
    # connected component instead of breaking into unconnected specks.
    paint_downstream(19.0, start_pm_d, 30.0, half_width_mi=1.2)

    speed = pd.DataFrame(grid, index=times, columns=[f"SYNTHETIC_{i}" for i in range(len(postmiles))])
    speed.index.name = "timestamp"

    # Synthetic incident placed on wave B, 30 minutes after it starts.
    slope_b_mph = (upstream_sign(direction) * -18.0) / MILES_TO_KM
    inc_hour = 14.5
    inc_pm = start_pm_b + slope_b_mph * (inc_hour - 14.0)
    inc_time = times[0] + pd.Timedelta(hours=inc_hour)
    incidents = pd.DataFrame(
        {
            "incident_id": ["SYNTHETIC-1"],
            "timestamp": [inc_time],
            "description": ["SYNTHETIC incident on wave B"],
            "freeway": [405],
            "direction": [direction],
            "state_pm": [inc_pm - 23.77],
            "abs_pm": [inc_pm],
            "duration_min": [20.0],
            "end_time": [inc_time + pd.Timedelta(minutes=20)],
        }
    )
    return speed, postmiles, incidents
