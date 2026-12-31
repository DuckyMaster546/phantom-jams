"""Data loaders for Phase 7 report-age experiments (I-24 cache, US-101, I-80).

Builds uninterpolated SI space-time speed grids (``LaneGrid``) without leaking
across camera gaps or recording periods. Reuses ``phase6_i24.speed_field`` for
I-24 Edie grids and ``phase6_i24.loader.fast_sema_smooth`` for NGSIM.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Sequence

import numpy as np
import pandas as pd
import pyarrow.parquet as pq

from phase5_trajectories.loader import DT_S, FT_TO_M, SMOOTHING_T_S, central_derivatives
from phase6_i24.loader import MAINLINE_LANES as I24_LANES, fast_sema_smooth
from phase6_i24.speed_field import accumulate_edie_grid_from_arrays
from phase7_report_age.engine import LaneGrid

REPO_ROOT = Path(__file__).resolve().parent.parent
US101_CSV = REPO_ROOT / "data" / "raw" / "ngsim_us101.csv"
I80_CSV = REPO_ROOT / "data" / "raw" / "ngsim_i80.csv"
I24_GRID_CACHE = REPO_ROOT / "data" / "raw" / "i24_nov29_grids.npz"


def build_i24_grids_from_parquet(
    cache_dir: Path,
    grid_specs: Sequence[tuple[float, float]] = ((5.0, 20.0),),
    sparse_fracs: Sequence[float] = (),
    sparse_draws: int = 30,
    seed: int = 42,
    t_min_s: float = 21600.0,
    t_max_s: float = 36000.0,
) -> dict[str, Any]:
    """Stream I-24 Parquet chunks into exact Edie speed grids (+ optional sparse draws).

    Returns a dict keyed by ``"{dt}s_{dx}m"`` -> list of 4 ``LaneGrid`` objects,
    plus ``"sparse"`` -> ``{frac_str: list[draw][4] of float32 arrays}`` if requested.
    """
    manifest = json.loads((cache_dir / "manifest.json").read_text())
    chunk_paths = sorted(cache_dir.glob("chunk_*.parquet"))
    if not chunk_paths:
        raise FileNotFoundError(f"No chunk_*.parquet files found in {cache_dir}")

    x_min_m = float(manifest.get("x_min_m", 0.0))
    x_max_m = float(manifest.get("x_max_m", 6800.0))
    # Use actual data extent from manifest if present
    if "travel_m_range" in manifest:
        x_min_m = float(manifest["travel_m_range"][0])
        x_max_m = float(manifest["travel_m_range"][1])

    # Quick pass over parquet metadata/first & last chunk if bounds aren't in manifest
    if x_max_m <= x_min_m or "travel_m_range" not in manifest:
        x_lo, x_hi = float("inf"), float("-inf")
        t_lo, t_hi = float("inf"), float("-inf")
        for cp in chunk_paths:
            tbl = pq.read_table(cp, columns=["t_s", "travel_m"])
            ta = tbl["t_s"].to_numpy()
            xa = tbl["travel_m"].to_numpy()
            if len(ta) > 0:
                t_lo = min(t_lo, float(np.nanmin(ta)))
                t_hi = max(t_hi, float(np.nanmax(ta)))
                x_lo = min(x_lo, float(np.nanmin(xa)))
                x_hi = max(x_hi, float(np.nanmax(xa)))
        t_min_s = float(np.floor(t_lo / 60.0) * 60.0)
        t_max_s = float(np.ceil(t_hi / 60.0) * 60.0)
        x_min_m = float(np.floor(x_lo / 100.0) * 100.0)
        x_max_m = float(np.ceil(x_hi / 100.0) * 100.0)

    n_lanes = len(I24_LANES)
    buffers: dict[tuple[float, float], tuple[np.ndarray, np.ndarray, np.ndarray, int, int]] = {}
    for dt_s, dx_m in grid_specs:
        nt = int(np.ceil((t_max_s - t_min_s) / dt_s))
        nx = int(np.ceil((x_max_m - x_min_m) / dx_m))
        buffers[(dt_s, dx_m)] = (
            np.zeros((n_lanes, nt, nx), dtype=np.float64),
            np.zeros((n_lanes, nt, nx), dtype=np.float64),
            np.zeros((n_lanes, nt, nx), dtype=np.int32),
            nt, nx,
        )

    # Optional sparse connected-car track subsampling on primary (5s, 20m) grid
    sp_dt, sp_dx = 5.0, 20.0
    sp_nt = int(np.ceil((t_max_s - t_min_s) / sp_dt))
    sp_nx = int(np.ceil((x_max_m - x_min_m) / sp_dx))
    sp_dist: dict[float, np.ndarray] = {}
    sp_time: dict[float, np.ndarray] = {}
    # Deterministic hash masks per (frac, draw) using track_id uint64 hash
    for frac in sparse_fracs:
        sp_dist[frac] = np.zeros((sparse_draws, n_lanes, sp_nt, sp_nx), dtype=np.float32)
        sp_time[frac] = np.zeros((sparse_draws, n_lanes, sp_nt, sp_nx), dtype=np.float32)

    # Precompute hash multipliers for deterministic per-track random subsampling
    rng = np.random.default_rng(seed)
    hash_mult = rng.integers(1, 2**31 - 1, size=sparse_draws, dtype=np.uint64)
    hash_add = rng.integers(0, 2**31 - 1, size=sparse_draws, dtype=np.uint64)

    cols = ["track_id", "seg_id", "frame_id", "t_s", "travel_m", "lane_id"]
    for cp in chunk_paths:
        pf = pq.ParquetFile(cp)
        for rg_i in range(pf.num_row_groups):
            tbl = pf.read_row_group(rg_i, columns=cols)
            tid = tbl["track_id"].to_numpy()
            sid = tbl["seg_id"].to_numpy()
            fid = tbl["frame_id"].to_numpy()
            ts = tbl["t_s"].to_numpy()
            xm = tbl["travel_m"].to_numpy()
            ln = tbl["lane_id"].to_numpy()
            for (dt_s, dx_m), (ds, tms, cnt, _nt, _nx) in buffers.items():
                accumulate_edie_grid_from_arrays(
                    tid, sid, fid, ts, xm, ln, ds, tms, cnt,
                    dt_s=dt_s, dx_m=dx_m, t_min_s=t_min_s, x_min_m=x_min_m, lanes=I24_LANES,
                )
            if sparse_fracs and len(tid) >= 2:
                same_seg = (tid[1:] == tid[:-1]) & (sid[1:] == sid[:-1])
                contig = same_seg & ((fid[1:] - fid[:-1]) == 1)
                if not np.any(contig):
                    continue
                t_c = tid[:-1][contig].astype(np.uint64)
                dt_c = (ts[1:][contig] - ts[:-1][contig]).astype(np.float64)
                dx_c = (xm[1:][contig] - xm[:-1][contig]).astype(np.float64)
                tm_c = 0.5 * (ts[1:][contig].astype(np.float64) + ts[:-1][contig].astype(np.float64))
                xm_c = 0.5 * (xm[1:][contig].astype(np.float64) + xm[:-1][contig].astype(np.float64))
                ln_c = ln[:-1][contig]
                ti = np.floor((tm_c - t_min_s) / sp_dt).astype(np.int64)
                xi = np.floor((xm_c - x_min_m) / sp_dx).astype(np.int64)
                ok = (ti >= 0) & (ti < sp_nt) & (xi >= 0) & (xi < sp_nx) & (ln_c >= 1) & (ln_c <= 4) & np.isfinite(dx_c) & (dt_c > 0)
                if not np.any(ok):
                    continue
                t_c = t_c[ok]
                dt_c = dt_c[ok].astype(np.float32)
                dx_c = dx_c[ok].astype(np.float32)
                li_c = (ln_c[ok] - 1).astype(np.int64)
                flat_c = ti[ok] * sp_nx + xi[ok]
                lane_flat_c = li_c * (sp_nt * sp_nx) + flat_c
                # Map track_id to uniform [0, 1) per draw
                for d_i in range(sparse_draws):
                    u = ((t_c * hash_mult[d_i] + hash_add[d_i]) * np.uint64(2654435761) & np.uint64(0xFFFFFFFF)).astype(np.float64) / float(2**32)
                    for frac in sparse_fracs:
                        m = u < frac
                        if not np.any(m):
                            continue
                        np.add.at(sp_dist[frac][d_i].ravel(), lane_flat_c[m], dx_c[m])
                        np.add.at(sp_time[frac][d_i].ravel(), lane_flat_c[m], dt_c[m])

    out: dict[str, Any] = {
        "t_min_s": t_min_s,
        "t_max_s": t_max_s,
        "x_min_m": x_min_m,
        "x_max_m": x_max_m,
        "grids": {},
        "sparse": {},
    }
    for (dt_s, dx_m), (ds, tms, _cnt, _nt, _nx) in buffers.items():
        key = f"{int(dt_s)}s_{int(dx_m)}m"
        lgrids: list[LaneGrid] = []
        for li, lv in enumerate(I24_LANES):
            v = np.full(ds[li].shape, np.nan, dtype=np.float64)
            ok = tms[li] > 0.0
            v[ok] = ds[li][ok] / tms[li][ok]
            lgrids.append(
                LaneGrid(
                    key=f"i24_l{lv}_{key}",
                    lane=int(lv),
                    period=1,
                    dt_s=float(dt_s),
                    dx_m=float(dx_m),
                    t_min_s=t_min_s,
                    x_min_m=x_min_m,
                    speed_mps=v,
                )
            )
        out["grids"][key] = lgrids

    for frac in sparse_fracs:
        v = np.full(sp_dist[frac].shape, np.nan, dtype=np.float32)
        ok = sp_time[frac] > 0.0
        v[ok] = sp_dist[frac][ok] / sp_time[frac][ok]
        out["sparse"][f"{frac:.2f}"] = v
    return out


def save_i24_grid_cache(built: dict[str, Any], path: Path = I24_GRID_CACHE) -> None:
    """Save compact float32 speed grids locally in data/raw/ (git-ignored)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    payload: dict[str, np.ndarray] = {
        "meta": np.array([built["t_min_s"], built["t_max_s"], built["x_min_m"], built["x_max_m"]], dtype=np.float64),
    }
    for gkey, lgrids in built["grids"].items():
        stack = np.stack([lg.speed_mps.astype(np.float32) for lg in lgrids], axis=0)
        payload[f"grid_{gkey}"] = stack
    for fkey, arr in built.get("sparse", {}).items():
        payload[f"sparse_{fkey}"] = arr.astype(np.float32)
    np.savez_compressed(path, **payload)


def load_i24_grid_cache(path: Path = I24_GRID_CACHE) -> dict[str, Any]:
    """Load saved compact I-24 speed grids from data/raw/."""
    z = np.load(path)
    t_min_s, t_max_s, x_min_m, x_max_m = [float(x) for x in z["meta"]]
    out: dict[str, Any] = {
        "t_min_s": t_min_s, "t_max_s": t_max_s,
        "x_min_m": x_min_m, "x_max_m": x_max_m,
        "grids": {}, "sparse": {},
    }
    for k in z.files:
        if k.startswith("grid_"):
            gkey = k[5:]
            dt_s = float(gkey.split("s_")[0])
            dx_m = float(gkey.split("s_")[1][:-1])
            stack = z[k]
            out["grids"][gkey] = [
                LaneGrid(
                    key=f"i24_l{li+1}_{gkey}",
                    lane=li + 1, period=1,
                    dt_s=dt_s, dx_m=dx_m,
                    t_min_s=t_min_s, x_min_m=x_min_m,
                    speed_mps=stack[li].astype(np.float64),
                )
                for li in range(stack.shape[0])
            ]
        elif k.startswith("sparse_"):
            out["sparse"][k[7:]] = z[k]
    return out


def aggregate_lane_grid(
    grids: Sequence[LaneGrid],
    new_dt_s: float,
    new_dx_m: float,
    average_lanes: bool = False,
) -> list[LaneGrid]:
    """Coarsen fine grids to ``(new_dt_s, new_dx_m)`` (and optionally average all lanes)."""
    g0 = grids[0]
    ft = int(round(new_dt_s / g0.dt_s))
    fx = int(round(new_dx_m / g0.dx_m))
    assert ft >= 1 and fx >= 1

    def _coarsen(arr: np.ndarray) -> np.ndarray:
        nt, nx = arr.shape
        nt2 = nt // ft
        nx2 = nx // fx
        trimmed = arr[: nt2 * ft, : nx2 * fx].reshape(nt2, ft, nx2, fx)
        with np.errstate(invalid="ignore"):
            return np.nanmean(trimmed, axis=(1, 3))

    if average_lanes:
        stack = np.stack([g.speed_mps for g in grids], axis=0)
        with np.errstate(invalid="ignore"):
            merged = np.nanmean(stack, axis=0)
        coarse = _coarsen(merged)
        return [
            LaneGrid(
                key=f"{g0.key}_alllanes_{int(new_dt_s)}s_{int(new_dx_m)}m",
                lane=0, period=g0.period,
                dt_s=float(new_dt_s), dx_m=float(new_dx_m),
                t_min_s=g0.t_min_s, x_min_m=g0.x_min_m,
                speed_mps=coarse,
            )
            for _ in grids
        ]
    out = []
    for g in grids:
        out.append(
            LaneGrid(
                key=f"{g.key}_{int(new_dt_s)}s_{int(new_dx_m)}m",
                lane=g.lane, period=g.period,
                dt_s=float(new_dt_s), dx_m=float(new_dx_m),
                t_min_s=g.t_min_s, x_min_m=g.x_min_m,
                speed_mps=_coarsen(g.speed_mps),
            )
        )
    return out


def build_ngsim_grids(
    csv_path: Path,
    tag: str,
    lanes: Sequence[int],
    x_min_m: float,
    x_max_m: float,
    dt_s: float = 1.0,
    dx_m: float = 10.0,
    t_margin_s: float = 40.0,
) -> list[LaneGrid]:
    """Read NGSIM CSV (US-101 or I-80) in chunks and build uninterpolated grids per (period, lane)."""
    usecols = ["vehicle_id", "frame_id", "global_time", "local_y", "lane_id"]
    parts = []
    for ch in pd.read_csv(csv_path, usecols=usecols, chunksize=500_000):
        parts.append(ch.drop_duplicates())
    df = pd.concat(parts, ignore_index=True).drop_duplicates().copy()

    clock = df["global_time"] - 100 * df["frame_id"]
    origins = sorted(clock.unique())
    period_of = {o: i + 1 for i, o in enumerate(origins)}
    df["period"] = clock.map(period_of).astype(np.int8)
    df = df.sort_values(["period", "vehicle_id", "global_time"]).reset_index(drop=True)
    df["y_m"] = df["local_y"] * FT_TO_M
    t0 = df.groupby("period")["global_time"].transform("min")
    df["t_s"] = (df["global_time"] - t0) / 1000.0

    n = len(df)
    y_sm = np.full(n, np.nan, dtype=np.float64)
    v_sm = np.full(n, np.nan, dtype=np.float64)
    ya = df["y_m"].to_numpy(dtype=np.float64)
    for _, idx in df.groupby(["period", "vehicle_id"], sort=False).indices.items():
        y = ya[idx]
        ys = fast_sema_smooth(y, T=SMOOTHING_T_S, dt=DT_S) if len(y) > 30 else y.copy()
        vs, _ = central_derivatives(ys, dt=DT_S)
        y_sm[idx] = ys
        v_sm[idx] = vs
    df["y_smooth_m"] = y_sm
    df["v_smooth_mps"] = v_sm

    out: list[LaneGrid] = []
    for p in sorted(df["period"].unique()):
        dp = df[df["period"] == p]
        t_min = float(dp["t_s"].min()) + t_margin_s
        t_max = float(dp["t_s"].max()) - t_margin_s
        nt = int(np.floor((t_max - t_min) / dt_s))
        nx = int(np.floor((x_max_m - x_min_m) / dx_m))
        for lane in lanes:
            dl = dp[dp["lane_id"] == lane]
            ti = np.floor((dl["t_s"].to_numpy() - t_min) / dt_s).astype(np.int64)
            xi = np.floor((dl["y_smooth_m"].to_numpy() - x_min_m) / dx_m).astype(np.int64)
            vv = dl["v_smooth_mps"].to_numpy(dtype=np.float64)
            m = (ti >= 0) & (ti < nt) & (xi >= 0) & (xi < nx) & np.isfinite(vv) & (vv >= 0.0)
            flat = ti[m] * nx + xi[m]
            sums = np.bincount(flat, weights=vv[m], minlength=nt * nx).reshape(nt, nx)
            cnts = np.bincount(flat, minlength=nt * nx).reshape(nt, nx)
            grid = np.full((nt, nx), np.nan, dtype=np.float64)
            ok = cnts > 0
            grid[ok] = sums[ok] / cnts[ok]
            out.append(
                LaneGrid(
                    key=f"{tag}_p{int(p)}_l{int(lane)}",
                    lane=int(lane),
                    period=int(p),
                    dt_s=float(dt_s),
                    dx_m=float(dx_m),
                    t_min_s=t_min,
                    x_min_m=x_min_m,
                    speed_mps=grid,
                )
            )
    return out
