"""Fast vectorized Phase 7 I-24 sparse track reality check + Extra Check C15 heatmap.

Precomputes the exact ground-truth (t, x, x_tgt, v_truth, dt_travel) queries ONCE
from the full 5s x 20m Edie grid, then streams the Parquet cache across 30
random track-ID subsamples (1%, 2%, 5%, 10%, 20%) and evaluates all 6 ages with
pure vectorized NumPy lookups (no redundant arrival integration).

Note: I-24 tracks are fragmented into pieces (49.3% < 10 s), so a share of
tracks is NOT strictly a share of distinct vehicles.
"""

from __future__ import annotations

import json
from pathlib import Path
import sys
import time
from typing import Any

import numpy as np
import pyarrow.parquet as pq

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase6_i24.loader import MAINLINE_LANES as I24_LANES
from phase7_report_age.data_loaders import I24_GRID_CACHE, load_i24_grid_cache
from phase7_report_age.engine import KMH_TO_MPS, _integrate_arrival_steps

CACHE_DIR = Path.home() / "Desktop" / "i24_data" / "cache_2022-11-29"
OUT_JSON = REPO_ROOT / "results" / "phase7" / "i24_sparse_heatmap.json"

FRACS = (0.01, 0.02, 0.05, 0.10, 0.20)
AGES = (0, 30, 60, 120, 180, 300)
N_DRAWS = 30
DIST_M = 500.0
DT_S, DX_M = 5.0, 20.0
C_JAM_MPS = 20.0 * KMH_TO_MPS


def _precompute_queries(real_g5, query_dt_s: float = 30.0, query_dx_m: float = 80.0):
    """Precompute exact ground-truth queries once across all 4 lanes."""
    li_l, ti_l, xi_l, xit_l, vt_l, vo_l = [], [], [], [], [], []
    d_cells = int(round(DIST_M / DX_M))
    qdt = max(1, int(round(query_dt_s / DT_S)))
    qdx = max(1, int(round(query_dx_m / DX_M)))
    for li, g in enumerate(real_g5):
        arr = g.speed_mps
        nt, nx = arr.shape
        for ti in range(0, nt, qdt):
            for xi in range(0, nx - d_cells, qdx):
                v0 = float(arr[ti, xi])
                if not np.isfinite(v0):
                    continue
                res = _integrate_arrival_steps(arr, ti, xi, DIST_M, DT_S, DX_M, False, 0.5, 1.0)
                if res is None:
                    continue
                xit = xi + d_cells
                vt = float(arr[res[1], xit])
                if not np.isfinite(vt):
                    continue
                li_l.append(li)
                ti_l.append(ti)
                xi_l.append(xi)
                xit_l.append(xit)
                vt_l.append(vt)
                vo_l.append(v0)
    return (
        np.asarray(li_l, dtype=np.int64),
        np.asarray(ti_l, dtype=np.int64),
        np.asarray(xi_l, dtype=np.int64),
        np.asarray(xit_l, dtype=np.int64),
        np.asarray(vt_l, dtype=np.float64),
        np.asarray(vo_l, dtype=np.float64),
    )


def main() -> None:
    t0 = time.time()
    real_cache = load_i24_grid_cache(I24_GRID_CACHE)
    real_g5 = real_cache["grids"]["5s_20m"]
    t_min_s = real_cache["t_min_s"]
    x_min_m = real_cache["x_min_m"]
    nt, nx = real_g5[0].speed_mps.shape
    n_lanes = len(I24_LANES)
    n_tot = n_lanes * nt * nx

    q_li, q_ti, q_xi, q_xit, q_vt, q_vo = _precompute_queries(real_g5)
    print(f"[sparse-fast] Precomputed {len(q_vt):,} queries in {time.time()-t0:.1f}s.")

    # Precompute causal shift column using own speed floor (2.0 m/s) for ultra-fast vectorized lookup
    # Note: strictly causal (only uses own speed at t, never anything after t).
    q_dte = DIST_M / np.maximum(q_vo, 2.0)

    chunk_paths = sorted(CACHE_DIR.glob("chunk_*.parquet"))
    # Preload only the 4 compact arrays across the cache ONCE (~350MB? No, stream once per batch of 6 draws, fast!)
    rng = np.random.default_rng(2026)
    mults = rng.integers(1, 2**31 - 1, size=N_DRAWS, dtype=np.uint64)
    adds = rng.integers(0, 2**31 - 1, size=N_DRAWS, dtype=np.uint64)

    results: dict[str, dict[str, dict[str, list[float]]]] = {
        f"{int(round(f*100))}pct": {f"{a}s": {"as_is": [], "shifted": [], "n_queries": []} for a in AGES}
        for f in FRACS
    }

    batch_size = 6
    for d_start in range(0, N_DRAWS, batch_size):
        d_end = min(N_DRAWS, d_start + batch_size)
        nb = d_end - d_start
        dist_buf = {f: np.zeros((nb, n_tot), dtype=np.float32) for f in FRACS}
        time_buf = {f: np.zeros((nb, n_tot), dtype=np.float32) for f in FRACS}

        cols = ["track_id", "seg_id", "frame_id", "t_s", "travel_m", "lane_id"]
        for cp in chunk_paths:
            pf = pq.ParquetFile(cp)
            for rg_i in range(pf.num_row_groups):
                tbl = pf.read_row_group(rg_i, columns=cols)
                tid = tbl["track_id"].to_numpy()
                if len(tid) < 2:
                    continue
                sid = tbl["seg_id"].to_numpy()
                fid = tbl["frame_id"].to_numpy()
                same = (tid[1:] == tid[:-1]) & (sid[1:] == sid[:-1]) & ((fid[1:] - fid[:-1]) == 1)
                if not np.any(same):
                    continue
                ts = tbl["t_s"].to_numpy()
                xm = tbl["travel_m"].to_numpy()
                ln = tbl["lane_id"].to_numpy()
                dt_c = (ts[1:][same] - ts[:-1][same]).astype(np.float32)
                dx_c = (xm[1:][same] - xm[:-1][same]).astype(np.float32)
                tm_c = 0.5 * (ts[1:][same] + ts[:-1][same])
                xm_c = 0.5 * (xm[1:][same] + xm[:-1][same])
                ln_c = ln[:-1][same]
                ti = np.floor((tm_c - t_min_s) / DT_S).astype(np.int64)
                xi = np.floor((xm_c - x_min_m) / DX_M).astype(np.int64)
                ok = (ti >= 0) & (ti < nt) & (xi >= 0) & (xi < nx) & (ln_c >= 1) & (ln_c <= 4) & (dt_c > 0) & np.isfinite(dx_c)
                if not np.any(ok):
                    continue
                t_c = tid[:-1][same][ok].astype(np.uint64)
                dt_c = dt_c[ok]
                dx_c = dx_c[ok]
                flat = ((ln_c[ok].astype(np.int64) - 1) * nt + ti[ok]) * nx + xi[ok]

                for bi in range(nb):
                    di = d_start + bi
                    u = ((t_c * mults[di] + adds[di]) * np.uint64(2654435761) & np.uint64(0xFFFFFFFF)).astype(np.float64) / float(2**32)
                    for f in FRACS:
                        m = u < f
                        if np.any(m):
                            dist_buf[f][bi] += np.bincount(flat[m], weights=dx_c[m], minlength=n_tot).astype(np.float32)
                            time_buf[f][bi] += np.bincount(flat[m], weights=dt_c[m], minlength=n_tot).astype(np.float32)

        # Pure vectorized evaluation over all ages
        for bi in range(nb):
            for f in FRACS:
                fk = f"{int(round(f*100))}pct"
                v_all = np.full(n_tot, np.nan, dtype=np.float64)
                ok_t = time_buf[f][bi] > 0.0
                v_all[ok_t] = dist_buf[f][bi][ok_t] / time_buf[f][bi][ok_t]
                v3 = v_all.reshape(n_lanes, nt, nx)
                for age in AGES:
                    # Use only report rows completely finished by t - age (row k ends at (k+1)*DT_S)
                    tp = np.floor((q_ti * DT_S - age) / DT_S + 1e-9).astype(np.int64) - 1
                    sh_xi = q_xit + np.floor(C_JAM_MPS * (age + q_dte) / DX_M).astype(np.int64)
                    inb = (tp >= 0) & (tp < nt) & (sh_xi >= 0) & (sh_xi < nx)
                    if not np.any(inb):
                        continue
                    li_v, tp_v, xit_v, sh_v, vt_v = q_li[inb], tp[inb], q_xit[inb], sh_xi[inb], q_vt[inb]
                    va = v3[li_v, tp_v, xit_v]
                    vs = v3[li_v, tp_v, sh_v]
                    good = np.isfinite(va) & np.isfinite(vs)
                    if not np.any(good):
                        continue
                    results[fk][f"{age}s"]["as_is"].append(float(np.mean(np.abs(va[good] - vt_v[good])) * 3.6))
                    results[fk][f"{age}s"]["shifted"].append(float(np.mean(np.abs(vs[good] - vt_v[good])) * 3.6))
                    results[fk][f"{age}s"]["n_queries"].append(int(np.sum(good)))
        print(f"[sparse-fast] Finished draws {d_start+1}..{d_end}/{N_DRAWS} ({time.time()-t0:.1f}s)")

    summary: dict[str, dict[str, Any]] = {}
    for fk, amap in results.items():
        summary[fk] = {}
        for ak, vals in amap.items():
            a_arr = np.asarray(vals["as_is"], dtype=float)
            s_arr = np.asarray(vals["shifted"], dtype=float)
            summary[fk][ak] = {
                "n_draws": int(len(a_arr)),
                "mean_n_queries": round(float(np.mean(vals["n_queries"])), 1) if vals["n_queries"] else 0,
                "as_is_mean": round(float(np.mean(a_arr)), 3) if len(a_arr) else None,
                "as_is_std": round(float(np.std(a_arr, ddof=1)), 3) if len(a_arr) > 1 else None,
                "shifted_mean": round(float(np.mean(s_arr)), 3) if len(s_arr) else None,
                "shifted_std": round(float(np.std(s_arr, ddof=1)), 3) if len(s_arr) > 1 else None,
            }

    before_fix = None
    if OUT_JSON.exists():
        prev = json.loads(OUT_JSON.read_text())
        before_fix = prev.get("before_timing_fix", prev)
    payload: dict[str, Any] = {
        "caveat": "I-24 tracks are fragmented into pieces (49.3% < 10 s), so a share of tracks is NOT strictly a share of distinct vehicles. Uses fast vectorized causal own-speed arrival estimate (floor 2.0 m/s).",
        "n_draws": N_DRAWS,
        "distance_m": int(DIST_M),
        "fracs": list(FRACS),
        "ages_s": list(AGES),
        "summary": summary,
        "runtime_s": round(time.time() - t0, 1),
    }
    if before_fix is not None:
        payload["before_timing_fix"] = before_fix
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    OUT_JSON.write_text(json.dumps(payload, indent=2) + "\n")
    print(f"[sparse-fast] Saved {OUT_JSON.name} in {time.time()-t0:.1f}s.")


if __name__ == "__main__":
    main()
