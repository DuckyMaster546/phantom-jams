"""Core causal report-age prediction engine (Phase 7).

Strictly implements docs/REPORT_AGE_PLAN.md and its 2026-12-30 addendum:
- Ground truth: integrate a virtual car forward from (t, x) to x + D through
  the REAL speed grid and read the real speed at arrival time t_arr.
- Report-based methods (as_is, shifted, usual) ONLY read cells with timestamp
  <= t - age. Zero future information leaks in.
- The main `shifted` method uses a CAUSAL arrival-time estimate dt_est obtained
  by integrating forward on the frozen report snapshot at t - age (floor speed
  2.0 m/s), using fixed backward jam speed c_jam = 20.0 km/h across every road.
- `shifted_oracle` uses the true arrival time t_arr and is reported ONLY as an
  upper-limit diagnostic, separate from the main result.
- `own_speed` reads the car's own current speed at (t, x).
- Block bootstrap resamples 5-minute (300 s) blocks of time for 95% CIs and
  paired differences.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import numpy as np
import pandas as pd

FIXED_JAM_SPEED_KMH = 20.0
KMH_TO_MPS = 1.0 / 3.6
MPS_TO_KMH = 3.6
DEFAULT_AGES_S = (0, 10, 30, 60, 120, 180, 300)


@dataclass
class LaneGrid:
    """One lane/period space-time speed grid in SI units (m/s), NaN = unobserved."""

    key: str              # e.g. "i24_l1", "us101_p2_l3", "i80_p1_l4"
    lane: int
    period: int
    dt_s: float
    dx_m: float
    t_min_s: float        # timestamp of row 0
    x_min_m: float        # position of col 0 left edge
    speed_mps: np.ndarray # shape (n_t, n_x), float64, NaN where unobserved

    @property
    def n_t(self) -> int:
        return int(self.speed_mps.shape[0])

    @property
    def n_x(self) -> int:
        return int(self.speed_mps.shape[1])

    @property
    def x_max_m(self) -> float:
        return self.x_min_m + self.n_x * self.dx_m


def _integrate_arrival_steps(
    grid_mps: np.ndarray,
    ti0: int,
    xi0: int,
    dist_m: float,
    dt_s: float,
    dx_m: float,
    causal_frozen_row: bool = False,
    min_speed_mps: float = 0.5,
    dt_step_s: float = 1.0,
    max_steps: int = 1200,
) -> tuple[float, int] | None:
    """Integrate a virtual car forward by ``dist_m`` from ``(ti0, xi0)``.

    If ``causal_frozen_row=True``, only row ``ti0`` is ever read (strictly causal
    report snapshot at ``t - age``). Otherwise walks forward through real rows
    ``ti >= ti0``. Returns ``(elapsed_s, ti_arrival)`` or ``None`` if out of
    bounds or stalled past ``max_steps``.
    """
    nt, nx = grid_mps.shape
    if ti0 < 0 or ti0 >= nt or xi0 < 0 or xi0 >= nx:
        return None
    v_last = float(grid_mps[ti0, xi0])
    if not np.isfinite(v_last):
        return None

    x_pos = (xi0 + 0.5) * dx_m
    x_end = x_pos + dist_m
    if x_end >= nx * dx_m:
        return None

    elapsed = 0.0
    n_miss_run = 0
    max_miss_steps = int(round(10.0 / dt_step_s))  # tolerate brief dropouts up to 10 s

    for _ in range(max_steps):
        xi = int(x_pos / dx_m)
        if xi >= nx:
            return None
        ti = ti0 if causal_frozen_row else (ti0 + int(elapsed / dt_s))
        if ti >= nt:
            return None
        v_cell = float(grid_mps[ti, xi])
        if np.isfinite(v_cell):
            v_last = v_cell
            n_miss_run = 0
        else:
            n_miss_run += 1
            if (not causal_frozen_row) and n_miss_run > max_miss_steps:
                return None
        v_use = max(v_last, min_speed_mps)
        step_dist = v_use * dt_step_s
        if x_pos + step_dist >= x_end:
            frac = (x_end - x_pos) / step_dist
            elapsed += frac * dt_step_s
            ti_arr = ti0 if causal_frozen_row else (ti0 + int(elapsed / dt_s))
            if ti_arr >= nt:
                return None
            return elapsed, ti_arr
        x_pos += step_dist
        elapsed += dt_step_s
    return None


def _compute_prefix_usual(speed_mps: np.ndarray, win_cells: int, min_obs: int) -> tuple[np.ndarray, np.ndarray]:
    """Past-window mean at each cell ``(ti, xi)`` over ``[ti - win_cells, ti]`` inclusive.

    Strictly causal: only uses rows ``<= ti``. Returns ``(mean_grid, count_grid)``.
    """
    nt, nx = speed_mps.shape
    obs = np.isfinite(speed_mps).astype(np.float64)
    vals = np.where(obs > 0.0, speed_mps, 0.0)
    # Prefix sums with leading zero row
    cs_v = np.zeros((nt + 1, nx), dtype=np.float64)
    cs_n = np.zeros((nt + 1, nx), dtype=np.float64)
    np.cumsum(vals, axis=0, out=cs_v[1:])
    np.cumsum(obs, axis=0, out=cs_n[1:])

    idx_hi = np.arange(1, nt + 1)
    idx_lo = np.maximum(0, idx_hi - (win_cells + 1))
    s_v = cs_v[idx_hi] - cs_v[idx_lo]
    s_n = cs_n[idx_hi] - cs_n[idx_lo]

    mean_g = np.full((nt, nx), np.nan, dtype=np.float64)
    ok = s_n >= float(min_obs)
    mean_g[ok] = s_v[ok] / s_n[ok]
    return mean_g, s_n


def _block_bootstrap_stats(
    truth: np.ndarray,
    preds: dict[str, np.ndarray],
    block_ids: np.ndarray,
    jam_thresh_kmh: float,
    n_boot: int,
    seed: int,
    ref_methods: tuple[str, ...] = ("as_is", "shifted", "usual", "own_speed", "shifted_oracle"),
) -> dict[str, Any]:
    """Compute point estimates and 5-minute block-bootstrap 95% CIs."""
    n = len(truth)
    if n == 0:
        return {"n_queries": 0, "n_blocks": 0, "methods": {}, "paired_diff_mae": {}}

    uniq_b, inv = np.unique(block_ids, return_inverse=True)
    n_b = len(uniq_b)

    active = [m for m in ref_methods if m in preds]
    abs_err = {m: np.abs(preds[m] - truth) for m in active}

    true_jam = (truth < jam_thresh_kmh).astype(np.float64)
    true_ok = (truth >= jam_thresh_kmh).astype(np.float64)
    n_jam_tot = float(np.sum(true_jam))
    n_ok_tot = float(np.sum(true_ok))

    # Per-block aggregates for fast vectorized bootstrap
    b_cnt = np.bincount(inv, minlength=n_b).astype(np.float64)
    b_jam = np.bincount(inv, weights=true_jam, minlength=n_b)
    b_ok = np.bincount(inv, weights=true_ok, minlength=n_b)
    b_err = {m: np.bincount(inv, weights=abs_err[m], minlength=n_b) for m in active}
    b_miss = {m: np.bincount(inv, weights=true_jam * (preds[m] >= jam_thresh_kmh), minlength=n_b) for m in active}
    b_fa = {m: np.bincount(inv, weights=true_ok * (preds[m] < jam_thresh_kmh), minlength=n_b) for m in active}

    rng = np.random.default_rng(seed)
    draws = rng.integers(0, n_b, size=(n_boot, n_b))
    tot_n = np.maximum(b_cnt[draws].sum(axis=1), 1.0)
    tot_j = b_jam[draws].sum(axis=1)
    tot_o = b_ok[draws].sum(axis=1)

    boot_mae: dict[str, np.ndarray] = {}
    methods_out: dict[str, Any] = {}
    for m in active:
        mae_pt = float(np.mean(abs_err[m]))
        bm = b_err[m][draws].sum(axis=1) / tot_n
        boot_mae[m] = bm
        lo, hi = np.quantile(bm, [0.025, 0.975])

        miss_pt = float(100.0 * np.sum(b_miss[m]) / n_jam_tot) if n_jam_tot > 0 else None
        fa_pt = float(100.0 * np.sum(b_fa[m]) / n_ok_tot) if n_ok_tot > 0 else None

        miss_ci = None
        if n_jam_tot > 0:
            ok_j = tot_j > 0
            if np.any(ok_j):
                b_ms = 100.0 * b_miss[m][draws[ok_j]].sum(axis=1) / tot_j[ok_j]
                miss_ci = [round(float(x), 2) for x in np.quantile(b_ms, [0.025, 0.975])]
        fa_ci = None
        if n_ok_tot > 0:
            ok_o = tot_o > 0
            if np.any(ok_o):
                b_fas = 100.0 * b_fa[m][draws[ok_o]].sum(axis=1) / tot_o[ok_o]
                fa_ci = [round(float(x), 2) for x in np.quantile(b_fas, [0.025, 0.975])]

        methods_out[m] = {
            "mae_kmh": round(mae_pt, 3),
            "ci95_low": round(float(lo), 3),
            "ci95_high": round(float(hi), 3),
            "missed_jam_pct": round(miss_pt, 2) if miss_pt is not None else None,
            "missed_jam_ci95": miss_ci,
            "false_alarm_pct": round(fa_pt, 2) if fa_pt is not None else None,
            "false_alarm_ci95": fa_ci,
        }

    # Paired bootstrap differences
    pairs = [
        ("shifted_minus_as_is", "shifted", "as_is"),
        ("as_is_minus_usual", "as_is", "usual"),
        ("as_is_minus_own_speed", "as_is", "own_speed"),
        ("shifted_minus_usual", "shifted", "usual"),
        ("shifted_minus_own_speed", "shifted", "own_speed"),
        ("shifted_oracle_minus_as_is", "shifted_oracle", "as_is"),
        ("shifted_oracle_minus_shifted", "shifted_oracle", "shifted"),
    ]
    paired_out: dict[str, Any] = {}
    for pname, m1, m2 in pairs:
        if m1 not in active or m2 not in active:
            continue
        diff_pt = float(np.mean(abs_err[m1] - abs_err[m2]))
        bd = boot_mae[m1] - boot_mae[m2]
        d_lo, d_hi = np.quantile(bd, [0.025, 0.975])
        # Two-sided bootstrap p-value (normal approximation from paired SE + bootstrap tail)
        se = float(np.std(bd, ddof=1))
        if se > 1e-12:
            p_boot = float(2.0 * min(np.mean(bd <= 0.0), np.mean(bd >= 0.0)))
            p_boot = max(p_boot, 1.0 / (n_boot + 1))
        else:
            p_boot = 1.0 if abs(diff_pt) <= 1e-12 else (1.0 / (n_boot + 1))
        paired_out[pname] = {
            "diff_kmh": round(diff_pt, 3),
            "ci95_low": round(float(d_lo), 3),
            "ci95_high": round(float(d_hi), 3),
            "excludes_zero": bool((d_lo > 0.0) or (d_hi < 0.0)),
            "clearly_lower": bool(d_hi < 0.0),
            "p_value_two_sided": round(p_boot, 5),
        }

    return {
        "n_queries": int(n),
        "n_blocks": int(n_b),
        "n_true_jam": int(n_jam_tot),
        "n_true_non_jam": int(n_ok_tot),
        "methods": methods_out,
        "paired_diff_mae": paired_out,
    }


def evaluate_queries(
    grids: Sequence[LaneGrid],
    distance_m: float,
    age_s: float,
    jam_speed_kmh: float = FIXED_JAM_SPEED_KMH,
    jam_thresh_kmh: float = 20.0,
    query_dt_s: float = 10.0,
    query_dx_m: float = 20.0,
    block_s: float = 300.0,
    n_boot: int = 500,
    seed: int = 42,
    usual_window_s: float = 900.0,
    report_grids: Sequence[LaneGrid] | None = None,
    include_oracle: bool = True,
    shift_sign: float = 1.0,
    shuffle_report_times: bool = False,
    impute_worst: bool = False,
    min_causal_speed_mps: float = 2.0,
    dt_step_s: float = 1.0,
    use_row_midpoint_age: bool = False,
    return_arrays: bool = False,
) -> dict[str, Any]:
    """Evaluate all four methods (plus optional oracle) for one ``(distance_m, age_s)``."""
    if report_grids is None:
        report_grids = grids
    assert len(report_grids) == len(grids)

    c_jam_mps = jam_speed_kmh * KMH_TO_MPS
    truth_list: list[float] = []
    asis_list: list[float] = []
    shift_list: list[float] = []
    oracle_list: list[float] = []
    usual_list: list[float] = []
    own_list: list[float] = []
    block_list: list[int] = []
    sit_list: list[int] = []      # 0=free, 1=entering, 2=inside, 3=leaving
    lane_list: list[int] = []
    t_list: list[float] = []
    dt_arr_list: list[float] = []

    drops = {
        "total_candidates": 0,
        "kept": 0,
        "own_unobserved": 0,
        "truth_unreachable": 0,
        "truth_unobserved": 0,
        "age_before_start": 0,
        "as_is_unobserved": 0,
        "usual_insufficient": 0,
        "shift_out_of_bounds": 0,
        "shift_unobserved": 0,
        "causal_dt_failed": 0,
        "oracle_out_of_bounds": 0,
        "oracle_unobserved": 0,
    }

    rng_shuf = np.random.default_rng(seed + 10007)

    for g_idx, (rg, pg) in enumerate(zip(grids, report_grids)):
        dt_r, dx_r = rg.dt_s, rg.dx_m
        dt_p, dx_p = pg.dt_s, pg.dx_m

        # Optionally shuffle report time rows (Extra Check A4)
        p_arr = pg.speed_mps
        if shuffle_report_times:
            perm = rng_shuf.permutation(p_arr.shape[0])
            p_arr = p_arr[perm]

        win_cells = max(1, int(round(usual_window_s / dt_p)))
        min_usual_obs = max(3, min(30, int(round(0.2 * win_cells))))
        usual_g, _ = _compute_prefix_usual(p_arr, win_cells=win_cells, min_obs=min_usual_obs)

        q_dt_step = max(1, int(round(query_dt_s / dt_r)))
        q_dx_step = max(1, int(round(query_dx_m / dx_r)))
        d_cells_r = int(round(distance_m / dx_r))
        max_xi_r = rg.n_x - d_cells_r
        if max_xi_r <= 0:
            continue

        # Map report timestamps relative to real timestamps
        t_offset = rg.t_min_s - pg.t_min_s
        x_offset = rg.x_min_m - pg.x_min_m

        for ti_r in range(0, rg.n_t, q_dt_step):
            t_cur = rg.t_min_s + ti_r * dt_r
            t_rep = t_cur - age_s
            # Use ONLY report rows completely finished by t_rep (row k covers [k*dt_p, (k+1)*dt_p)).
            ti_p = int(np.floor((t_rep - pg.t_min_s) / dt_p + 1e-9)) - 1
            eff_age_s = (
                (t_cur - (pg.t_min_s + (ti_p + 0.5) * dt_p))
                if use_row_midpoint_age
                else age_s
            )
            for xi_r in range(0, max_xi_r, q_dx_step):
                drops["total_candidates"] += 1
                v_own = float(rg.speed_mps[ti_r, xi_r])
                if not np.isfinite(v_own):
                    drops["own_unobserved"] += 1
                    continue

                if ti_p < 0 or ti_p >= pg.n_t:
                    drops["age_before_start"] += 1
                    continue

                arr = _integrate_arrival_steps(
                    rg.speed_mps, ti_r, xi_r, distance_m, dt_r, dx_r,
                    causal_frozen_row=False, min_speed_mps=0.5, dt_step_s=dt_step_s,
                )
                if arr is None:
                    drops["truth_unreachable"] += 1
                    continue
                t_travel, ti_arr = arr
                x_cur = rg.x_min_m + (xi_r + 0.5) * dx_r
                x_tgt = x_cur + distance_m
                xi_tgt_r = int((x_tgt - rg.x_min_m) / dx_r)
                if xi_tgt_r < 0 or xi_tgt_r >= rg.n_x:
                    drops["truth_unreachable"] += 1
                    continue
                v_truth = float(rg.speed_mps[ti_arr, xi_tgt_r])
                if not np.isfinite(v_truth):
                    drops["truth_unobserved"] += 1
                    continue

                xi_tgt_p = int((x_tgt - pg.x_min_m) / dx_p)
                if xi_tgt_p < 0 or xi_tgt_p >= pg.n_x:
                    drops["as_is_unobserved"] += 1
                    continue

                v_asis = float(p_arr[ti_p, xi_tgt_p])
                v_usual = float(usual_g[ti_p, xi_tgt_p])

                # Causal arrival-time estimate strictly from frozen report row ti_p
                xi_cur_p = int((x_cur - pg.x_min_m) / dx_p)
                est_ok = False
                v_shift = float("nan")
                if 0 <= xi_cur_p < pg.n_x:
                    c_arr = _integrate_arrival_steps(
                        p_arr, ti_p, xi_cur_p, distance_m, dt_p, dx_p,
                        causal_frozen_row=True, min_speed_mps=min_causal_speed_mps, dt_step_s=dt_step_s,
                    )
                    if c_arr is None:
                        # Fallback causal estimate using own current speed (zero future leak)
                        dt_est = distance_m / max(v_own, min_causal_speed_mps)
                        est_ok = True
                    else:
                        dt_est = c_arr[0]
                        est_ok = True
                else:
                    dt_est = distance_m / max(v_own, min_causal_speed_mps)
                    est_ok = True

                if est_ok:
                    x_shift = x_tgt + shift_sign * c_jam_mps * (eff_age_s + dt_est)
                    xi_sh_p = int((x_shift - pg.x_min_m) / dx_p)
                    if xi_sh_p < 0 or xi_sh_p >= pg.n_x:
                        drops["shift_out_of_bounds"] += 1
                    else:
                        val_sh = float(p_arr[ti_p, xi_sh_p])
                        if np.isfinite(val_sh):
                            v_shift = val_sh
                        else:
                            drops["shift_unobserved"] += 1

                # Handle missing values: either impute worst-case (Extra Check B11) or drop for ALL
                if impute_worst:
                    if not np.isfinite(v_asis):
                        v_asis = 0.0 if v_truth >= jam_thresh_kmh * KMH_TO_MPS else 30.0
                    if not np.isfinite(v_usual):
                        v_usual = 0.0 if v_truth >= jam_thresh_kmh * KMH_TO_MPS else 30.0
                    if not np.isfinite(v_shift):
                        v_shift = 0.0 if v_truth >= jam_thresh_kmh * KMH_TO_MPS else 30.0
                else:
                    if not np.isfinite(v_asis):
                        drops["as_is_unobserved"] += 1
                        continue
                    if not np.isfinite(v_usual):
                        drops["usual_insufficient"] += 1
                        continue
                    if not np.isfinite(v_shift):
                        continue

                # Optional oracle upper limit (separate diagnostic only)
                v_oracle = float("nan")
                if include_oracle:
                    x_or = x_tgt + shift_sign * c_jam_mps * (eff_age_s + t_travel)
                    xi_or = int((x_or - pg.x_min_m) / dx_p)
                    if 0 <= xi_or < pg.n_x:
                        vo = float(p_arr[ti_p, xi_or])
                        if np.isfinite(vo):
                            v_oracle = vo
                        else:
                            drops["oracle_unobserved"] += 1
                    else:
                        drops["oracle_out_of_bounds"] += 1

                v_tr_k = v_truth * MPS_TO_KMH
                v_ow_k = v_own * MPS_TO_KMH
                own_jam = v_ow_k < jam_thresh_kmh
                tr_jam = v_tr_k < jam_thresh_kmh
                if (not own_jam) and (not tr_jam):
                    sit = 0  # free flow
                elif (not own_jam) and tr_jam:
                    sit = 1  # entering jam
                elif own_jam and tr_jam:
                    sit = 2  # inside jam
                else:
                    sit = 3  # leaving jam

                drops["kept"] += 1
                truth_list.append(v_tr_k)
                asis_list.append(v_asis * MPS_TO_KMH)
                shift_list.append(v_shift * MPS_TO_KMH)
                usual_list.append(v_usual * MPS_TO_KMH)
                own_list.append(v_ow_k)
                oracle_list.append(v_oracle * MPS_TO_KMH if np.isfinite(v_oracle) else np.nan)
                b_time = int(np.floor((t_cur - rg.t_min_s) / block_s))
                block_list.append(g_idx * 10000 + b_time)
                sit_list.append(sit)
                lane_list.append(rg.lane)
                t_list.append(t_cur)
                dt_arr_list.append(t_travel)

    truth_arr = np.asarray(truth_list, dtype=np.float64)
    preds: dict[str, np.ndarray] = {
        "as_is": np.asarray(asis_list, dtype=np.float64),
        "shifted": np.asarray(shift_list, dtype=np.float64),
        "usual": np.asarray(usual_list, dtype=np.float64),
        "own_speed": np.asarray(own_list, dtype=np.float64),
    }
    block_arr = np.asarray(block_list, dtype=np.int64)

    stats = _block_bootstrap_stats(truth_arr, preds, block_arr, jam_thresh_kmh, n_boot=n_boot, seed=seed)

    # Separate oracle upper limit on the subset where oracle is valid (never mixes into main)
    oracle_stats = None
    if include_oracle and len(oracle_list) > 0:
        or_arr = np.asarray(oracle_list, dtype=np.float64)
        ok_or = np.isfinite(or_arr)
        if np.any(ok_or):
            or_preds = {
                "as_is": preds["as_is"][ok_or],
                "shifted": preds["shifted"][ok_or],
                "shifted_oracle": or_arr[ok_or],
            }
            oracle_stats = _block_bootstrap_stats(
                truth_arr[ok_or], or_preds, block_arr[ok_or], jam_thresh_kmh, n_boot=n_boot, seed=seed,
                ref_methods=("as_is", "shifted", "shifted_oracle"),
            )

    res: dict[str, Any] = {
        "distance_m": float(distance_m),
        "age_s": float(age_s),
        "jam_speed_kmh": float(jam_speed_kmh),
        "jam_thresh_kmh": float(jam_thresh_kmh),
        "drops": drops,
        "stats": stats,
        "oracle_upper_limit": oracle_stats,
    }
    if return_arrays:
        res["_arrays"] = {
            "truth": truth_arr,
            "preds": preds,
            "oracle": np.asarray(oracle_list, dtype=np.float64),
            "blocks": block_arr,
            "situation": np.asarray(sit_list, dtype=np.int8),
            "lane": np.asarray(lane_list, dtype=np.int16),
            "t_s": np.asarray(t_list, dtype=np.float64),
            "dt_travel_s": np.asarray(dt_arr_list, dtype=np.float64),
        }
    return res


def find_gone_bad_age(results_by_age: Sequence[dict[str, Any]]) -> float | None:
    """First age where `as_is` MAE is no longer clearly lower than BOTH `usual` and `own_speed`."""
    for r in sorted(results_by_age, key=lambda z: z["age_s"]):
        pd_map = r["stats"].get("paired_diff_mae", {})
        if not pd_map:
            return float(r["age_s"])
        u_low = pd_map.get("as_is_minus_usual", {}).get("clearly_lower", False)
        o_low = pd_map.get("as_is_minus_own_speed", {}).get("clearly_lower", False)
        if not (u_low and o_low):
            return float(r["age_s"])
    return None
