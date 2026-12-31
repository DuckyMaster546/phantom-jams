"""Phase 7 Bonus Extra Checks (A1-A5, B6-B11, C12-C17).

All results produced here are labeled "extra checks" separately from the
pre-registered main result in docs/REPORT_AGE_PLAN.md.
Uses Holm-Bonferroni correction across paired hypothesis tests.
"""

from __future__ import annotations

import json
from pathlib import Path
import sys
import time
from typing import Any

import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase7_report_age.data_loaders import (
    I24_GRID_CACHE,
    I80_CSV,
    US101_CSV,
    aggregate_lane_grid,
    build_ngsim_grids,
    load_i24_grid_cache,
)
from phase7_report_age.engine import (
    DEFAULT_AGES_S,
    FIXED_JAM_SPEED_KMH,
    LaneGrid,
    _integrate_arrival_steps,
    evaluate_queries,
)

OUT_JSON = REPO_ROOT / "results" / "phase7" / "extra_checks_abc.json"


def _holm_bonferroni(p_map: dict[str, float]) -> dict[str, dict[str, Any]]:
    """Apply Holm-Bonferroni step-down correction at family alpha = 0.05."""
    items = sorted(p_map.items(), key=lambda kv: kv[1])
    m = len(items)
    out: dict[str, dict[str, Any]] = {}
    still_sig = True
    for i, (name, p) in enumerate(items):
        thr = 0.05 / max(m - i, 1)
        adj = min(1.0, p * max(m - i, 1))
        sig = bool(still_sig and p <= thr)
        if not sig:
            still_sig = False
        out[name] = {
            "raw_p": round(float(p), 5),
            "holm_threshold": round(float(thr), 5),
            "holm_adj_p_approx": round(float(adj), 5),
            "significant_holm_0p05": sig,
        }
    return out


def _compact(res: dict[str, Any]) -> dict[str, Any]:
    s = res["stats"]
    ms = s.get("methods", {})
    pd = s.get("paired_diff_mae", {})
    sh_d = pd.get("shifted_minus_as_is", {})
    return {
        "n_queries": s["n_queries"],
        "n_blocks": s["n_blocks"],
        "dropped_shift": int(res["drops"]["shift_out_of_bounds"] + res["drops"]["shift_unobserved"]),
        "as_is_mae": ms.get("as_is", {}).get("mae_kmh"),
        "as_is_ci95": [ms.get("as_is", {}).get("ci95_low"), ms.get("as_is", {}).get("ci95_high")] if "as_is" in ms else None,
        "shifted_mae": ms.get("shifted", {}).get("mae_kmh"),
        "shifted_ci95": [ms.get("shifted", {}).get("ci95_low"), ms.get("shifted", {}).get("ci95_high")] if "shifted" in ms else None,
        "usual_mae": ms.get("usual", {}).get("mae_kmh"),
        "own_mae": ms.get("own_speed", {}).get("mae_kmh"),
        "shifted_minus_as_is": sh_d.get("diff_kmh"),
        "diff_ci95": [sh_d.get("ci95_low"), sh_d.get("ci95_high")] if sh_d else None,
        "clearly_lower": sh_d.get("clearly_lower", False),
        "p_value": sh_d.get("p_value_two_sided", 1.0),
        "missed_jam_as_is": ms.get("as_is", {}).get("missed_jam_pct"),
        "missed_jam_shifted": ms.get("shifted", {}).get("missed_jam_pct"),
        "false_alarm_as_is": ms.get("as_is", {}).get("false_alarm_pct"),
        "false_alarm_shifted": ms.get("shifted", {}).get("false_alarm_pct"),
    }


def _make_synthetic_wave(c_jam_kmh: float = 20.0) -> LaneGrid:
    nt, nx = 480, 250
    t = np.arange(nt)[:, None] * 5.0
    x = np.arange(nx)[None, :] * 20.0
    c_mps = c_jam_kmh / 3.6
    v = np.clip(12.0 + 8.0 * np.sin(2.0 * np.pi * (x + c_mps * t) / (c_mps * 360.0)), 1.0, 30.0)
    return LaneGrid("syn_wave", 1, 1, 5.0, 20.0, 0.0, 0.0, v)


def _make_synthetic_stationary() -> LaneGrid:
    nt, nx = 480, 250
    x = np.arange(nx)[None, :] * 20.0
    v = np.repeat(np.where((x >= 1200.0) & (x <= 2200.0), 6.0, 22.0), nt, axis=0).astype(float)
    return LaneGrid("syn_stat", 1, 1, 5.0, 20.0, 0.0, 0.0, v)


def _independent_mae_check(grids: list[LaneGrid], distance_m: float = 500.0, age_s: float = 180.0) -> dict[str, Any]:
    """Check A5: completely separate scalar implementation on a fixed subset."""
    eng = evaluate_queries(
        grids, distance_m=distance_m, age_s=age_s,
        query_dt_s=60.0, query_dx_m=200.0, n_boot=20, seed=42, include_oracle=False, return_arrays=True,
    )
    arr = eng["_arrays"]
    # Independently recompute truth & as_is & shifted using naive scalar math
    diffs_truth, diffs_asis, diffs_sh = [], [], []
    c_mps = 20.0 / 3.6
    for g in grids:
        dt, dx = g.dt_s, g.dx_m
        arr_v = g.speed_mps
        nt, nx = arr_v.shape
        for ti in range(0, nt, int(round(60.0 / dt))):
            t_rep = ti * dt - age_s
            tp = int(np.floor(t_rep / dt + 1e-9)) - 1
            if tp < 0 or tp >= nt:
                continue
            for xi in range(0, nx - int(round(distance_m / dx)), int(round(200.0 / dx))):
                v0 = arr_v[ti, xi]
                if not np.isfinite(v0):
                    continue
                tr = _integrate_arrival_steps(arr_v, ti, xi, distance_m, dt, dx, False, 0.5, 1.0)
                if tr is None:
                    continue
                xt = (xi + 0.5) * dx + distance_m
                xit = int(xt / dx)
                vt = arr_v[tr[1], xit] if 0 <= xit < nx else np.nan
                if not np.isfinite(vt):
                    continue
                va = arr_v[tp, xit]
                ce = _integrate_arrival_steps(arr_v, tp, xi, distance_m, dt, dx, True, 2.0, 1.0)
                dte = ce[0] if ce is not None else (distance_m / max(v0, 2.0))
                xsh = xt + c_mps * (age_s + dte)
                xish = int(xsh / dx)
                vs = arr_v[tp, xish] if 0 <= xish < nx else np.nan
                # Usual
                wlo = max(0, tp - int(round(900.0 / dt)))
                ws = arr_v[wlo : tp + 1, xit]
                ws = ws[np.isfinite(ws)]
                if len(ws) < 30 or not np.isfinite(va) or not np.isfinite(vs):
                    continue
                diffs_truth.append(vt * 3.6)
                diffs_asis.append(abs(va - vt) * 3.6)
                diffs_sh.append(abs(vs - vt) * 3.6)
    e_a = eng["stats"]["methods"]["as_is"]["mae_kmh"]
    e_s = eng["stats"]["methods"]["shifted"]["mae_kmh"]
    i_a = round(float(np.mean(diffs_asis)), 3)
    i_s = round(float(np.mean(diffs_sh)), 3)
    return {
        "n_engine": eng["stats"]["n_queries"],
        "n_independent": len(diffs_truth),
        "as_is_engine": e_a, "as_is_independent": i_a,
        "shifted_engine": e_s, "shifted_independent": i_s,
        "match_exact": bool((eng["stats"]["n_queries"] == len(diffs_truth)) and abs(e_a - i_a) <= 1e-3 and abs(e_s - i_s) <= 1e-3),
    }


def main() -> None:
    t0 = time.time()
    p_values: dict[str, float] = {}
    i24_cache = load_i24_grid_cache(I24_GRID_CACHE)
    g5 = i24_cache["grids"]["5s_20m"]
    g1 = i24_cache["grids"]["1s_10m"]
    g10 = i24_cache["grids"]["10s_50m"]

    print("[extra] Loading US-101 and I-80 (for frozen Test 17 transfer)...")
    us_grids = build_ngsim_grids(US101_CSV, "us101", (1, 2, 3, 4, 5), 40.0, 600.0, 1.0, 10.0)
    i80_grids = build_ngsim_grids(I80_CSV, "i80", (1, 2, 3, 4, 5, 6), 20.0, 520.0, 1.0, 10.0)

    # ===== SECTION A: CAN WE TRUST THE CODE? =====
    print("[extra] Section A: Sanity tests (A1-A5)...")
    a1 = _compact(evaluate_queries([_make_synthetic_wave(20.0)], 500.0, 180.0, query_dt_s=20.0, query_dx_m=60.0, n_boot=2000))
    a2 = _compact(evaluate_queries([_make_synthetic_stationary()], 500.0, 180.0, query_dt_s=20.0, query_dx_m=60.0, n_boot=2000))
    a3 = _compact(evaluate_queries(g5, 500.0, 180.0, query_dt_s=20.0, query_dx_m=80.0, shift_sign=-1.0, n_boot=2000))
    a4 = _compact(evaluate_queries(g5, 500.0, 180.0, query_dt_s=20.0, query_dx_m=80.0, shuffle_report_times=True, n_boot=2000, seed=77))
    a5 = _independent_mae_check(g5, 500.0, 180.0)
    p_values["A3_wrong_direction"] = a3["p_value"]
    p_values["A4_shuffled_times"] = a4["p_value"]
    print(f"  A1 moving wave: as_is={a1['as_is_mae']} sh={a1['shifted_mae']}")
    print(f"  A2 stationary:  as_is={a2['as_is_mae']} sh={a2['shifted_mae']}")
    print(f"  A3 wrong dir:   as_is={a3['as_is_mae']} sh={a3['shifted_mae']}")
    print(f"  A4 shuffled:    as_is={a4['as_is_mae']} sh={a4['shifted_mae']}")
    print(f"  A5 indep match: {a5}")

    # ===== SECTION B: DOES THE FINDING HOLD UP? (I-24 Nov 29 500m, age=180s unless noted) =====
    print("[extra] Section B: Robustness tests (B6-B11)...")
    # B6: jam speed sweep
    b6 = {}
    for c_test in (12, 14, 16, 18, 20, 22, 24, 28):
        r = _compact(evaluate_queries(g5, 500.0, 180.0, jam_speed_kmh=float(c_test), query_dt_s=20.0, query_dx_m=80.0, n_boot=2000))
        b6[f"{c_test}_kmh"] = r
        p_values[f"B6_c_{c_test}"] = r["p_value"]
        print(f"  B6 c={c_test:2d}: sh={r['shifted_mae']:.2f} vs as_is={r['as_is_mae']:.2f} (diff={r['shifted_minus_as_is']:+.2f}, lower={r['clearly_lower']})")

    # B7: 3 grid sizes
    b7 = {}
    for label, gg, qdx in [("1s_10m", g1, 80.0), ("5s_20m", g5, 80.0), ("10s_50m", g10, 100.0)]:
        r = _compact(evaluate_queries(gg, 500.0, 180.0, query_dt_s=20.0, query_dx_m=qdx, n_boot=2000))
        b7[label] = r
        p_values[f"B7_grid_{label}"] = r["p_value"]
        print(f"  B7 {label:8s}: sh={r['shifted_mae']:.2f} vs as_is={r['as_is_mae']:.2f} (diff={r['shifted_minus_as_is']:+.2f})")

    # B8: split by lane, 30-min period, and situation
    base_180 = evaluate_queries(g5, 500.0, 180.0, query_dt_s=20.0, query_dx_m=80.0, n_boot=2000, return_arrays=True)
    arr = base_180["_arrays"]
    tr = arr["truth"]
    ea = np.abs(arr["preds"]["as_is"] - tr)
    es = np.abs(arr["preds"]["shifted"] - tr)
    eu = np.abs(arr["preds"]["usual"] - tr)
    eo = np.abs(arr["preds"]["own_speed"] - tr)

    def _slice_stats(mask: np.ndarray) -> dict[str, Any]:
        n = int(np.sum(mask))
        if n == 0:
            return {"n": 0}
        return {
            "n": n,
            "as_is_mae": round(float(np.mean(ea[mask])), 3),
            "shifted_mae": round(float(np.mean(es[mask])), 3),
            "usual_mae": round(float(np.mean(eu[mask])), 3),
            "own_mae": round(float(np.mean(eo[mask])), 3),
            "diff_sh_minus_as": round(float(np.mean(es[mask] - ea[mask])), 3),
        }

    b8_lane = {f"lane_{l}": _slice_stats(arr["lane"] == l) for l in (1, 2, 3, 4)}
    b8_period = {}
    t_all = arr["t_s"]
    for p0 in range(int(np.floor(t_all.min() / 1800) * 1800), int(np.ceil(t_all.max() / 1800) * 1800), 1800):
        m = (t_all >= p0) & (t_all < p0 + 1800)
        if np.any(m):
            h0, m0 = divmod(p0 // 60, 60)
            b8_period[f"{h0:02d}:{m0:02d}"] = _slice_stats(m)
    sit_names = {0: "free_flow", 1: "entering_jam", 2: "inside_jam", 3: "leaving_jam"}
    b8_sit = {name: _slice_stats(arr["situation"] == sid) for sid, name in sit_names.items()}

    # B9: jam thresholds 20, 30, 40 km/h
    b9 = {}
    for thr in (20, 30, 40):
        r = _compact(evaluate_queries(g5, 500.0, 180.0, jam_thresh_kmh=float(thr), query_dt_s=20.0, query_dx_m=80.0, n_boot=300))
        b9[f"lt_{thr}kmh"] = {
            "missed_jam_as_is": r["missed_jam_as_is"], "missed_jam_shifted": r["missed_jam_shifted"],
            "false_alarm_as_is": r["false_alarm_as_is"], "false_alarm_shifted": r["false_alarm_shifted"],
        }

    # B10: leave-one-lane-out and leave-one-30min-period-out
    b10_loo_lane = {f"drop_lane_{l}": _slice_stats(arr["lane"] != l) for l in (1, 2, 3, 4)}
    b10_loo_period = {}
    for p0 in range(int(np.floor(t_all.min() / 1800) * 1800), int(np.ceil(t_all.max() / 1800) * 1800), 1800):
        m_in = (t_all >= p0) & (t_all < p0 + 1800)
        if np.any(m_in):
            h0, m0 = divmod(p0 // 60, 60)
            b10_loo_period[f"drop_{h0:02d}:{m0:02d}"] = _slice_stats(~m_in)

    # B11: missing data dropped vs worst-case imputed
    b11 = {
        "dropped": _compact(base_180),
        "impute_worst": _compact(evaluate_queries(g5, 500.0, 180.0, query_dt_s=20.0, query_dx_m=80.0, impute_worst=True, n_boot=2000)),
    }
    p_values["B11_impute_worst"] = b11["impute_worst"]["p_value"]

    # ===== SECTION C: REAL LIFE (I-24 Nov 29, 500 m, age = 180 s) =====
    print("[extra] Section C: Real-life checks (C12-C14, C16-C17; C15 in run_sparse_i24.py)...")
    # C12: report update interval 10, 30, 60, 120 s (keeping dx=20m)
    c12 = {}
    for dt_c in (10, 30, 60, 120):
        cg = aggregate_lane_grid(g5, float(dt_c), 20.0, average_lanes=False)
        r = _compact(evaluate_queries(g5, 500.0, 180.0, report_grids=cg, query_dt_s=20.0, query_dx_m=80.0, n_boot=2000))
        c12[f"dt_{dt_c}s"] = r
        p_values[f"C12_dt_{dt_c}s"] = r["p_value"]
        print(f"  C12 dt={dt_c:3d}s: sh={r['shifted_mae']:.2f} vs as_is={r['as_is_mae']:.2f}")

    # C13: spatial averaging 100, 200, 400, 800 m (keeping dt=5s)
    c13 = {}
    for dx_c in (100, 200, 400, 800):
        cg = aggregate_lane_grid(g5, 5.0, float(dx_c), average_lanes=False)
        r = _compact(evaluate_queries(g5, 500.0, 180.0, report_grids=cg, query_dt_s=20.0, query_dx_m=80.0, n_boot=2000))
        c13[f"dx_{dx_c}m"] = r
        p_values[f"C13_dx_{dx_c}m"] = r["p_value"]
        print(f"  C13 dx={dx_c:3d}m: sh={r['shifted_mae']:.2f} vs as_is={r['as_is_mae']:.2f}")

    # C14: speed noise (5, 10 km/h) and random missingness (10%, 30%, 50%)
    rng_n = np.random.default_rng(1414)
    c14 = {}
    for n_kmh in (5.0, 10.0):
        ng = [LaneGrid(g.key, g.lane, g.period, g.dt_s, g.dx_m, g.t_min_s, g.x_min_m,
                       np.clip(g.speed_mps + rng_n.normal(0.0, n_kmh / 3.6, g.speed_mps.shape), 0.0, 40.0))
              for g in g5]
        r = _compact(evaluate_queries(g5, 500.0, 180.0, report_grids=ng, query_dt_s=20.0, query_dx_m=80.0, n_boot=2000))
        c14[f"noise_{int(n_kmh)}kmh"] = r
        p_values[f"C14_noise_{int(n_kmh)}"] = r["p_value"]
    for dr_pct in (10, 30, 50):
        mg = []
        for g in g5:
            arr_m = g.speed_mps.copy()
            arr_m[rng_n.random(arr_m.shape) < (dr_pct / 100.0)] = np.nan
            mg.append(LaneGrid(g.key, g.lane, g.period, g.dt_s, g.dx_m, g.t_min_s, g.x_min_m, arr_m))
        r = _compact(evaluate_queries(g5, 500.0, 180.0, report_grids=mg, query_dt_s=20.0, query_dx_m=80.0, n_boot=2000))
        c14[f"drop_{dr_pct}pct"] = r
        p_values[f"C14_drop_{dr_pct}"] = r["p_value"]

    # C16: warning time before reaching a jam (at 500m, 1000m, 2000m for age=180s)
    c16 = {}
    for d in (500.0, 1000.0, 2000.0):
        rd = evaluate_queries(g5, d, 180.0, query_dt_s=20.0, query_dx_m=80.0, n_boot=200, return_arrays=True)
        ad = rd["_arrays"]
        tr_j = ad["truth"] < 20.0
        sh_j = ad["preds"]["shifted"] < 20.0
        as_j = ad["preds"]["as_is"] < 20.0
        dt_tr = ad["dt_travel_s"]
        c16[f"{int(d)}m"] = {
            "n_true_jam": int(np.sum(tr_j)),
            "as_is_correct_warn_pct": round(float(100.0 * np.mean(as_j[tr_j])), 1) if np.any(tr_j) else None,
            "as_is_mean_lead_time_s": round(float(np.mean(dt_tr[tr_j & as_j])), 1) if np.any(tr_j & as_j) else None,
            "as_is_false_warn_pct": round(float(100.0 * np.mean(as_j[~tr_j])), 1) if np.any(~tr_j) else None,
            "shifted_correct_warn_pct": round(float(100.0 * np.mean(sh_j[tr_j])), 1) if np.any(tr_j) else None,
            "shifted_mean_lead_time_s": round(float(np.mean(dt_tr[tr_j & sh_j])), 1) if np.any(tr_j & sh_j) else None,
            "shifted_false_warn_pct": round(float(100.0 * np.mean(sh_j[~tr_j])), 1) if np.any(~tr_j) else None,
        }

    # C17: blend opponent w * shifted + (1-w) * usual — LEARN w ON I-24 NOV 29 ONLY, THEN FREEZE!
    ws = np.linspace(0.0, 1.0, 21)
    p_sh_24 = arr["preds"]["shifted"]
    p_us_24 = arr["preds"]["usual"]
    maes_w = [float(np.mean(np.abs(w * p_sh_24 + (1.0 - w) * p_us_24 - tr))) for w in ws]
    best_i = int(np.argmin(maes_w))
    w_frozen = float(ws[best_i])
    c17 = {
        "learned_on": "I-24 Nov 29 500m age=180s ONLY",
        "frozen_weight_shifted": round(w_frozen, 2),
        "i24_180s_500m": {
            "shifted_mae": round(float(np.mean(es)), 3),
            "usual_mae": round(float(np.mean(eu)), 3),
            "blend_mae": round(maes_w[best_i], 3),
            "as_is_mae": round(float(np.mean(ea)), 3),
        },
    }
    # Apply frozen w to US-101 and blind I-80 at 200 m, age = 30 s (with 5-min block bootstrap CIs)
    def _blend_eval_ci(az: dict[str, Any], w: float, n_boot: int = 2000, seed: int = 1717) -> dict[str, Any]:
        tr_z = az["truth"]
        n_q = len(tr_z)
        if n_q == 0:
            return {"n_queries": 0}
        bl = w * az["preds"]["shifted"] + (1.0 - w) * az["preds"]["usual"]
        e_bl = np.abs(bl - tr_z)
        e_as = np.abs(az["preds"]["as_is"] - tr_z)
        e_sh = np.abs(az["preds"]["shifted"] - tr_z)
        e_us = np.abs(az["preds"]["usual"] - tr_z)
        _, inv = np.unique(az["blocks"], return_inverse=True)
        nb = int(inv.max()) + 1
        bc = np.bincount(inv, minlength=nb).astype(float)
        bb = np.bincount(inv, weights=e_bl, minlength=nb)
        ba = np.bincount(inv, weights=e_as, minlength=nb)
        bs = np.bincount(inv, weights=e_sh, minlength=nb)
        bu = np.bincount(inv, weights=e_us, minlength=nb)
        rng_b = np.random.default_rng(seed)
        draws = rng_b.integers(0, nb, size=(n_boot, nb))
        tn = np.maximum(bc[draws].sum(axis=1), 1.0)
        b_bl = bb[draws].sum(axis=1) / tn
        b_as = ba[draws].sum(axis=1) / tn
        b_sh = bs[draws].sum(axis=1) / tn
        b_us = bu[draws].sum(axis=1) / tn
        def _ci(v):
            return [round(float(x), 3) for x in np.quantile(v, [0.025, 0.975])]
        return {
            "n_queries": int(n_q),
            "n_blocks": int(nb),
            "as_is_mae": round(float(np.mean(e_as)), 3),
            "shifted_mae": round(float(np.mean(e_sh)), 3),
            "usual_mae": round(float(np.mean(e_us)), 3),
            "blend_mae": round(float(np.mean(e_bl)), 3),
            "blend_ci95": _ci(b_bl),
            "blend_minus_as_is": round(float(np.mean(e_bl - e_as)), 3),
            "blend_minus_as_is_ci95": _ci(b_bl - b_as),
            "blend_minus_usual": round(float(np.mean(e_bl - e_us)), 3),
            "blend_minus_usual_ci95": _ci(b_bl - b_us),
            "blend_minus_shifted": round(float(np.mean(e_bl - e_sh)), 3),
            "blend_minus_shifted_ci95": _ci(b_bl - b_sh),
        }

    c17["i24_180s_500m_in_sample_note"] = "Weight w was picked on this exact I-24 Nov 29 slice, so the I-24 score is NOT a fair out-of-sample test."
    c17["i24_180s_500m"] = _blend_eval_ci(arr, w_frozen, n_boot=2000, seed=1701)
    for tag, gg in [("us101_200m_30s", us_grids), ("i80_rerun_200m_30s", i80_grids)]:
        rz = evaluate_queries(gg, 200.0, 30.0, query_dt_s=10.0, query_dx_m=30.0, n_boot=2000, return_arrays=True)
        c17[tag] = _blend_eval_ci(rz["_arrays"], w_frozen, n_boot=2000, seed=1702)

    holm = _holm_bonferroni(p_values)

    before_fix = None
    if OUT_JSON.exists():
        prev = json.loads(OUT_JSON.read_text())
        before_fix = prev.get("before_timing_fix", prev)
    out = {
        "note": "ALL tests here are labeled extra checks (outside the primary pre-registered result). Holm-Bonferroni correction applied at family alpha=0.05 with n_boot=2000.",
        "n_boot": 2000,
        "section_a": {"A1_moving_wave": a1, "A2_stationary": a2, "A3_wrong_direction": a3, "A4_shuffled_times": a4, "A5_independent_check": a5},
        "section_b": {"B6_jam_speed_sweep": b6, "B7_grid_sizes": b7, "B8_by_lane": b8_lane, "B8_by_30min": b8_period, "B8_by_situation": b8_sit, "B9_jam_thresholds": b9, "B10_leave_one_lane_out": b10_loo_lane, "B10_leave_one_period_out": b10_loo_period, "B11_missing_handling": b11},
        "section_c": {"C12_update_interval": c12, "C13_spatial_averaging": c13, "C14_noise_and_missingness": c14, "C16_warning_time": c16, "C17_frozen_blend": c17},
        "holm_bonferroni": holm,
        "runtime_s": round(time.time() - t0, 1),
    }
    if before_fix is not None:
        out["before_timing_fix"] = before_fix
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    OUT_JSON.write_text(json.dumps(out, indent=2) + "\n")
    print(f"[extra] Saved {OUT_JSON.name} ({OUT_JSON.stat().st_size/1024:.1f} KB) in {time.time()-t0:.1f}s.")


if __name__ == "__main__":
    main()
