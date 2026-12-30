"""Phase 7 Part C: Run main report-age evaluation + I-24 reality checks.

Strictly obeys docs/REPORT_AGE_PLAN.md and its 2026-12-30 addendum:
1. Evaluates I-24 Nov 29 (already inspected — dev/comparison with owner's early table).
2. Evaluates US-101 Periods 1-3 (already inspected — second check).
3. Evaluates I-80 Emeryville Periods 1-3 (BLIND TEST — run ONCE, jam speed
   measured strictly AFTER the blind run and never used to change 20 km/h).
4. Runs I-24 Nov 29 commercial-style reality check (all lanes, 60 s, 800 m at 3 & 5 min).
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

from phase6_i24.wave_estimator import estimate_wave_speed_integer_lag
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
    evaluate_queries,
    find_gone_bad_age,
)

OUT_DIR = REPO_ROOT / "results" / "phase7"


def _load_before_fix(path: Path) -> dict[str, Any] | None:
    if not path.exists():
        return None
    existing = json.loads(path.read_text())
    if "before_timing_fix" in existing:
        return existing["before_timing_fix"]
    return existing


def _strip_arrays(res: dict[str, Any]) -> dict[str, Any]:
    return {k: v for k, v in res.items() if k != "_arrays"}


def _run_suite(
    grids: list[LaneGrid],
    distances_m: tuple[float, ...],
    ages_s: tuple[int, ...] = DEFAULT_AGES_S,
    query_dt_s: float = 10.0,
    query_dx_m: float = 20.0,
    seed: int = 42,
    n_boot: int = 500,
) -> dict[str, Any]:
    out: dict[str, Any] = {"distances": {}, "gone_bad_age_s": {}, "shift_works_ages_s": {}}
    for d in distances_m:
        d_key = f"{int(d)}m"
        rows = []
        for age in ages_s:
            r = evaluate_queries(
                grids, distance_m=float(d), age_s=float(age),
                jam_speed_kmh=FIXED_JAM_SPEED_KMH, jam_thresh_kmh=20.0,
                query_dt_s=query_dt_s, query_dx_m=query_dx_m,
                block_s=300.0, n_boot=n_boot, seed=seed + int(age),
                include_oracle=True,
            )
            rows.append(_strip_arrays(r))
        out["distances"][d_key] = rows
        out["gone_bad_age_s"][d_key] = find_gone_bad_age(rows)
        works = []
        for r in rows:
            pd_sh = r["stats"].get("paired_diff_mae", {}).get("shifted_minus_as_is", {})
            if pd_sh.get("clearly_lower", False):
                works.append(int(r["age_s"]))
        out["shift_works_ages_s"][d_key] = works
    return out


def _measure_ngsim_wave_speed(grids: list[LaneGrid]) -> dict[str, Any]:
    """Measure backward jam speed using the unbiased Milestone 1B estimator."""
    vals = []
    per_lp = []
    for g in grids:
        ne = estimate_wave_speed_integer_lag(
            g.speed_mps, dt_s=g.dt_s, dx_m=g.dx_m,
            min_dist_m=100.0, max_dist_m=380.0,
            block_s=150.0, n_boot=100, seed=42 + g.period * 10 + g.lane,
            observed_mask=np.isfinite(g.speed_mps),
        )
        per_lp.append({
            "key": g.key, "period": g.period, "lane": g.lane,
            "detected": bool(ne.wave_detected),
            "wave_speed_kmh": round(float(ne.wave_speed_kmh), 3) if np.isfinite(ne.wave_speed_kmh) else None,
            "r": round(float(ne.mean_corr_peak), 3) if np.isfinite(ne.mean_corr_peak) else None,
            "r2": round(float(ne.fit_r2), 3) if np.isfinite(ne.fit_r2) else None,
        })
        if ne.wave_detected and np.isfinite(ne.wave_speed_kmh) and ne.wave_speed_kmh < 0.0:
            vals.append(float(ne.wave_speed_kmh))
    arr = np.asarray(vals, dtype=float)
    return {
        "n_detected_neg": int(len(arr)),
        "n_total": int(len(grids)),
        "mean_kmh": round(float(np.mean(arr)), 3) if len(arr) else None,
        "median_kmh": round(float(np.median(arr)), 3) if len(arr) else None,
        "std_kmh": round(float(np.std(arr, ddof=1)), 3) if len(arr) > 1 else None,
        "per_lane_period": per_lp,
    }


def main() -> None:
    t0 = time.time()
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    # 1. I-24 Nov 29 (already inspected)
    print("[main] Loading compact I-24 Nov 29 grids...")
    i24_cache = load_i24_grid_cache(I24_GRID_CACHE)
    i24_5_20 = i24_cache["grids"]["5s_20m"]
    print(f"[main] Running I-24 Nov 29 report-age suite (500, 1000, 2000 m)...")
    i24_res = _run_suite(i24_5_20, distances_m=(500.0, 1000.0, 2000.0), query_dt_s=20.0, query_dx_m=80.0, seed=42)
    i24_p = OUT_DIR / "report_age_i24_nov29.json"
    i24_before = _load_before_fix(i24_p)
    i24_res["dataset"] = "I-24 MOTION WB Nov 29, 2022 (already inspected)"
    i24_res["grid"] = "5s_20m"
    i24_res["fixed_jam_speed_kmh"] = FIXED_JAM_SPEED_KMH
    if i24_before is not None:
        i24_res["before_timing_fix"] = i24_before
    i24_p.write_text(json.dumps(i24_res, indent=2) + "\n")
    print("[main] I-24 500m gone_bad_age_s:", i24_res["gone_bad_age_s"]["500m"], "shift_works:", i24_res["shift_works_ages_s"]["500m"])
    for r in i24_res["distances"]["500m"]:
        ms = r["stats"]["methods"]
        orc = r["oracle_upper_limit"]["methods"]["shifted_oracle"]["mae_kmh"] if r["oracle_upper_limit"] else None
        print(f"  I-24 500m age={int(r['age_s']):3d}s n={r['stats']['n_queries']:5d} drop={r['drops']['shift_out_of_bounds']+r['drops']['shift_unobserved']:4d} | as_is={ms['as_is']['mae_kmh']:.2f} sh={ms['shifted']['mae_kmh']:.2f} (orc={orc:.2f}) usual={ms['usual']['mae_kmh']:.2f} own={ms['own_speed']['mae_kmh']:.2f}")

    # Commercial-style reality check on I-24 Nov 29 (all lanes, 60 s, 800 m, at 180 s and 300 s)
    print("[main] Running I-24 commercial-style check (all lanes, 60 s, 800 m)...")
    i24_comm = aggregate_lane_grid(i24_5_20, new_dt_s=60.0, new_dx_m=800.0, average_lanes=True)
    comm_rows = []
    comm_mid_rows = []
    for age in (0, 60, 120, 180, 300):
        r = evaluate_queries(
            i24_5_20, distance_m=500.0, age_s=float(age),
            jam_speed_kmh=FIXED_JAM_SPEED_KMH, jam_thresh_kmh=20.0,
            query_dt_s=20.0, query_dx_m=80.0, block_s=300.0, n_boot=500, seed=142 + age,
            report_grids=i24_comm, include_oracle=True, use_row_midpoint_age=False,
        )
        comm_rows.append(_strip_arrays(r))
        ms = r["stats"]["methods"]
        print(f"  COMM 500m age={age:3d}s n={r['stats']['n_queries']:5d} | as_is={ms['as_is']['mae_kmh']:.2f} sh={ms['shifted']['mae_kmh']:.2f} usual={ms['usual']['mae_kmh']:.2f} own={ms['own_speed']['mae_kmh']:.2f}")
        # Extra sensitivity check: shift by true age of the finished row's midpoint
        rm = evaluate_queries(
            i24_5_20, distance_m=500.0, age_s=float(age),
            jam_speed_kmh=FIXED_JAM_SPEED_KMH, jam_thresh_kmh=20.0,
            query_dt_s=20.0, query_dx_m=80.0, block_s=300.0, n_boot=500, seed=142 + age,
            report_grids=i24_comm, include_oracle=True, use_row_midpoint_age=True,
        )
        comm_mid_rows.append(_strip_arrays(rm))
        msm = rm["stats"]["methods"]
        print(f"  COMM-MID (extra) age={age:3d}s | as_is={msm['as_is']['mae_kmh']:.2f} sh={msm['shifted']['mae_kmh']:.2f}")
    comm_p = OUT_DIR / "i24_commercial_check.json"
    comm_before = _load_before_fix(comm_p)
    comm_out: dict[str, Any] = {
        "description": "All 4 WB lanes averaged, 60 s bins, 800 m chunks (matching CIRCLES Table 1 INRIX description). Main shift uses preregistered c_jam*(age + dt_est).",
        "rows_500m": comm_rows,
        "rows_500m_midpoint_age_extra": comm_mid_rows,
        "midpoint_age_extra_note": "Extra sensitivity check only: shifts by c_jam*((t - row_midpoint) + dt_est). Does not replace main result.",
    }
    if comm_before is not None:
        comm_out["before_timing_fix"] = comm_before
    comm_p.write_text(json.dumps(comm_out, indent=2) + "\n")

    # 2. US-101 Periods 1-3 (already inspected — second check)
    print("[main] Building US-101 1s_10m grids (lanes 1-5, Periods 1-3)...")
    us_grids = build_ngsim_grids(US101_CSV, "us101", lanes=(1, 2, 3, 4, 5), x_min_m=40.0, x_max_m=600.0, dt_s=1.0, dx_m=10.0)
    print("[main] Running US-101 report-age suite (200, 300, 400 m)...")
    us_res = _run_suite(us_grids, distances_m=(200.0, 300.0, 400.0), query_dt_s=10.0, query_dx_m=30.0, seed=242)
    us_p = OUT_DIR / "report_age_us101.json"
    us_before = _load_before_fix(us_p)
    us_res["dataset"] = "NGSIM US-101 LA, Periods 1-3 (already inspected — second check)"
    us_res["grid"] = "1s_10m"
    us_res["fixed_jam_speed_kmh"] = FIXED_JAM_SPEED_KMH
    if us_before is not None:
        us_res["before_timing_fix"] = us_before
    us_p.write_text(json.dumps(us_res, indent=2) + "\n")
    for r in us_res["distances"]["200m"]:
        ms = r["stats"]["methods"]
        if ms:
            print(f"  US-101 200m age={int(r['age_s']):3d}s n={r['stats']['n_queries']:5d} oob={r['drops']['shift_out_of_bounds']:5d} | as_is={ms['as_is']['mae_kmh']:.2f} sh={ms['shifted']['mae_kmh']:.2f} usual={ms['usual']['mae_kmh']:.2f} own={ms['own_speed']['mae_kmh']:.2f}")
        else:
            print(f"  US-101 200m age={int(r['age_s']):3d}s n=    0 oob={r['drops']['shift_out_of_bounds']:5d} (all dropped by road length)")

    # 3. I-80 Emeryville Periods 1-3 (BLIND TEST — run ONCE!)
    print("[main] Building I-80 1s_10m grids (lanes 1-6, Periods 1-3) for SINGLE BLIND RUN...")
    i80_grids = build_ngsim_grids(I80_CSV, "i80", lanes=(1, 2, 3, 4, 5, 6), x_min_m=20.0, x_max_m=520.0, dt_s=1.0, dx_m=10.0)
    print("[main] Running I-80 BLIND report-age suite (200, 300, 400 m) — ONCE...")
    i80_res = _run_suite(i80_grids, distances_m=(200.0, 300.0, 400.0), query_dt_s=10.0, query_dx_m=30.0, seed=342)
    i80_p = OUT_DIR / "report_age_i80_blind.json"
    i80_before = _load_before_fix(i80_p)
    i80_res["dataset"] = "NGSIM I-80 Emeryville, Periods 1-3 (run blind once, then rerun after a timing fix)"
    i80_res["grid"] = "1s_10m"
    i80_res["fixed_jam_speed_kmh"] = FIXED_JAM_SPEED_KMH
    # Measure I-80 jam speed STRICTLY AFTER the blind run (never used to tune 20 km/h)
    print("[main] Measuring I-80 wave speed AFTER blind run...")
    i80_wave = _measure_ngsim_wave_speed(i80_grids)
    i80_res["wave_speed_post_blind"] = i80_wave
    if i80_before is not None:
        i80_res["before_timing_fix"] = i80_before
    i80_p.write_text(json.dumps(i80_res, indent=2) + "\n")
    print(f"[main] I-80 wave speed (post-blind): mean={i80_wave['mean_kmh']} median={i80_wave['median_kmh']} ({i80_wave['n_detected_neg']}/{i80_wave['n_total']} neg)")
    for r in i80_res["distances"]["200m"]:
        ms = r["stats"]["methods"]
        if ms:
            print(f"  I-80  200m age={int(r['age_s']):3d}s n={r['stats']['n_queries']:5d} oob={r['drops']['shift_out_of_bounds']:5d} | as_is={ms['as_is']['mae_kmh']:.2f} sh={ms['shifted']['mae_kmh']:.2f} usual={ms['usual']['mae_kmh']:.2f} own={ms['own_speed']['mae_kmh']:.2f}")
        else:
            print(f"  I-80  200m age={int(r['age_s']):3d}s n=    0 oob={r['drops']['shift_out_of_bounds']:5d} (all dropped by road length)")

    print(f"[main] Done in {time.time() - t0:.1f}s.")


if __name__ == "__main__":
    main()
