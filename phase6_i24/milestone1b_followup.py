"""Milestone 1B follow-up: a_max/b/shield ablations, combos, paired CIs, and 2-lane wave check.

Diagnosis only — does NOT retune drivers, controllers, or old results.
Saves to ``results/phase6_i24/milestone1b_followup.json``.
"""

from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
import json
import os
from pathlib import Path
import sys
from typing import Any

import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from bench_stats import paired_diff_ci95
from phase2_sim.highway_env import (
    CorridorConfig,
    apply_safety_shield,
    load_calibrated_driver_bank,
)
from phase5_trajectories.loader import DEFAULT_RAW, MAINLINE_LANES, PASSENGER_CAR_CLASS, load_raw
from phase5_trajectories.open_road_bottleneck_2lane import Bottleneck2LaneConfig, simulate_bottleneck_2lane
from phase5_trajectories.wave_validation import (
    DEFAULT_DT_S,
    DEFAULT_DX_M,
    SIM_DURATION_S,
    SIM_ROAD_LENGTH_M,
    SIM_SEEDS,
    SIM_WARMUP_S,
    summarize_ci,
)
from phase6_i24.recheck_us101 import _raw_uninterp_grid
from phase6_i24.wave_estimator import estimate_wave_speed_integer_lag

OUT_JSON = REPO_ROOT / "results" / "phase6_i24" / "milestone1b_followup.json"
PARTB_JSON = REPO_ROOT / "results" / "phase6_i24" / "partb_diagnosis.json"
MATCHED_WINDOW_M = 560.0

_BANK: np.ndarray | None = None
_CAR_LEN_MEAN: float = 4.503
_ALL_LENS: np.ndarray | None = None


def _init_worker(bank: np.ndarray, car_len_mean: float, all_lens: np.ndarray) -> None:
    global _BANK, _CAR_LEN_MEAN, _ALL_LENS
    _BANK = bank
    _CAR_LEN_MEAN = car_len_mean
    _ALL_LENS = all_lens


def _run_ring_diag(
    seed: int,
    bank_rows: np.ndarray,
    n_cars: int = 100,
    car_lengths: np.ndarray | float = 5.0,
    t_scale: float = 1.0,
    s0_scale: float = 1.0,
    a_scale: float = 1.0,
    b_scale: float = 1.0,
    s0_clip: tuple[float, float] | None = None,
    homogeneous: bool = False,
    shield_enabled: bool = True,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, dict[str, float]]:
    rng = np.random.default_rng(seed)
    n = n_cars
    lead = (np.arange(n) + 1) % n
    road_length_m = SIM_ROAD_LENGTH_M
    cfg = CorridorConfig(n_cars=n, road_length_m=road_length_m, duration_s=SIM_DURATION_S, warmup_s=SIM_WARMUP_S, seed=seed)
    dt = cfg.dt

    if homogeneous:
        med = np.median(bank_rows, axis=0)
        v0 = np.full(n, med[0], dtype=float)
        T = np.full(n, med[1] * t_scale, dtype=float)
        s0 = np.full(n, med[2] * s0_scale, dtype=float)
        a_max = np.full(n, med[3] * a_scale, dtype=float)
        b = np.full(n, med[4] * b_scale, dtype=float)
    else:
        idx = rng.integers(0, len(bank_rows), size=n)
        chosen = bank_rows[idx]
        v0 = chosen[:, 0].astype(float).copy()
        T = chosen[:, 1].astype(float).copy() * t_scale
        s0 = chosen[:, 2].astype(float).copy() * s0_scale
        a_max = chosen[:, 3].astype(float).copy() * a_scale
        b = chosen[:, 4].astype(float).copy() * b_scale

    if s0_clip is not None:
        s0 = np.clip(s0, s0_clip[0], s0_clip[1])

    if np.isscalar(car_lengths):
        L_arr = np.full(n, float(car_lengths), dtype=float)
    else:
        cl = np.asarray(car_lengths, dtype=float)
        L_arr = cl[rng.integers(0, len(cl), size=n)].copy()

    mean_gap = max(road_length_m / n - float(np.mean(L_arr)), 1.0)
    v_eq = float(np.clip((mean_gap - float(np.mean(s0))) / max(float(np.mean(T)), 0.2), 2.0, 28.0))
    x = np.linspace(0.0, road_length_m, n, endpoint=False)
    v = np.full(n, v_eq, dtype=float)
    v[0:3] = np.maximum(v[0:3] - cfg.perturb_drop_mps, 1.0)

    n_steps = int(round(SIM_DURATION_S / dt))
    a_min_phys, a_max_phys = cfg.a_emergency_min, cfg.a_max_phys
    t_list, x_list, v_list = [], [], []

    scored_car_steps = 0
    shield_overrides = 0
    collisions = 0
    min_gap = float("inf")

    for step in range(n_steps):
        t = step * dt
        gap = (x[lead] - x) % road_length_m - L_arr[lead]
        safe_gap = np.maximum(gap, 0.25)
        v_lead = v[lead]
        dv = v - v_lead
        s_star = s0 + np.maximum(0.0, v * T + v * dv / (2.0 * np.sqrt(a_max * b)))
        a_raw = a_max * (1.0 - (v / v0) ** 4.0 - (s_star / safe_gap) ** 2.0)
        a_raw = np.clip(a_raw, a_min_phys, a_max_phys)
        if cfg.human_noise_std > 0.0:
            a_raw = a_raw + rng.normal(0.0, cfg.human_noise_std, size=n)

        a_clipped = np.clip(a_raw, a_min_phys, a_max_phys)
        if shield_enabled:
            a = apply_safety_shield(a_raw, v, gap, v_lead, dt, a_min_phys, a_max_phys)
            ov_mask = a < (a_clipped - 1e-9)
        else:
            a = a_clipped
            ov_mask = np.zeros(n, dtype=bool)

        scored = t >= SIM_WARMUP_S
        if scored:
            scored_car_steps += n
            shield_overrides += int(np.sum(ov_mask))
            t_list.append(t)
            x_list.append(x.copy())
            v_list.append(v.copy())

        v_next = np.maximum(0.0, v + a * dt)
        x = (x + 0.5 * (v + v_next) * dt) % road_length_m
        v = v_next
        if scored:
            gap_after = (x[lead] - x) % road_length_m - L_arr[lead]
            mg = float(np.min(gap_after))
            if mg < min_gap:
                min_gap = mg
            collisions += int(np.sum(gap_after < 0.0))

    scored_min = (SIM_DURATION_S - SIM_WARMUP_S) / 60.0
    diag = {
        "shield_override_pct": 100.0 * shield_overrides / max(scored_car_steps, 1),
        "shield_overrides_per_car_min": shield_overrides / max(n * scored_min, 1e-9),
        "collisions": float(collisions),
        "min_gap_m": float(min_gap),
    }
    return np.asarray(t_list), np.asarray(x_list), np.asarray(v_list), diag


def _run_ablation_job(job: tuple[str, dict[str, Any], int]) -> dict[str, Any]:
    label, kw, seed = job
    assert _BANK is not None and _ALL_LENS is not None
    cl_mode = kw.get("car_length_mode", "fixed_5m")
    if cl_mode == "fixed_5m":
        cl: float | np.ndarray = 5.0
    elif cl_mode == "us101_car_mean":
        cl = _CAR_LEN_MEAN
    elif cl_mode == "us101_mixed_all":
        cl = _ALL_LENS
    else:
        raise ValueError(cl_mode)

    th, xh, vh, diag = _run_ring_diag(
        seed=seed,
        bank_rows=_BANK,
        n_cars=int(kw.get("n_cars", 100)),
        car_lengths=cl,
        t_scale=float(kw.get("t_scale", 1.0)),
        s0_scale=float(kw.get("s0_scale", 1.0)),
        a_scale=float(kw.get("a_scale", 1.0)),
        b_scale=float(kw.get("b_scale", 1.0)),
        s0_clip=kw.get("s0_clip", None),
        homogeneous=bool(kw.get("homogeneous", False)),
        shield_enabled=bool(kw.get("shield_enabled", True)),
    )
    n_cars = xh.shape[1]
    raw_g, obs = _raw_uninterp_grid(
        np.repeat(th, n_cars), xh.ravel(), vh.ravel(),
        DEFAULT_DT_S, DEFAULT_DX_M, SIM_WARMUP_S, SIM_DURATION_S, 0.0, SIM_ROAD_LENGTH_M,
    )
    ne = estimate_wave_speed_integer_lag(
        raw_g, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M,
        min_dist_m=100.0, max_dist_m=400.0,
        block_s=300.0, n_boot=25, seed=seed, observed_mask=obs,
    )
    ov = raw_g[obs] * 3.6
    p10, p90 = [float(z) for z in np.percentile(ov, [10, 90])]
    return {
        "label": label,
        "seed": int(seed),
        "wave_speed_kmh": float(ne.wave_speed_kmh),
        "speed_drop_kmh": float(p90 - p10),
        "jam_fraction": float(np.mean(ov < 20.0)),
        "mean_speed_kmh": float(np.mean(ov)),
        "wave_detected": bool(ne.wave_detected),
        **diag,
    }


def _run_2lane_audit_job(seed: int) -> dict[str, Any]:
    cfg2 = Bottleneck2LaneConfig(mainline_inflow_per_lane_veh_h=1650.0, ramp_inflow_veh_h=480.0)
    res = simulate_bottleneck_2lane(
        cfg2, seed, condition="human", penetration=0.0, controller="human", record_upstream_grid=True
    )
    assert res.upstream_samples is not None
    ts, xm, vm = res.upstream_samples
    out = {"seed": int(seed), "peak_upstream_drop_kmh": float(res.metrics["peak_upstream_drop_kmh"])}
    for win, x0, x1, dmin, dmax in [
        ("full_3km", 0.0, cfg2.merge_x_m, 300.0, 1200.0),
        ("match_560m", cfg2.merge_x_m - MATCHED_WINDOW_M, cfg2.merge_x_m, 100.0, 400.0),
    ]:
        g, obs = _raw_uninterp_grid(ts, xm, vm, DEFAULT_DT_S, DEFAULT_DX_M, cfg2.warmup_s, cfg2.total_s, x0, x1)
        ne = estimate_wave_speed_integer_lag(
            g, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M,
            min_dist_m=dmin, max_dist_m=dmax,
            block_s=120.0, n_boot=30, seed=seed, observed_mask=obs,
        )
        ov = g[obs] * 3.6
        p10, p90 = [float(z) for z in np.percentile(ov, [10, 90])] if ov.size else (float("nan"), float("nan"))
        out[win] = {
            "wave_detected": bool(ne.wave_detected),
            "backward_wave_detected": bool(ne.wave_detected and np.isfinite(ne.wave_speed_kmh) and ne.wave_speed_kmh < 0.0),
            "backward_wave_r2_gt_05": bool(ne.wave_detected and np.isfinite(ne.wave_speed_kmh) and ne.wave_speed_kmh < 0.0 and ne.fit_r2 >= 0.5),
            "wave_speed_kmh": float(ne.wave_speed_kmh) if np.isfinite(ne.wave_speed_kmh) else None,
            "r": float(ne.mean_corr_peak) if np.isfinite(ne.mean_corr_peak) else None,
            "r2": float(ne.fit_r2) if np.isfinite(ne.fit_r2) else None,
            "speed_drop_kmh": float(p90 - p10),
            "jam_fraction_pct": float(100.0 * np.mean(ov < 20.0)) if ov.size else None,
            "mean_speed_kmh": float(np.mean(ov)) if ov.size else None,
            "coverage_pct": float(100.0 * obs.mean()),
        }
    return out


def main() -> int:
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    bank = load_calibrated_driver_bank()
    df_raw, _ = load_raw(DEFAULT_RAW)
    car_lens = df_raw[df_raw["v_class"] == PASSENGER_CAR_CLASS].drop_duplicates(["period", "vehicle_id"])["length_m"].to_numpy(dtype=float)
    all_lens = df_raw[df_raw["lane_id"].isin(MAINLINE_LANES)].drop_duplicates(["period", "vehicle_id"])["length_m"].to_numpy(dtype=float)
    car_len_mean = float(np.mean(car_lens))

    # Full paired suite: baseline + original 15 B3 specs + a_max/b/shield + combos
    specs: list[tuple[str, dict[str, Any]]] = [
        ("baseline", {}),
        # Original 15 B3 specs (rerun for exact paired differences)
        ("car_length_us101_car_mean", {"car_length_mode": "us101_car_mean"}),
        ("car_length_us101_mixed_all", {"car_length_mode": "us101_mixed_all"}),
        ("density_40", {"n_cars": 80}),
        ("density_46", {"n_cars": 92}),
        ("density_55", {"n_cars": 110}),
        ("density_60", {"n_cars": 120}),
        ("homogeneous_median_driver", {"homogeneous": True}),
        ("T_minus_20pct", {"t_scale": 0.8}),
        ("T_minus_10pct", {"t_scale": 0.9}),
        ("T_plus_10pct", {"t_scale": 1.1}),
        ("T_plus_20pct", {"t_scale": 1.2}),
        ("s0_minus_20pct", {"s0_scale": 0.8}),
        ("s0_minus_10pct", {"s0_scale": 0.9}),
        ("s0_plus_10pct", {"s0_scale": 1.1}),
        ("s0_plus_20pct", {"s0_scale": 1.2}),
        # Item 1: a_max +/-10/20/40%, b +/-20/40%, shield OFF
        ("a_max_minus_40pct", {"a_scale": 0.6}),
        ("a_max_minus_20pct", {"a_scale": 0.8}),
        ("a_max_minus_10pct", {"a_scale": 0.9}),
        ("a_max_plus_10pct", {"a_scale": 1.1}),
        ("a_max_plus_20pct", {"a_scale": 1.2}),
        ("a_max_plus_40pct", {"a_scale": 1.4}),
        ("b_minus_40pct", {"b_scale": 0.6}),
        ("b_minus_20pct", {"b_scale": 0.8}),
        ("b_plus_20pct", {"b_scale": 1.2}),
        ("b_plus_40pct", {"b_scale": 1.4}),
        ("shield_off", {"shield_enabled": False}),
        # Item 4: Combinations
        ("combo_homo_carL", {"homogeneous": True, "car_length_mode": "us101_car_mean"}),
        ("combo_s0_clip_1_4", {"s0_clip": (1.0, 4.0)}),
        ("combo_homo_carL_s0_1_4", {"homogeneous": True, "car_length_mode": "us101_car_mean", "s0_clip": (1.0, 4.0)}),
        ("combo_hetero_carL_s0_1_4", {"car_length_mode": "us101_car_mean", "s0_clip": (1.0, 4.0)}),
    ]

    n_workers = min(8, max(1, (os.cpu_count() or 2) - 1))
    all_recs: dict[str, list[dict[str, Any]]] = {}
    with ProcessPoolExecutor(max_workers=n_workers, initializer=_init_worker, initargs=(bank, car_len_mean, all_lens)) as pool:
        for label, kw in specs:
            print(f"[followup] {label} (30 paired seeds)...", flush=True)
            recs = list(pool.map(_run_ablation_job, [(label, kw, int(s)) for s in SIM_SEEDS]))
            all_recs[label] = recs
            ws = summarize_ci(r["wave_speed_kmh"] for r in recs)
            dr = summarize_ci(r["speed_drop_kmh"] for r in recs)
            cols = int(sum(r["collisions"] for r in recs))
            ovp = float(np.mean([r["shield_override_pct"] for r in recs]))
            print(f"  c={ws['mean']} +/- {ws['ci95_half']} | drop={dr['mean']} | ov={ovp:.2f}% | cols={cols}", flush=True)

        print("[followup] Auditing 2-lane headline scenario (all-human, 30 seeds)...", flush=True)
        twolane_recs = list(pool.map(_run_2lane_audit_job, [int(s) for s in SIM_SEEDS]))

    base_c = {r["seed"]: r["wave_speed_kmh"] for r in all_recs["baseline"] if np.isfinite(r["wave_speed_kmh"])}
    base_d = {r["seed"]: r["speed_drop_kmh"] for r in all_recs["baseline"] if np.isfinite(r["speed_drop_kmh"])}
    base_j = {r["seed"]: r["jam_fraction"] * 100.0 for r in all_recs["baseline"] if np.isfinite(r["jam_fraction"])}

    paired_table: dict[str, Any] = {}
    for label, kw in specs:
        recs = all_recs[label]
        c_map = {r["seed"]: r["wave_speed_kmh"] for r in recs if np.isfinite(r["wave_speed_kmh"])}
        d_map = {r["seed"]: r["speed_drop_kmh"] for r in recs if np.isfinite(r["speed_drop_kmh"])}
        j_map = {r["seed"]: r["jam_fraction"] * 100.0 for r in recs if np.isfinite(r["jam_fraction"])}
        pd_c = paired_diff_ci95(c_map, base_c) if label != "baseline" else {"n_pairs": len(c_map), "mean_diff": 0.0, "ci95_half": 0.0, "ci95_low": 0.0, "ci95_high": 0.0, "ci_excludes_zero": False}
        pd_d = paired_diff_ci95(d_map, base_d) if label != "baseline" else {"n_pairs": len(d_map), "mean_diff": 0.0, "ci95_half": 0.0, "ci95_low": 0.0, "ci95_high": 0.0, "ci_excludes_zero": False}
        pd_j = paired_diff_ci95(j_map, base_j) if label != "baseline" else {"n_pairs": len(j_map), "mean_diff": 0.0, "ci95_half": 0.0, "ci95_low": 0.0, "ci95_high": 0.0, "ci_excludes_zero": False}
        paired_table[label] = {
            "wave_speed_kmh": summarize_ci(r["wave_speed_kmh"] for r in recs),
            "paired_diff_c_kmh": {k: (round(v, 3) if isinstance(v, float) else v) for k, v in pd_c.items()},
            "effect_label_c": "baseline" if label == "baseline" else ("clear effect" if pd_c["ci_excludes_zero"] else "no clear effect"),
            "speed_drop_kmh": summarize_ci(r["speed_drop_kmh"] for r in recs),
            "paired_diff_drop_kmh": {k: (round(v, 3) if isinstance(v, float) else v) for k, v in pd_d.items()},
            "jam_fraction_pct": summarize_ci(r["jam_fraction"] * 100.0 for r in recs),
            "paired_diff_jam_pct": {k: (round(v, 3) if isinstance(v, float) else v) for k, v in pd_j.items()},
            "shield_override_pct": round(float(np.mean([r["shield_override_pct"] for r in recs])), 3),
            "shield_overrides_per_car_min": round(float(np.mean([r["shield_overrides_per_car_min"] for r in recs])), 3),
            "total_collisions": int(sum(r["collisions"] for r in recs)),
            "seeds_with_collision": int(sum(1 for r in recs if r["collisions"] > 0)),
            "min_gap_m": round(float(min(r["min_gap_m"] for r in recs)), 3),
        }

    # Summarize 2-lane headline wave audit
    tl_summary = {}
    for win in ("full_3km", "match_560m"):
        tl_summary[win] = {
            "n_seeds": len(twolane_recs),
            "backward_wave_detected_count": int(sum(1 for r in twolane_recs if r[win]["backward_wave_detected"])),
            "backward_wave_detected_pct": round(100.0 * sum(1 for r in twolane_recs if r[win]["backward_wave_detected"]) / len(twolane_recs), 1),
            "backward_wave_r2_gt_05_count": int(sum(1 for r in twolane_recs if r[win]["backward_wave_r2_gt_05"])),
            "backward_wave_r2_gt_05_pct": round(100.0 * sum(1 for r in twolane_recs if r[win]["backward_wave_r2_gt_05"]) / len(twolane_recs), 1),
            "speed_drop_kmh": summarize_ci(r[win]["speed_drop_kmh"] for r in twolane_recs),
            "jam_fraction_pct": summarize_ci(r[win]["jam_fraction_pct"] for r in twolane_recs),
            "mean_speed_kmh": summarize_ci(r[win]["mean_speed_kmh"] for r in twolane_recs),
            "wave_speed_kmh_all": summarize_ci(r[win]["wave_speed_kmh"] for r in twolane_recs if r[win]["wave_speed_kmh"] is not None),
        }
    tl_summary["zone_peak_upstream_drop_kmh"] = summarize_ci(r["peak_upstream_drop_kmh"] for r in twolane_recs)

    payload = {
        "us101_car_len_mean_m": round(car_len_mean, 3),
        "ablations_paired": paired_table,
        "twolane_headline_wave_audit": {
            "summary": tl_summary,
            "records": twolane_recs,
        },
    }
    OUT_JSON.write_text(json.dumps(payload, indent=2) + "\n")
    print(f"[followup] Wrote {OUT_JSON}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
