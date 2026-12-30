"""Single-lane open-section replay for fair US-101 wave validation (Phase 6, Milestone 3).

Replays one lane of the real US-101 section (``x in [40, 600] m``) at a time:
- Real cars enter at the upstream boundary (``x = 40 m``) at their real times,
  speeds, and lengths.
- Mid-section lane-change entries are inserted **only** when safe (front and
  rear bumper clearance >= ``min_insert_gap_m`` plus ballistic stopping margin
  at 4.0 m/s^2); unsafe entries are skipped and counted. Mid-section exits
  remove the matching simulated car if still inside the section.
- At the downstream exit (``x in [565, 600] m``), any car with no simulated
  leader ahead tracks the real recorded downstream exit speed ``v_down(t)`` so
  real jams enter from downstream and propagate backward through **our** IDM
  drivers over the interior ``[40, 565] m``.
- Cars use their **real individual lengths** (never fixed 5.0 m).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np
import pandas as pd

from phase2_sim.highway_env import apply_safety_shield
from phase5_trajectories.loader import DT_S
from phase5_trajectories.wave_validation import DEFAULT_DT_S, DEFAULT_DX_M, US101_X_MAX_M, US101_X_MIN_M
from phase6_i24.recheck_us101 import _raw_uninterp_grid
from phase6_i24.wave_estimator import estimate_wave_speed_integer_lag

DEFAULT_MIN_INSERT_GAP_M = 1.5
DOWNSTREAM_BC_LEN_M = 35.0  # exit speed-tracking zone: [x_max - 35, x_max]
UPSTREAM_ENTRY_BAND_M = 50.0  # first seen below x_min + 50 m -> upstream entry


@dataclass
class SectionData:
    """Pre-extracted boundary inputs for one (period, lane) section replay."""

    period: int
    lane: int
    t_min: float
    t_max: float
    x_min: float
    x_max: float
    dt_s: float
    n_steps: int
    v_down_mps: np.ndarray            # shape (n_steps,)
    entry_events: dict[int, list[tuple[int, float, float, float, bool]]]  # step -> [(vid, x, v, len, is_mid)]
    exit_events: dict[int, list[int]]  # step -> [vid] for mid-section lane-change exits
    real_grid_mps: np.ndarray         # uninterpolated 1s x 10m grid
    real_obs_mask: np.ndarray
    stats: dict[str, int]


def prepare_section_data(
    df_lane: pd.DataFrame,
    period: int,
    lane: int,
    t_min: float,
    t_max: float,
    x_min: float = US101_X_MIN_M,
    x_max: float = US101_X_MAX_M,
    dt_s: float = DT_S,
) -> SectionData:
    """Extract upstream entries, mid-section LC events, and downstream exit speed."""
    sub = df_lane[
        (df_lane["t_s"] >= t_min)
        & (df_lane["t_s"] <= t_max)
        & (df_lane["y_smooth_m"] >= x_min)
        & (df_lane["y_smooth_m"] <= x_max)
    ].copy()
    sub = sub.sort_values(["vehicle_id", "t_s"])
    n_steps = int(round((t_max - t_min) / dt_s))

    # Downstream exit speed series v_down(t) from vehicles in [x_max - 30, x_max]
    ds = sub[sub["y_smooth_m"] >= x_max - 30.0]
    step_idx = np.clip(np.round((ds["t_s"].to_numpy() - t_min) / dt_s).astype(int), 0, n_steps - 1)
    v_arr = ds["v_smooth_mps"].to_numpy(dtype=float)
    good_v = np.isfinite(v_arr)
    v_sums = np.bincount(step_idx[good_v], weights=v_arr[good_v], minlength=n_steps)
    v_cnts = np.bincount(step_idx[good_v], minlength=n_steps)
    v_down = np.full(n_steps, np.nan, dtype=float)
    has = v_cnts > 0
    v_down[has] = v_sums[has] / v_cnts[has]
    if np.any(has):
        ti = np.arange(n_steps)
        v_down = np.interp(ti, ti[has], v_down[has])
    else:
        v_down[:] = 10.0

    entry_events: dict[int, list[tuple[int, float, float, float, bool]]] = {}
    exit_events: dict[int, list[int]] = {}
    n_up_in = 0
    n_mid_in = 0
    n_mid_out = 0
    n_end_out = 0

    for vid, grp in sub.groupby("vehicle_id", sort=False):
        r0 = grp.iloc[0]
        r1 = grp.iloc[-1]
        t0 = float(r0["t_s"])
        t1 = float(r1["t_s"])
        x0 = float(r0["y_smooth_m"])
        x1 = float(r1["y_smooth_m"])
        v0 = float(r0["v_smooth_mps"]) if np.isfinite(r0["v_smooth_mps"]) else float(v_down[0])
        v0 = max(0.0, v0)
        length_m = float(r0["length_m"]) if ("length_m" in grp.columns and np.isfinite(r0["length_m"])) else 4.503
        s0 = int(np.clip(round((t0 - t_min) / dt_s), 0, n_steps - 1))
        is_mid_in = x0 >= (x_min + UPSTREAM_ENTRY_BAND_M)
        entry_events.setdefault(s0, []).append((int(vid), x0, v0, length_m, is_mid_in))
        if is_mid_in:
            n_mid_in += 1
        else:
            n_up_in += 1

        # Vehicle disappeared before reaching downstream exit band (and before end of recording)
        if (x1 < x_max - 30.0) and (t1 < t_max - 2.0):
            s1 = int(np.clip(round((t1 - t_min) / dt_s), 0, n_steps - 1))
            if s1 > s0:
                exit_events.setdefault(s1, []).append(int(vid))
                n_mid_out += 1
        else:
            n_end_out += 1

    real_g, real_obs = _raw_uninterp_grid(
        sub["t_s"].to_numpy(), sub["y_smooth_m"].to_numpy(), sub["v_smooth_mps"].to_numpy(),
        DEFAULT_DT_S, DEFAULT_DX_M, t_min, t_max, x_min, x_max,
    )
    return SectionData(
        period=int(period),
        lane=int(lane),
        t_min=float(t_min),
        t_max=float(t_max),
        x_min=float(x_min),
        x_max=float(x_max),
        dt_s=float(dt_s),
        n_steps=n_steps,
        v_down_mps=v_down,
        entry_events=entry_events,
        exit_events=exit_events,
        real_grid_mps=real_g,
        real_obs_mask=real_obs,
        stats={
            "upstream_entries": n_up_in,
            "mid_section_entries": n_mid_in,
            "mid_section_exits": n_mid_out,
            "downstream_exits": n_end_out,
        },
    )


def simulate_section_replay(
    sec: SectionData,
    driver_bank: np.ndarray,
    seed: int = 42,
    use_real_lengths: bool = True,
    fixed_length_m: float = 5.0,
    noise_std_mps2: float = 0.08,
    min_insert_gap_m: float = DEFAULT_MIN_INSERT_GAP_M,
    a_min_phys: float = -6.0,
    a_max_phys: float = 2.5,
    shield_enabled: bool = True,
    record_stride: int = 1,
) -> dict[str, Any]:
    """Run one stochastic replay of ``sec`` using drivers sampled from ``driver_bank``.

    ``driver_bank`` has shape ``(M, 5)`` with columns ``[v0, T, s0, a_max, b]``.
    """
    rng = np.random.default_rng(seed)
    n_bank = len(driver_bank)
    dt = sec.dt_s

    x = np.empty(0, dtype=float)
    v = np.empty(0, dtype=float)
    L = np.empty(0, dtype=float)
    vid = np.empty(0, dtype=np.int64)
    v0 = np.empty(0, dtype=float)
    T = np.empty(0, dtype=float)
    s0 = np.empty(0, dtype=float)
    a_max = np.empty(0, dtype=float)
    b = np.empty(0, dtype=float)

    up_in_ok = 0
    up_in_skip = 0
    mid_in_ok = 0
    mid_in_skip = 0
    mid_out_ok = 0
    collisions = 0
    overrides = 0
    car_steps = 0
    min_gap = float("inf")

    rec_t: list[np.ndarray] = []
    rec_x: list[np.ndarray] = []
    rec_v: list[np.ndarray] = []

    def _safe_to_insert(x_new: float, v_new: float, len_new: float) -> bool:
        if len(x) == 0:
            return True
        # Require positive physical clearance plus ballistic stopping margin (4.0 m/s^2)
        # so neither the inserted car nor its new follower spawns in an unavoidable crash.
        ahead = x >= x_new
        if np.any(ahead):
            j = int(np.flatnonzero(ahead)[int(np.argmin(x[ahead]))])
            g_f = x[j] - L[j] - x_new
            dv_f = max(v_new - float(v[j]), 0.0)
            req_f = min_insert_gap_m + (dv_f * dv_f) / (2.0 * 4.0) + 0.35 * dv_f
            if g_f < req_f:
                return False
        behind = x < x_new
        if np.any(behind):
            j = int(np.flatnonzero(behind)[int(np.argmax(x[behind]))])
            g_r = x_new - len_new - x[j]
            dv_r = max(float(v[j]) - v_new, 0.0)
            req_r = min_insert_gap_m + (dv_r * dv_r) / (2.0 * 4.0) + 0.35 * dv_r
            if g_r < req_r:
                return False
        return True

    for step in range(sec.n_steps):
        # 1. Remove scheduled mid-section lane-change exits
        if step in sec.exit_events and len(vid) > 0:
            drop_set = set(sec.exit_events[step])
            drop_mask = np.array([int(id_i) in drop_set for id_i in vid], dtype=bool)
            if np.any(drop_mask):
                mid_out_ok += int(np.sum(drop_mask))
                keep = ~drop_mask
                x, v, L, vid = x[keep], v[keep], L[keep], vid[keep]
                v0, T, s0, a_max, b = v0[keep], T[keep], s0[keep], a_max[keep], b[keep]

        # 2. Insert scheduled upstream & mid-section entries (never force a crash)
        if step in sec.entry_events:
            for ev_vid, ev_x, ev_v, ev_len, is_mid in sec.entry_events[step]:
                car_l = float(ev_len) if use_real_lengths else float(fixed_length_m)
                if _safe_to_insert(ev_x, ev_v, car_l):
                    row = driver_bank[int(rng.integers(0, n_bank))]
                    x = np.append(x, ev_x)
                    v = np.append(v, ev_v)
                    L = np.append(L, car_l)
                    vid = np.append(vid, ev_vid)
                    v0 = np.append(v0, float(row[0]))
                    T = np.append(T, float(row[1]))
                    s0 = np.append(s0, float(row[2]))
                    a_max = np.append(a_max, float(row[3]))
                    b = np.append(b, float(row[4]))
                    if is_mid:
                        mid_in_ok += 1
                    else:
                        up_in_ok += 1
                else:
                    if is_mid:
                        mid_in_skip += 1
                    else:
                        up_in_skip += 1

        n = len(x)
        if n == 0:
            continue

        # Sort ascending by position
        order = np.argsort(x)
        x, v, L, vid = x[order], v[order], L[order], vid[order]
        v0, T, s0, a_max, b = v0[order], T[order], s0[order], a_max[order], b[order]

        # Compute gaps to leader (frontmost car uses downstream speed boundary)
        gap = np.full(n, 1e6, dtype=float)
        v_lead = v0.copy()
        if n > 1:
            gap[:-1] = x[1:] - L[1:] - x[:-1]
            v_lead[:-1] = v[1:]

        safe_gap = np.maximum(gap, 0.25)
        dv = v - v_lead
        s_star = s0 + np.maximum(0.0, v * T + v * dv / (2.0 * np.sqrt(a_max * b)))
        a_raw = a_max * (1.0 - (v / v0) ** 4.0 - (s_star / safe_gap) ** 2.0)

        # Frontmost car tracks real downstream exit speed once inside exit band
        v_dn = float(sec.v_down_mps[step])
        if x[-1] >= sec.x_max - DOWNSTREAM_BC_LEN_M:
            a_raw[-1] = float(np.clip((v_dn - v[-1]) / 0.8, a_min_phys, a_max_phys))
        else:
            # Approaching downstream exit: gentle virtual jam far enough ahead only if slow
            gap_bc = max(sec.x_max - x[-1], 0.5)
            dv_bc = v[-1] - v_dn
            if dv_bc > 0.0:
                s_star_bc = s0[-1] + max(0.0, v[-1] * T[-1] + v[-1] * dv_bc / (2.0 * np.sqrt(a_max[-1] * b[-1])))
                a_raw[-1] = a_max[-1] * (1.0 - (v[-1] / v0[-1]) ** 4.0 - (s_star_bc / max(gap_bc, 0.25)) ** 2.0)

        if noise_std_mps2 > 0.0:
            a_raw = a_raw + rng.normal(0.0, noise_std_mps2, size=n)
        a_clip = np.clip(a_raw, a_min_phys, a_max_phys)
        if shield_enabled:
            a = apply_safety_shield(a_raw, v, gap, v_lead, dt, a_min_phys, a_max_phys)
            overrides += int(np.sum(a < (a_clip - 1e-9)))
        else:
            a = a_clip
        car_steps += n

        if step % record_stride == 0:
            t_cur = sec.t_min + step * dt
            rec_t.append(np.full(n, t_cur, dtype=np.float32))
            rec_x.append(x.astype(np.float32))
            rec_v.append(v.astype(np.float32))

        v_next = np.maximum(0.0, v + a * dt)
        x_next = x + 0.5 * (v + v_next) * dt

        if n > 1:
            g_after = x_next[1:] - L[1:] - x_next[:-1]
            mg = float(np.min(g_after))
            if mg < min_gap:
                min_gap = mg
            collisions += int(np.sum(g_after < 0.0))

        # Remove cars past downstream exit
        keep = x_next <= sec.x_max
        x, v, L, vid = x_next[keep], v_next[keep], L[keep], vid[keep]
        v0, T, s0, a_max, b = v0[keep], T[keep], s0[keep], a_max[keep], b[keep]

    if rec_t:
        ts = np.concatenate(rec_t)
        xs = np.concatenate(rec_x)
        vs = np.concatenate(rec_v)
        sim_g, sim_obs = _raw_uninterp_grid(
            ts, xs, vs, DEFAULT_DT_S, DEFAULT_DX_M, sec.t_min, sec.t_max, sec.x_min, sec.x_max
        )
    else:
        sim_g = np.full_like(sec.real_grid_mps, np.nan)
        sim_obs = np.zeros_like(sec.real_obs_mask)

    ne = estimate_wave_speed_integer_lag(
        sim_g, dt_s=DEFAULT_DT_S, dx_m=DEFAULT_DX_M,
        min_dist_m=100.0, max_dist_m=400.0,
        block_s=150.0, n_boot=20, seed=seed, observed_mask=sim_obs,
    )
    ov = sim_g[sim_obs] * 3.6
    if ov.size > 0:
        p10, p90 = [float(z) for z in np.percentile(ov, [10, 90])]
        drop_kmh = p90 - p10
        mean_v_kmh = float(np.mean(ov))
        jam_pct = float(100.0 * np.mean(ov < 20.0))
    else:
        drop_kmh = mean_v_kmh = jam_pct = float("nan")

    return {
        "period": sec.period,
        "lane": sec.lane,
        "seed": int(seed),
        "wave_detected": bool(ne.wave_detected),
        "wave_speed_kmh": float(ne.wave_speed_kmh),
        "raw_wave_speed_kmh": float(ne.raw_wave_speed_kmh),
        "r": float(ne.mean_corr_peak),
        "r2": float(ne.fit_r2),
        "speed_drop_kmh": drop_kmh,
        "mean_speed_kmh": mean_v_kmh,
        "jam_fraction_pct": jam_pct,
        "coverage_pct": float(100.0 * sim_obs.mean()),
        "collisions": int(collisions),
        "min_gap_m": float(min_gap) if np.isfinite(min_gap) else None,
        "shield_override_pct": float(100.0 * overrides / max(car_steps, 1)),
        "upstream_in_inserted": up_in_ok,
        "upstream_in_skipped": up_in_skip,
        "mid_in_inserted": mid_in_ok,
        "mid_in_skipped": mid_in_skip,
        "mid_out_removed": mid_out_ok,
        "sim_grid_mps": sim_g,
        "sim_obs_mask": sim_obs,
    }
