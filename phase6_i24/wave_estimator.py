"""Unbiased integer-lag wave-speed estimator (no spatial interpolation).

Addresses two failure modes found in ``phase5_trajectories.wave_validation.measure_waves``:
1. Subtracting a single global mean leaves stationary bottlenecks/slow zones in
   the anomaly field, pulling cross-correlation peaks toward 0 km/h.
2. Linear interpolation in space smooths cell noise differently at integer vs
   half-integer bin shifts, biasing the peak toward grid-aligned speeds.

Algorithm
---------
1. Subtract each spatial cell's own time average ``mu[x] = nanmean_t(v(t, x))``.
2. Choose a set of whole-cell spatial separations ``d_i = k_i * dx_m`` spanning
   ``[min_dist_m, max_dist_m]``. Never interpolate in space.
3. For each separation ``k_i``, compute the exact Pearson correlation
   ``r(k_i, tau)`` across signed integer time lags ``tau = ls * dt_s`` (both
   positive and negative), using **only** cell pairs observed at both
   ``(t, x)`` and ``(t + tau, x + d_i)``.
   Sign convention: a wave passing ``x`` at ``t`` reaches ``x + d`` at
   ``t + tau`` with ``tau = d / c``, so a backward (upstream) wave ``c < 0``
   yields ``tau < 0`` for ``d > 0``.
4. Refine each peak lag continuously in **time** via 3-point parabolic
   interpolation around the best integer lag, then fit ``tau_i = (1/c) * d_i``
   through the origin using weighted least squares (weights = ``max(0, r_i)^2``,
   retaining pairs with ``r_i >= min_corr``).
5. Estimate uncertainty by block bootstrapping across contiguous time blocks
   (resampling precomputed per-block exact sufficient statistics).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Any

import numpy as np


@dataclass(frozen=True)
class IntegerLagWaveResult:
    """Output of ``estimate_wave_speed_integer_lag``."""

    wave_detected: bool
    wave_speed_kmh: float          # negative = upstream; NaN if not detected
    raw_wave_speed_kmh: float      # fitted speed even if weak
    ci95_low_kmh: float            # block-bootstrap 2.5th percentile
    ci95_high_kmh: float           # block-bootstrap 97.5th percentile
    ci95_half_kmh: float           # 0.5 * (ci95_high - ci95_low)
    boot_std_kmh: float
    boot_valid_n: int
    n_blocks: int
    block_s: float
    mean_corr_peak: float          # mean Pearson r across fitted distances
    fit_r2: float                  # through-origin R^2 of tau vs d
    n_distances_used: int
    n_distances_total: int
    distances_m: tuple[float, ...]
    peak_lags_s: tuple[float, ...]
    peak_corrs: tuple[float, ...]
    grid_coverage: float


def _next_pow2(n: int) -> int:
    return 1 << (n - 1).bit_length()


def _select_cell_separations(
    nx: int,
    dx_m: float,
    min_dist_m: float,
    max_dist_m: float,
    max_n_distances: int = 16,
) -> list[int]:
    k_lo = max(1, int(np.ceil(min_dist_m / dx_m)))
    k_hi = min(nx - 2, int(np.floor(max_dist_m / dx_m)))
    if k_hi < k_lo:
        return []
    all_k = list(range(k_lo, k_hi + 1))
    if len(all_k) <= max_n_distances:
        return all_k
    idx = np.unique(np.round(np.linspace(0, len(all_k) - 1, max_n_distances)).astype(int))
    return [all_k[i] for i in idx]


def _block_masked_stats_for_k(
    z_all: np.ndarray,
    m_all: np.ndarray,
    s0: int,
    s1: int,
    k: int,
    max_lag_idx: int,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Exact summed sufficient statistics over ``x`` for origins ``t in [s0, s1)``.

    Uses full-series context for ``y[t + ls]`` (never truncated at block
    boundaries!) so summing over all blocks equals the exact full-window masked
    cross-correlation even when ``|tau| > block_len``.

    For lag ``ls`` in ``[-max_lag_idx, ..., +max_lag_idx]``:
      x = z_all[t, j]        (upstream cell, t in [s0, s1))
      y = z_all[t + ls, j+k] (downstream cell, 0 <= t + ls < nt)
    so a backward wave (``c < 0``) peaks at ``ls < 0``.
    """
    nt = z_all.shape[0]
    b_len = s1 - s0
    L = max_lag_idx

    # Pad y context to [s0 - L, s1 + L) with zeros outside [0, nt).
    ctx_len = b_len + 2 * L
    y_lo = max(0, s0 - L)
    y_hi = min(nt, s1 + L)
    dst_lo = y_lo - (s0 - L)
    dst_hi = dst_lo + (y_hi - y_lo)

    nx_k = z_all.shape[1] - k
    x_z = z_all[s0:s1, :-k]
    x_m = m_all[s0:s1, :-k]

    y_z = np.zeros((ctx_len, nx_k), dtype=np.float64)
    y_m = np.zeros((ctx_len, nx_k), dtype=np.float64)
    y_z[dst_lo:dst_hi] = z_all[y_lo:y_hi, k:]
    y_m[dst_lo:dst_hi] = m_all[y_lo:y_hi, k:]

    # Place x[0..b_len) at offset 0 and y[t + ls] at offset L + ls:
    # irfft(conj(FFT(x)) * FFT(y))[L + ls] = sum_{t=0}^{b_len-1} x[t] * y[t + ls]
    nfft = _next_pow2(ctx_len + b_len)
    fx_z = np.fft.rfft(x_z, n=nfft, axis=0)
    fy_z = np.fft.rfft(y_z, n=nfft, axis=0)
    fx_m = np.fft.rfft(x_m, n=nfft, axis=0)
    fy_m = np.fft.rfft(y_m, n=nfft, axis=0)
    fx_z2 = np.fft.rfft(x_z * x_z, n=nfft, axis=0)
    fy_z2 = np.fft.rfft(y_z * y_z, n=nfft, axis=0)

    # Index mapping for signed lags [-L .. +L]
    fft_idx = np.arange(0, 2 * L + 1)

    def _xcorr_sum(fa: np.ndarray, fb: np.ndarray) -> np.ndarray:
        spec = np.sum(np.conj(fa) * fb, axis=1)
        return np.fft.irfft(spec, n=nfft)[fft_idx]

    s_n = _xcorr_sum(fx_m, fy_m)
    s_xy = _xcorr_sum(fx_z, fy_z)
    s_x = _xcorr_sum(fx_z, fy_m)
    s_y = _xcorr_sum(fx_m, fy_z)
    s_xx = _xcorr_sum(fx_z2, fy_m)
    s_yy = _xcorr_sum(fx_m, fy_z2)
    return s_n, s_x, s_y, s_xx, s_yy, s_xy


def _corr_from_stats(
    s_n: np.ndarray,
    s_x: np.ndarray,
    s_y: np.ndarray,
    s_xx: np.ndarray,
    s_yy: np.ndarray,
    s_xy: np.ndarray,
    min_pairs: int = 20,
) -> np.ndarray:
    valid = s_n >= float(min_pairs)
    out = np.full(s_n.shape, np.nan, dtype=np.float64)
    if not np.any(valid):
        return out
    n = s_n[valid]
    num = s_xy[valid] - (s_x[valid] * s_y[valid]) / n
    vx = s_xx[valid] - (s_x[valid] * s_x[valid]) / n
    vy = s_yy[valid] - (s_y[valid] * s_y[valid]) / n
    denom = np.sqrt(np.maximum(vx, 0.0) * np.maximum(vy, 0.0))
    ok = denom > 1e-12
    vals = np.full(n.shape, np.nan, dtype=np.float64)
    vals[ok] = num[ok] / denom[ok]
    out[valid] = np.clip(vals, -1.0, 1.0)
    return out


def _peak_lag_from_corr(
    r: np.ndarray,
    lags: np.ndarray,
    dt_s: float,
    max_lag_for_d: int,
    min_lag_for_d: int = 1,
    tie_rel_tol: float = 0.02,
    valley_drop: float = 0.15,
) -> tuple[float, float]:
    """Find best signed lag (with 3-point parabolic refinement in time only).

    For periodic waves, a twin cycle at ``tau +/- T`` can tie the true lag
    ``tau``. We first partition indices with ``r >= global_max - valley_drop``
    into distinct peak lobes (so noisy bumps on the shoulder of a single peak
    stay in the SAME lobe), then use ``tie_rel_tol`` ONLY to choose which lobe
    (nearest to zero lag among lobes whose true peak is within ``tie_rel_tol``
    of ``global_max``), and finally refine around the **true highest point**
    inside that chosen lobe. Positive and negative lags are treated identically.
    """
    mask = (np.abs(lags) <= max_lag_for_d) & (np.abs(lags) >= min_lag_for_d) & np.isfinite(r)
    if not np.any(mask):
        return float("nan"), float("nan")
    cand_idx = np.flatnonzero(mask)
    global_max = float(np.max(r[cand_idx]))
    if global_max <= 0.0:
        best_pos = int(cand_idx[int(np.argmax(r[cand_idx]))])
    else:
        # Group high-correlation samples into distinct wave-cycle lobes separated
        # by valleys dropping below (global_max - valley_drop).
        lobe_thresh = max(0.0, global_max - valley_drop)
        in_lobe = cand_idx[r[cand_idx] >= lobe_thresh]
        lobes: list[tuple[int, float]] = []  # (true_max_pos, true_max_r)
        if in_lobe.size > 0:
            splits = np.flatnonzero(np.diff(in_lobe) > 1) + 1
            for grp in np.split(in_lobe, splits):
                top_pos = int(grp[int(np.argmax(r[grp]))])
                lobes.append((top_pos, float(r[top_pos])))
        qual_thresh = global_max - tie_rel_tol
        qual_lobes = [(pos, rv) for pos, rv in lobes if rv >= qual_thresh]
        if qual_lobes:
            best_pos, _ = min(qual_lobes, key=lambda item: (abs(int(lags[item[0]])), -item[1]))
        else:
            best_pos = int(cand_idx[int(np.argmax(r[cand_idx]))])

    peak_r = float(r[best_pos])
    peak_ls = float(lags[best_pos])

    # 3-point parabolic sub-step refinement in TIME lag only (never space).
    if 0 < best_pos < len(r) - 1:
        y0, y1, y2 = r[best_pos - 1], r[best_pos], r[best_pos + 1]
        if np.isfinite(y0) and np.isfinite(y2) and y1 >= y0 and y1 >= y2:
            denom = y0 - 2.0 * y1 + y2
            if abs(denom) > 1e-12:
                off = float(np.clip(0.5 * (y0 - y2) / denom, -0.5, 0.5))
                peak_ls += off
    return peak_ls * dt_s, peak_r


def _fit_speed_from_lags(
    dists_m: np.ndarray,
    taus_s: np.ndarray,
    corrs: np.ndarray,
    min_corr: float,
) -> tuple[float, float, int]:
    """Weighted least-squares fit of ``tau = (1/c) * d`` through the origin."""
    valid = np.isfinite(dists_m) & np.isfinite(taus_s) & np.isfinite(corrs) & (corrs >= min_corr) & (np.abs(taus_s) > 1e-9)
    n_used = int(np.sum(valid))
    if n_used == 0:
        return float("nan"), float("nan"), 0
    d = dists_m[valid]
    t = taus_s[valid]
    w = corrs[valid] ** 2
    denom = float(np.sum(w * d * d))
    if denom <= 1e-12:
        return float("nan"), float("nan"), n_used
    slope = float(np.sum(w * d * t) / denom)
    if abs(slope) <= 1e-12:
        return float("nan"), float("nan"), n_used
    c_kmh = 3.6 / slope
    pred = slope * d
    ss_res = float(np.sum(w * (t - pred) ** 2))
    ss_tot = float(np.sum(w * (t - np.average(t, weights=w)) ** 2))
    r2 = float(1.0 - ss_res / ss_tot) if ss_tot > 1e-12 else (1.0 if ss_res <= 1e-9 else 0.0)
    return c_kmh, r2, n_used


def estimate_wave_speed_integer_lag(
    speed_grid_mps: np.ndarray,
    dt_s: float,
    dx_m: float,
    min_dist_m: float = 300.0,
    max_dist_m: float = 1200.0,
    min_abs_speed_kmh: float = 5.0,
    max_abs_speed_kmh: float = 60.0,
    min_corr: float = 0.20,
    min_col_obs: int = 10,
    min_pairs: int = 20,
    max_n_distances: int = 16,
    block_s: float = 300.0,
    n_boot: int = 200,
    seed: int = 42,
    observed_mask: np.ndarray | None = None,
) -> IntegerLagWaveResult:
    """Estimate wave propagation speed without spatial interpolation.

    Parameters
    ----------
    speed_grid_mps:
        2D array ``(n_t, n_x)`` in m/s with ``NaN`` at unobserved cells.
        ``x`` must increase in the traffic-flow direction so backward waves
        produce **negative** speeds.
    """
    grid = np.asarray(speed_grid_mps, dtype=np.float64)
    if grid.ndim != 2:
        raise ValueError(f"Expected 2D speed grid, got shape {grid.shape}")
    nt, nx = grid.shape
    if observed_mask is not None:
        obs = np.asarray(observed_mask, dtype=bool) & np.isfinite(grid)
    else:
        obs = np.isfinite(grid)
    coverage = float(np.mean(obs))

    # 1. Subtract each location's own time average (cancels fixed slow zones).
    a = np.full_like(grid, np.nan)
    for j in range(nx):
        m = obs[:, j]
        if int(np.sum(m)) >= min_col_obs:
            a[m, j] = grid[m, j] - float(np.mean(grid[m, j]))

    m_all = np.isfinite(a).astype(np.float64)
    z_all = np.nan_to_num(a, nan=0.0)

    k_list = _select_cell_separations(nx, dx_m, min_dist_m, max_dist_m, max_n_distances=max_n_distances)
    if not k_list:
        return IntegerLagWaveResult(
            wave_detected=False, wave_speed_kmh=float("nan"), raw_wave_speed_kmh=float("nan"),
            ci95_low_kmh=float("nan"), ci95_high_kmh=float("nan"), ci95_half_kmh=float("nan"),
            boot_std_kmh=float("nan"), boot_valid_n=0, n_blocks=0, block_s=block_s,
            mean_corr_peak=float("nan"), fit_r2=float("nan"), n_distances_used=0,
            n_distances_total=0, distances_m=(), peak_lags_s=(), peak_corrs=(),
            grid_coverage=coverage,
        )

    dists_m = np.array([k * dx_m for k in k_list], dtype=np.float64)
    # Time-block partitioning (adapt block size on shorter windows like US-101).
    total_dur_s = nt * dt_s
    eff_block_s = min(block_s, max(60.0, total_dur_s / 4.0))
    block_len = max(20, int(round(eff_block_s / dt_s)))
    n_blocks = max(1, nt // block_len)
    # Trim evenly into n_blocks blocks (keep last block up to end if tiny remainder)
    block_slices: list[slice] = []
    for b in range(n_blocks):
        s0 = b * block_len
        s1 = (b + 1) * block_len if b < n_blocks - 1 else nt
        block_slices.append(slice(s0, s1))
    actual_block_s = float((total_dur_s / n_blocks))

    # Lag bounds per distance (cap inside full window, NOT block length!).
    min_speed_mps = min_abs_speed_kmh / 3.6
    max_speed_mps = max_abs_speed_kmh / 3.6
    max_lag_per_k = [
        int(min(max(1, int(np.floor(d / min_speed_mps / dt_s))), max(1, int(np.floor(0.45 * nt)))))
        for d in dists_m
    ]
    min_lag_per_k = [
        max(1, int(np.floor(d / max_speed_mps / dt_s)))
        for d in dists_m
    ]
    global_max_lag = max(max_lag_per_k)
    lags = np.arange(-global_max_lag, global_max_lag + 1)
    n_lags = len(lags)
    n_k = len(k_list)

    # Precompute exact per-block sufficient statistics: shape (n_k, n_blocks, n_lags)
    stats_all = np.zeros((6, n_k, n_blocks, n_lags), dtype=np.float64)
    for ki, k in enumerate(k_list):
        for bi, sl in enumerate(block_slices):
            sn, sx, sy, sxx, syy, sxy = _block_masked_stats_for_k(
                z_all, m_all, sl.start, sl.stop, k=k, max_lag_idx=global_max_lag
            )
            stats_all[0, ki, bi] = sn
            stats_all[1, ki, bi] = sx
            stats_all[2, ki, bi] = sy
            stats_all[3, ki, bi] = sxx
            stats_all[4, ki, bi] = syy
            stats_all[5, ki, bi] = sxy

    # Point estimate: sum exact stats over all blocks.
    tot = np.sum(stats_all, axis=2)  # (6, n_k, n_lags)
    taus = np.full(n_k, np.nan, dtype=np.float64)
    corrs = np.full(n_k, np.nan, dtype=np.float64)
    for ki in range(n_k):
        r = _corr_from_stats(tot[0, ki], tot[1, ki], tot[2, ki], tot[3, ki], tot[4, ki], tot[5, ki], min_pairs=min_pairs)
        taus[ki], corrs[ki] = _peak_lag_from_corr(r, lags, dt_s, max_lag_per_k[ki], min_lag_per_k[ki])

    raw_c, fit_r2, n_used = _fit_speed_from_lags(dists_m, taus, corrs, min_corr=min_corr)
    valid_c_mask = np.isfinite(corrs) & (corrs >= min_corr)
    mean_corr = float(np.mean(corrs[valid_c_mask])) if np.any(valid_c_mask) else (
        float(np.nanmean(corrs)) if np.any(np.isfinite(corrs)) else float("nan")
    )
    detected = bool(np.isfinite(raw_c) and n_used >= max(1, min(3, n_k)) and mean_corr >= min_corr)
    wave_c = raw_c if detected else float("nan")

    # Block bootstrap uncertainty (instantaneous via precomputed per-block stats).
    boot_speeds: list[float] = []
    if n_boot > 0 and n_blocks >= 2 and np.isfinite(raw_c):
        rng = np.random.default_rng(seed)
        b_min_pairs = max(10, min_pairs)
        for _ in range(n_boot):
            idx = rng.integers(0, n_blocks, size=n_blocks)
            bs = np.sum(stats_all[:, :, idx, :], axis=2)  # (6, n_k, n_lags)
            bt = np.full(n_k, np.nan, dtype=np.float64)
            bc = np.full(n_k, np.nan, dtype=np.float64)
            for ki in range(n_k):
                rb = _corr_from_stats(bs[0, ki], bs[1, ki], bs[2, ki], bs[3, ki], bs[4, ki], bs[5, ki], min_pairs=b_min_pairs)
                bt[ki], bc[ki] = _peak_lag_from_corr(rb, lags, dt_s, max_lag_per_k[ki], min_lag_per_k[ki])
            c_b, _, _ = _fit_speed_from_lags(dists_m, bt, bc, min_corr=min_corr)
            if np.isfinite(c_b) and abs(c_b) <= 100.0:
                boot_speeds.append(c_b)

    if len(boot_speeds) >= 2:
        ba = np.asarray(boot_speeds, dtype=np.float64)
        lo, hi = [float(v) for v in np.percentile(ba, [2.5, 97.5])]
        ci_half = 0.5 * (hi - lo)
        b_std = float(np.std(ba, ddof=1))
    else:
        lo = hi = ci_half = b_std = float("nan")

    return IntegerLagWaveResult(
        wave_detected=detected,
        wave_speed_kmh=wave_c,
        raw_wave_speed_kmh=raw_c,
        ci95_low_kmh=lo,
        ci95_high_kmh=hi,
        ci95_half_kmh=ci_half,
        boot_std_kmh=b_std,
        boot_valid_n=len(boot_speeds),
        n_blocks=n_blocks,
        block_s=round(actual_block_s, 1),
        mean_corr_peak=mean_corr,
        fit_r2=fit_r2,
        n_distances_used=n_used,
        n_distances_total=n_k,
        distances_m=tuple(round(float(x), 1) for x in dists_m),
        peak_lags_s=tuple(round(float(x), 3) if np.isfinite(x) else float("nan") for x in taus),
        peak_corrs=tuple(round(float(x), 4) if np.isfinite(x) else float("nan") for x in corrs),
        grid_coverage=coverage,
    )


def result_to_dict(res: IntegerLagWaveResult) -> dict[str, Any]:
    return asdict(res)
