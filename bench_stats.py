"""Small statistics helpers for the Phase 2 and Phase 3 benchmark summaries.

* ``mean_ci95``: mean and two-sided 95% Student-t confidence interval of the mean.
* ``paired_diff_ci95``: paired mean difference (A - B, matched by seed) with its
  two-sided 95% Student-t confidence interval.

Only numpy is required (no scipy). The Student-t quantile is found by bisection
on the t CDF, which is evaluated with the regularized incomplete beta function.
"""

from __future__ import annotations

import math
from typing import Dict, Sequence

import numpy as np


def _betacf(a: float, b: float, x: float) -> float:
    """Continued fraction for the incomplete beta function (Lentz's method)."""
    max_iter, eps, fpmin = 300, 3.0e-14, 1.0e-300
    qab, qap, qam = a + b, a + 1.0, a - 1.0
    c = 1.0
    d = 1.0 - qab * x / qap
    if abs(d) < fpmin:
        d = fpmin
    d = 1.0 / d
    h = d
    for m in range(1, max_iter + 1):
        m2 = 2 * m
        aa = m * (b - m) * x / ((qam + m2) * (a + m2))
        d = 1.0 + aa * d
        if abs(d) < fpmin:
            d = fpmin
        c = 1.0 + aa / c
        if abs(c) < fpmin:
            c = fpmin
        d = 1.0 / d
        h *= d * c
        aa = -(a + m) * (qab + m) * x / ((a + m2) * (qap + m2))
        d = 1.0 + aa * d
        if abs(d) < fpmin:
            d = fpmin
        c = 1.0 + aa / c
        if abs(c) < fpmin:
            c = fpmin
        d = 1.0 / d
        delta = d * c
        h *= delta
        if abs(delta - 1.0) < eps:
            break
    return h


def regularized_incomplete_beta(a: float, b: float, x: float) -> float:
    if x <= 0.0:
        return 0.0
    if x >= 1.0:
        return 1.0
    ln_front = math.lgamma(a + b) - math.lgamma(a) - math.lgamma(b) + a * math.log(x) + b * math.log(1.0 - x)
    front = math.exp(ln_front)
    if x < (a + 1.0) / (a + b + 2.0):
        return front * _betacf(a, b, x) / a
    return 1.0 - front * _betacf(b, a, 1.0 - x) / b


def student_t_cdf(t: float, df: float) -> float:
    x = df / (df + t * t)
    tail = 0.5 * regularized_incomplete_beta(df / 2.0, 0.5, x)
    return 1.0 - tail if t >= 0 else tail


def student_t_ppf(p: float, df: float) -> float:
    """Quantile of Student's t distribution with ``df`` degrees of freedom."""
    if not 0.0 < p < 1.0:
        raise ValueError("p must be in (0, 1)")
    lo, hi = -1.0e3, 1.0e3
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if student_t_cdf(mid, df) < p:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def t_critical_95(n: int) -> float:
    """Two-sided 95% critical value t_{0.975, n-1}. Returns NaN for n < 2."""
    if n < 2:
        return float("nan")
    return student_t_ppf(0.975, n - 1)


def mean_ci95(values: Sequence[float]) -> Dict[str, float]:
    arr = np.asarray(values, dtype=float)
    n = int(arr.size)
    mean = float(arr.mean()) if n else float("nan")
    if n < 2:
        return {"mean": mean, "std": 0.0, "ci95_half": float("nan"), "ci95_low": float("nan"), "ci95_high": float("nan")}
    std = float(arr.std(ddof=1))
    half = t_critical_95(n) * std / math.sqrt(n)
    return {"mean": mean, "std": std, "ci95_half": half, "ci95_low": mean - half, "ci95_high": mean + half}


def paired_diff_ci95(a_by_seed: Dict[int, float], b_by_seed: Dict[int, float]) -> Dict[str, float]:
    """Paired difference A - B over the seeds present in both mappings."""
    seeds = sorted(set(a_by_seed) & set(b_by_seed))
    diffs = np.array([a_by_seed[s] - b_by_seed[s] for s in seeds], dtype=float)
    stats = mean_ci95(diffs)
    n = len(seeds)
    return {
        "n_pairs": n,
        "mean_diff": stats["mean"],
        "std_diff": stats["std"],
        "ci95_half": stats["ci95_half"],
        "ci95_low": stats["ci95_low"],
        "ci95_high": stats["ci95_high"],
        "ci_excludes_zero": bool(n >= 2 and (stats["ci95_low"] > 0 or stats["ci95_high"] < 0)),
    }
