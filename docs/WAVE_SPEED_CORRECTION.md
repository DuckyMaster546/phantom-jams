# Wave-Speed Estimator Correction (Phase 6, Milestone 1B)

## Summary

The published claim that our calibrated simulator matches real US-101 backward wave speed within 4% (`−15.96 ± 0.42` vs `−15.40 ± 1.47 km/h`) was **wrong**. It was caused by a bias in the old estimator (`phase5_trajectories.wave_validation.measure_waves`).

With the unbiased integer-lag estimator (`phase6_i24.wave_estimator.estimate_wave_speed_integer_lag`), real North American stop-and-go waves travel backward at about **−19 to −21 km/h** on both US-101 and I-24 MOTION, while our calibrated simulator travels at **`−16.61 ± 0.42 km/h`** (**16.65% slower**).

The headline throughput result (**`+74.5 ± 48.5 veh/h`** on the 2-lane bottleneck), the slowdown reduction (**`32.2 → 15.2 km/h`**), and the queue-growth match (**`+0.80`** vs **`+0.52` to `+1.21 km/h`**) do **not** use `measure_waves` and are completely unaffected.

---

## 1. What Was Wrong

Two older estimators in the repository were biased:

1. **`phase5_trajectories/wave_validation.py: measure_waves()`**
   - Subtracts **one global scalar mean** instead of each road location's own time average. Fixed bottlenecks, ramp merges, and camera biases create stationary speed drops that pull the cross-correlation peak toward `0 km/h`.
   - Uses **linear spatial interpolation** to shift grids to candidate speeds. That smooths cell noise differently at integer vs half-integer grid shifts, favoring grid-aligned speeds (notably `−12.75`, `−15.25`, and `−16.00 km/h`).
   - Only searches negative speeds (`−35` to `−3 km/h`).

2. **`phase2_sim/highway_env.py: estimate_backward_wave_speed_kmh()`**
   - Thresholds cells at `< 5 m/s`, fills empty cells with `20.0 m/s`, uses a single `15 s` lag, and searches integer shifts `−2` to `−20` bins (`−4.8` to `−48 km/h`).
   - On 30 synthetic test cases, it returned `NaN` on all 5 clean waves, got only **1/30** within `1 km/h`, stuck at `−4.80 km/h` on 13/15 slow-zone cases, and had a max error of **`19.20 km/h`**.

Both functions are kept unchanged (with a docstring warning on `measure_waves`) so older results remain reproducible.

---

## 2. How It Was Found

On Milestone 1's first real I-24 MOTION morning (`2022-11-29`, westbound), `measure_waves` returned **`−4.0` to `−16.0 km/h`** across lanes and grid sizes, disagreeing with the visual slope on the space-time diagram (`~−19` to `−22.5 km/h`). Reproducing this on a synthetic `−20.00 km/h` wave (`2 m/s` cell noise + fixed slow zone) confirmed the bias:

| Condition (`c_true = −20.00 km/h`) | `1 s / 10 m` | `5 s / 20 m` | `5 s / 50 m` |
| --- | ---: | ---: | ---: |
| Clean (no noise, no slow zone) | −20.00 | −20.00 | −20.00 |
| Noise only (`2 m/s`) | −20.75 | −16.00 | −20.50 |
| Slow zone only (`0 m/s` noise) | −12.75 | −12.75 | −12.75 |
| Noise (`2 m/s`) + slow zone | −13.50 | −12.75 | −10.00 |

---

## 3. The New Estimator (`phase6_i24/wave_estimator.py`)

1. Subtract each location's own time average `mu[x] = nanmean_t(v(t, x))`.
2. Compare pairs of locations a **whole number of cells apart** (`300–1,200 m` on I-24; `100–400 m` on the `560 m` US-101 section). **Never interpolate in space.**
3. Compute the exact masked Pearson correlation `r(d, tau)` across **both positive and negative** integer time lags `tau`, using only time steps observed at both locations.
4. Group high-correlation samples into distinct wave-cycle lobes separated by valleys dropping below `global_max − 0.15`, break periodic twin-cycle ties to the nearest lobe within `0.02` of `global_max`, and apply 3-point parabolic refinement **in time lag only** around that lobe's true maximum.
5. Fit `tau = (1 / c) * d` through the origin with weighted least squares (weights `r²`, keeping pairs with `r ≥ 0.20`).
6. Compute 95% confidence intervals by **block bootstrapping** contiguous time blocks via precomputed exact per-block sufficient statistics.

---

## 4. Synthetic Validation (30 Cases, New Seeds)

Grid: `5 s × 20 m`, `d in [300, 1200] m`, `20%` missing cells, true speeds `−10, −13, −16, −20, −24 km/h`, noise `0, 2, 4 m/s`, fixed slow zone `False/True`.

| Estimator | Within `1.0 km/h` | Max `\|err\|` | Notes |
| --- | ---: | ---: | --- |
| Phase 2 `estimate_backward_wave_speed_kmh` | 1 / 30 | 19.20 km/h | Returns `NaN` on 5/5 clean waves; sticks at `−4.80` on slow zones |
| Phase 5 `measure_waves` | 9 / 30 | 11.25 km/h | Sticks at `−12.75` on every slow-zone case |
| **New `estimate_wave_speed_integer_lag` (v2)** | **30 / 30** | **0.33 km/h** | `R² = 0.985–1.000` even at `4 m/s` noise + slow zone + `20%` missing |

Saved data: [`results/phase6_i24/wave_estimator_validation_v2.json`](../results/phase6_i24/wave_estimator_validation_v2.json) and [`results/phase6_i24/phase2_estimator_synthetic_test.json`](../results/phase6_i24/phase2_estimator_synthetic_test.json).

---

## 5. What Changed and What Didn't

**Changed:**
- **Real I-24 MOTION (`2022-11-29` WB, 06:38–09:03 CST):** `−18.96` to `−21.22 km/h` across all 4 lanes, both stretches, and all 3 grids (`1s/10m`, `5s/20m`, `5s/50m` agree within `0.04–0.28 km/h`), replacing `−4.0` to `−16.0 km/h`.
- **Real US-101 Period 3:** `−19.92 ± 1.35 km/h` (was `−15.40 ± 1.47 km/h`).
- **Calibrated sim (50 veh/km, 30 seeds):** `−16.61 ± 0.42 km/h` (was `−15.96 ± 0.42 km/h`) — now **16.65% slower** than real US-101 Period 3 (`cal_matches_within_4pct: false`).
- **Default sim (50 veh/km, 30 seeds):** `−10.93 ± 0.04 km/h` (was `−10.92 ± 0.05 km/h`) — **45.15% slower** than real US-101 Period 3.

**Unchanged (verified independent of `measure_waves`):**
- 2-lane bottleneck headline: **`+74.5 ± 48.5 veh/h`** (`3,612.8 → 3,687.2 veh/h`, fixed detector crossing count at `x = 3,500 m`).
- Worst upstream slowdown: **`32.2 → 15.2 km/h`** (`p90 − p10` of raw vehicle speeds in upstream zones).
- 2-lane bottleneck queue growth: **`+0.80 ± 0.42 km/h`** vs real US-101 `+0.52` to `+1.21 km/h` (linear slope of cells `< 40 km/h`).
- 1-lane stress test (`+265.5 ± 43.9 veh/h`), 3-lane ring (`+276.7 ± 10.3 veh/h`), and Resilient Cloud multi-lane failure.
