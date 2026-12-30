# Phase 6, Milestone 3 Report: Driver Refit (`calibrated_v3`)

**Branch:** `feat/phase6-refit` (branched from `feat/phase6-i24-loader` at `8f1e25f`)  
**Pre-registered plan:** [docs/REFIT_PLAN.md](../docs/REFIT_PLAN.md) (committed as `bd09667` **before** any fitting or Period 3 scoring)  
**Locked winner file:** [results/phase6_i24/idm_calibrated_v3.json](../results/phase6_i24/idm_calibrated_v3.json) (committed as `8d35f20` **before** Period 3 was touched)  
**Evaluation output:** [results/phase6_i24/v3_period3_eval.json](../results/phase6_i24/v3_period3_eval.json)  
**Figure:** [results/phase6_i24/p3_section_replay_compare.png](../results/phase6_i24/p3_section_replay_compare.png)

> **Honesty disclosure:** Period 3 was **not** used in fitting or candidate selection (`period3_used: false`, `i24_used: false`). However, its real wave speed (`−19.92 ± 1.35 km/h`) was already seen in Milestone 1B, so Period 3 is **not** a fully blind test. The fully blind test remains future work on uninspected I-24 MOTION days (Gloudemans et al., 2023). Per `docs/REFIT_PLAN.md`, Period 3 was scored **once** and **not** adjusted or rerun after seeing the failure.

---

## 1. Period 3 Pass / Fail Table (30 Seeds × 5 Lanes)

| Rule | Target | `calibrated_v3` Measured | Result |
|---|---:|---:|:---:|
| **Wave speed** (mean across 5 lanes, `estimate_wave_speed_integer_lag`) | `−21.92` to `−17.93 km/h` (`±10%` of real `−19.92 km/h`) | **`−5.32 km/h`** (`+73.3%` off mean; median across 5 lanes **`−16.15 km/h`**, median across 150 runs **`−15.87 km/h`**) | **FAIL** |
| **Slowdown size** (`p90 − p10`, mean across 5 lanes on section-replay grid) | `24.97` to `37.45 km/h` (`0.8×–1.2×` real `31.21 km/h`) | **`43.89 km/h`** (`1.406×` real) | **FAIL** |
| **Following distance error** (median driver, Period 3 `2,312` pairs) | `≤ 6.9425 m` (`≥ 15%` better than saved old default `8.1677 m`) | **`6.3512 m`** (`−22.24%` vs old default) | **PASS** |
| **Collisions** (`30` seeds × `5` lanes = `150` runs) | `0` | **`0`** | **PASS** |
| **Overall** | All 4 pass | **2 of 4 passed** | **FAIL** |

Informational only (not pass/fail): `calibrated_v3` random-draw pooled spacing RMSE on Period 3 dropped to **`6.4458 m`** (vs `11.8617 m` for current `calibrated` and `8.7082 m` for old defaults).

---

## 2. Current vs New Drivers on Period 3 (Side by Side)

| Metric (Period 3) | Real US-101 | Old Defaults | Current `calibrated` | New `calibrated_v3` |
|---|---:|---:|---:|---:|
| Wave speed, mean across 5 lanes (km/h) | `−19.92 ± 1.35` | `+5.44 ± 49.02` | `+13.63 ± 66.35` | `−5.32 ± 119.75` |
| Wave speed, median across 5 lanes (km/h) | `−19.89` | `−11.57` | `−10.16` | **`−16.15`** |
| Wave speed, median across 150 runs (km/h) | — | `−13.41` | `−14.85` | **`−15.87`** |
| Negative wave detected (%) | `100%` | `91.3%` | `87.3%` | `86.0%` |
| Mean `R²` of lag fit | `0.979` | `0.436` | `0.629` | `0.502` |
| Slowdown size `p90 − p10` (km/h) | `31.21 ± 1.74` | `42.60 ± 6.77` | `36.74 ± 3.61` | `43.89 ± 5.25` |
| Mean speed (km/h) | `30.29` | `48.02 ± 6.29` | `39.74 ± 4.38` | `51.29 ± 3.17` |
| Jam fraction `< 20 km/h` (%) | `20.75%` | `6.93%` | `10.21%` | `4.94%` |
| Spacing RMSE, median driver (m) | — | `8.1677` | **`6.2714`** | `6.3512` |
| Spacing RMSE, random draw (m, info) | — | `8.7082` | `11.8617` | **`6.4458`** |
| Collisions (150 runs) | — | `0` | `0` | `0` |
| Shield override rate (%) | — | `0.029%` | `0.332%` | **`0.024%`** |

Per-lane Period 3 summary for `calibrated_v3` (30 seeds each):
- **Lane 1:** mean `−110.34`, median **`−31.52`** km/h (`26/30` neg), drop `46.97`, mean `52.79`, `<20` `5.12%` (real: `−21.60`, drop `32.60`, mean `28.95`).
- **Lane 2:** mean `−12.08`, median `−7.98` km/h (`30/30` neg), drop `46.41`, mean `48.65`, `<20` `6.91%` (real: `−19.61`, drop `32.23`, mean `29.90`).
- **Lane 3:** mean `+152.15`, median `+0.07` km/h (`15/30` neg), drop `41.00`, mean `51.83`, `<20` `3.20%` (real: `−19.94`, drop `29.73`, mean `29.86`).
- **Lane 4:** mean **`−16.15 ± 0.31`**, median `−16.09` km/h (`30/30` neg), drop `47.22`, mean `48.73`, `<20` `7.91%` (real: `−19.89`, drop `31.81`, mean `29.58`).
- **Lane 5:** mean `−40.19`, median `−16.25` km/h (`28/30` neg), drop `37.86`, mean `54.45`, `<20` `1.54%` (real: `−18.57`, drop `29.70`, mean `33.17`).

### Extra Check: 2 km Loop (Not Pass/Fail, 30 Seeds, 50 veh/km)

- `wave_speed_kmh`: **`−120.26 ± 2.23 km/h`** (`30/30` negative, median `−120.41 km/h`).
- `speed_drop_kmh`: **`6.22 ± 1.57 km/h`** (median **`4.45 km/h`**).
- `mean_speed_kmh`: **`39.29 ± 0.18 km/h`**.
- `jam_fraction_pct (< 20 km/h)`: **`0.06%`** (median **`0.00%`**).
- `collisions_total`: **`0`**.
- Reference I-24 `2022-11-29` (**already inspected**): `−21.22` to `−18.96 km/h` (`drop = 61.2 km/h`).

**Interpretation:** On the 2 km loop at 50 veh/km, `calibrated_v3` drivers are nearly string-stable — no large stop-and-go jam waves form (`drop = 6.2 km/h`, `<20 km/h = 0.06%`). The estimator's `−120.3 km/h` reading is tracking tiny noise/ripple fluctuations with near-zero lag slope, **not** stop-and-go waves.

---

## 3. What Changed About the Drivers (Plain Words)

Comparing the old calibrated bank (`results/phase5/idm_calibrated.json`) with `calibrated_v3` (`results/phase6_i24/idm_calibrated_v3.json`, fit strictly on Periods 1–2 with `4,583` pairs and `3,769` unique followers):

| Parameter | Old `calibrated` Median (IQR) | New `calibrated_v3` Median (IQR) | Plain-English Change |
|---|---:|---:|---|
| `v0` (m/s) | `30.0` (fixed) | `30.0` (fixed) | Unchanged (weakly identified in congested traffic) |
| `T` (s) | `1.166` (`0.850`) | `1.182` (`0.190`) | Nearly same middle, **4.5× narrower spread** |
| `s0` (m) | `2.984` (`5.299`) | `2.288` (`0.467`) | Shorter, more realistic standstill gap; **11× narrower spread** |
| `a_max` (m/s²) | `1.001` (`1.003`) | `0.930` (`0.180`) | Slightly gentler max accel; **5.6× narrower spread** |
| `b` (m/s²) | `0.950` (`3.618`) | `0.935` (`0.275`) | Nearly same middle braking; **13× narrower spread** |
| Car length (m) | `5.000` (fixed) | `4.405` (real P1–P2 lengths) | Real individual passenger-car lengths used in both fitting and replay |

**Winner selected on P1–P2:** `C a=0.75 ma=0.95 mb=0.75 mT=0.95` (75% shrinkage toward the P1–P2 median driver, then `a_max × 0.95`, `b × 0.75`, `T × 0.95`). No realism flags (`median a_max = 0.930 m/s²` inside `[0.5, 2.5]`, and no multiplier pinned at `[0.70, 1.30]`).

**Candidate A bound-hit rates (before shrinkage/scaling, `3,769` P1–P2 followers):**
- `T` (`[0.5, 2.5]`): `4.5%` low, `6.7%` high (`med = 1.244`, `IQR = 0.798`).
- `s0` (`[1.0, 4.0]`): `14.7%` low, `17.3%` high (`med = 2.288`, `IQR = 1.870`).
- `a_max` (`[0.5, 2.5]`): `17.3%` low, `0.3%` high (`med = 0.979`, `IQR = 0.758`).
- `b` (`[0.6, 3.5]`): `33.7%` low, `4.3%` high (`med = 1.247`, `IQR = 1.465`).

Shrinking the extreme per-driver scatter (`alpha = 0.75`) improved random-draw Period 3 spacing RMSE from **`11.86 m` down to `6.45 m`**, almost matching the median-driver RMSE (`6.35 m`).

---

## 4. Full P1–P2 Candidate Table (80 Evaluated Candidates)

Selection rule (frozen in `docs/REFIT_PLAN.md`): 0 collisions across 10 P1–P2 lane-periods × 10 seeds, P1–P2 median-driver spacing RMSE `≤ 7.9197 m` (`1.05 × 7.5426 m`), minimize `|c_sim − c_real|/|c_real| + |drop_sim − drop_real|/drop_real` (real P1–P2 mean: `c = −20.94 km/h`, `drop = 35.47 km/h`), tie-break within `0.02` toward simpler.

**P1–P2 Baselines (10 seeds):**
- `current_calibrated`: `c = −3.14 km/h`, `drop = 36.22 km/h`, `mean = 45.7 km/h`, `<20 = 5.34%`, `score = 0.8711`, `col = 56`, `mid_in = 70.3 / 112.3`.
- `old_defaults`: `c = −4.02 km/h`, `drop = 37.23 km/h`, `mean = 54.7 km/h`, `<20 = 3.03%`, `score = 0.8577`, `col = 0`, `mid_in = 70.1 / 112.3`.

| Stage | Candidate | P1–P2 RMSE (m) | `c` (km/h) | Drop (km/h) | Score | Neg det % | Col | `a_max` | `b` | `T` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| B_10s | A (alpha=0.00) | 7.543 | −9.94 | 37.49 | 0.5825 | 62.0% | 14 | 0.979 | 1.247 | 1.244 |
| B_10s | B (alpha=0.25) | 7.543 | +3.55 | 38.94 | 1.2675 | 64.0% | 0 | 0.979 | 1.247 | 1.244 |
| B_10s | B (alpha=0.50) | 7.543 | −12.13 | 39.81 | 0.5431 | 70.0% | 0 | 0.979 | 1.247 | 1.244 |
| B_10s | B (alpha=0.75) | 7.543 | −15.83 | 40.87 | 0.3963 | 71.0% | 0 | 0.979 | 1.247 | 1.244 |
| C_coarse_5s | C a=0.00 ma=1.00 mb=0.70 mT=1.15 | 7.351 | −1.56 | 36.50 | 0.9547 | 64.0% | 0 | 0.979 | 0.873 | 1.430 |
| C_coarse_5s | C a=0.00 ma=1.00 mb=0.85 mT=1.15 | 7.408 | +1.33 | 37.84 | 1.1304 | 62.0% | 9 | 0.979 | 1.060 | 1.430 |
| C_coarse_5s | C a=0.00 ma=1.15 mb=1.00 mT=1.15 | 7.434 | −20.98 | 38.69 | 0.0926 | 78.0% | 0 | 1.126 | 1.247 | 1.430 |
| C_coarse_5s | C a=0.00 ma=1.00 mb=1.00 mT=1.15 | 7.462 | +43.86 | 38.29 | 3.1737 | 60.0% | 9 | 0.979 | 1.247 | 1.430 |
| C_coarse_5s | C a=0.00 ma=1.00 mb=0.70 mT=1.00 | 7.493 | −3.06 | 36.31 | 0.8775 | 72.0% | 0 | 0.979 | 0.873 | 1.244 |
| C_coarse_5s | C a=0.00 ma=1.00 mb=1.15 mT=1.15 | 7.514 | −8.82 | 39.24 | 0.6852 | 66.0% | 9 | 0.979 | 1.434 | 1.430 |
| C_coarse_5s | C a=0.00 ma=0.90 mb=0.85 mT=1.15 | 7.530 | −5.45 | 37.25 | 0.7903 | 70.0% | 0 | 0.881 | 1.060 | 1.430 |
| C_coarse_5s | C a=0.00 ma=1.15 mb=0.70 mT=1.00 | 7.589 | −9.14 | 37.03 | 0.6078 | 76.0% | 0 | 1.126 | 0.873 | 1.244 |
| C_coarse_5s | C a=0.00 ma=0.90 mb=1.00 mT=1.15 | 7.605 | −14.88 | 37.61 | 0.3496 | 64.0% | 0 | 0.881 | 1.247 | 1.430 |
| C_coarse_5s | C a=0.00 ma=0.90 mb=1.15 mT=1.00 | 7.638 | +3.32 | 38.08 | 1.2322 | 58.0% | 23 | 0.881 | 1.434 | 1.244 |
| C_coarse_5s | C a=0.00 ma=1.30 mb=0.70 mT=1.00 | 7.708 | −25.91 | 37.73 | 0.3009 | 78.0% | 0 | 1.272 | 0.873 | 1.244 |
| C_coarse_5s | C a=0.00 ma=1.30 mb=1.15 mT=1.00 | 7.721 | −5.12 | 40.48 | 0.8968 | 74.0% | 0 | 1.272 | 1.434 | 1.244 |
| C_coarse_5s | C a=0.25 ma=1.00 mb=0.70 mT=1.15 | 7.351 | −3.31 | 37.33 | 0.8944 | 70.0% | 0 | 0.979 | 0.873 | 1.430 |
| C_coarse_5s | C a=0.25 ma=1.00 mb=0.85 mT=1.15 | 7.408 | +16.01 | 38.43 | 1.8479 | 54.0% | 0 | 0.979 | 1.060 | 1.430 |
| C_coarse_5s | C a=0.25 ma=1.15 mb=1.00 mT=1.15 | 7.434 | −10.77 | 39.65 | 0.6035 | 66.0% | 0 | 1.126 | 1.247 | 1.430 |
| C_coarse_5s | C a=0.25 ma=1.00 mb=1.00 mT=1.15 | 7.462 | +141.43 | 39.56 | 7.8682 | 64.0% | 9 | 0.979 | 1.247 | 1.430 |
| C_coarse_5s | C a=0.25 ma=1.00 mb=0.70 mT=1.00 | 7.493 | −12.18 | 37.57 | 0.4779 | 74.0% | 0 | 0.979 | 0.873 | 1.244 |
| C_coarse_5s | C a=0.25 ma=1.00 mb=1.15 mT=1.15 | 7.514 | +8.04 | 40.45 | 1.5241 | 60.0% | 0 | 0.979 | 1.434 | 1.430 |
| C_coarse_5s | C a=0.25 ma=0.90 mb=0.85 mT=1.15 | 7.530 | −24.04 | 38.62 | 0.2371 | 64.0% | 0 | 0.881 | 1.060 | 1.430 |
| C_coarse_5s | C a=0.25 ma=1.15 mb=0.70 mT=1.00 | 7.589 | +19.91 | 38.18 | 2.0272 | 72.0% | 0 | 1.126 | 0.873 | 1.244 |
| C_coarse_5s | C a=0.25 ma=0.90 mb=1.00 mT=1.15 | 7.605 | −5.65 | 39.25 | 0.8369 | 64.0% | 70 | 0.881 | 1.247 | 1.430 |
| C_coarse_5s | C a=0.25 ma=0.90 mb=1.15 mT=1.00 | 7.638 | +101.03 | 39.32 | 5.9329 | 64.0% | 0 | 0.881 | 1.434 | 1.244 |
| C_coarse_5s | C a=0.25 ma=1.30 mb=0.70 mT=1.00 | 7.708 | −4.78 | 38.71 | 0.8634 | 70.0% | 0 | 1.272 | 0.873 | 1.244 |
| C_coarse_5s | C a=0.25 ma=1.30 mb=1.15 mT=1.00 | 7.721 | −18.86 | 41.00 | 0.2556 | 58.0% | 0 | 1.272 | 1.434 | 1.244 |
| C_coarse_5s | C a=0.50 ma=1.00 mb=0.70 mT=1.15 | 7.351 | +67.49 | 38.03 | 4.2949 | 58.0% | 0 | 0.979 | 0.873 | 1.430 |
| C_coarse_5s | C a=0.50 ma=1.00 mb=0.85 mT=1.15 | 7.408 | −6.69 | 39.77 | 0.8020 | 62.0% | 0 | 0.979 | 1.060 | 1.430 |
| C_coarse_5s | C a=0.50 ma=1.15 mb=1.00 mT=1.15 | 7.434 | −7.44 | 40.55 | 0.7880 | 66.0% | 0 | 1.126 | 1.247 | 1.430 |
| C_coarse_5s | C a=0.50 ma=1.00 mb=1.00 mT=1.15 | 7.462 | −9.71 | 40.59 | 0.6809 | 62.0% | 0 | 0.979 | 1.247 | 1.430 |
| C_coarse_5s | C a=0.50 ma=1.00 mb=0.70 mT=1.00 | 7.493 | +2.37 | 38.45 | 1.1971 | 68.0% | 0 | 0.979 | 0.873 | 1.244 |
| C_coarse_5s | C a=0.50 ma=1.00 mb=1.15 mT=1.15 | 7.514 | +1.58 | 41.48 | 1.2450 | 62.0% | 0 | 0.979 | 1.434 | 1.430 |
| C_coarse_5s | C a=0.50 ma=0.90 mb=0.85 mT=1.15 | 7.530 | −6.57 | 39.40 | 0.7970 | 64.0% | 0 | 0.881 | 1.060 | 1.430 |
| C_coarse_5s | C a=0.50 ma=1.15 mb=0.70 mT=1.00 | 7.589 | +23.41 | 39.20 | 2.2231 | 68.0% | 0 | 1.126 | 0.873 | 1.244 |
| C_coarse_5s | C a=0.50 ma=0.90 mb=1.00 mT=1.15 | 7.605 | −16.88 | 40.51 | 0.3359 | 66.0% | 0 | 0.881 | 1.247 | 1.430 |
| C_coarse_5s | C a=0.50 ma=0.90 mb=1.15 mT=1.00 | 7.638 | −1.87 | 40.50 | 1.0527 | 62.0% | 5 | 0.881 | 1.434 | 1.244 |
| C_coarse_5s | C a=0.50 ma=1.30 mb=0.70 mT=1.00 | 7.708 | −19.46 | 40.41 | 0.2102 | 84.0% | 0 | 1.272 | 0.873 | 1.244 |
| C_coarse_5s | C a=0.50 ma=1.30 mb=1.15 mT=1.00 | 7.721 | −1.58 | 42.45 | 1.1215 | 60.0% | 0 | 1.272 | 1.434 | 1.244 |
| C_coarse_5s | C a=0.75 ma=1.00 mb=0.70 mT=1.15 | 7.351 | +3.50 | 38.28 | 1.2467 | 74.0% | 0 | 0.979 | 0.873 | 1.430 |
| C_coarse_5s | C a=0.75 ma=1.00 mb=0.85 mT=1.15 | 7.408 | −28.56 | 39.91 | 0.4893 | 62.0% | 0 | 0.979 | 1.060 | 1.430 |
| C_coarse_5s | C a=0.75 ma=1.15 mb=1.00 mT=1.15 | 7.434 | +2.02 | 40.97 | 1.2517 | 62.0% | 0 | 1.126 | 1.247 | 1.430 |
| C_coarse_5s | C a=0.75 ma=1.00 mb=1.00 mT=1.15 | 7.462 | +1.17 | 41.10 | 1.2147 | 58.0% | 0 | 0.979 | 1.247 | 1.430 |
| C_coarse_5s | C a=0.75 ma=1.00 mb=0.70 mT=1.00 | 7.493 | −23.18 | 39.05 | 0.2075 | 82.0% | 0 | 0.979 | 0.873 | 1.244 |
| C_coarse_5s | C a=0.75 ma=1.00 mb=1.15 mT=1.15 | 7.514 | −26.09 | 42.21 | 0.4361 | 68.0% | 0 | 0.979 | 1.434 | 1.430 |
| C_coarse_5s | C a=0.75 ma=0.90 mb=0.85 mT=1.15 | 7.530 | −1.74 | 39.91 | 1.0419 | 56.0% | 0 | 0.881 | 1.060 | 1.430 |
| C_coarse_5s | C a=0.75 ma=1.15 mb=0.70 mT=1.00 | 7.589 | −119.93 | 40.05 | 4.8557 | 72.0% | 0 | 1.126 | 0.873 | 1.244 |
| C_coarse_5s | C a=0.75 ma=0.90 mb=1.00 mT=1.15 | 7.605 | −16.62 | 41.01 | 0.3623 | 60.0% | 0 | 0.881 | 1.247 | 1.430 |
| C_coarse_5s | C a=0.75 ma=0.90 mb=1.15 mT=1.00 | 7.638 | −11.12 | 40.95 | 0.6236 | 72.0% | 0 | 0.881 | 1.434 | 1.244 |
| C_coarse_5s | C a=0.75 ma=1.30 mb=0.70 mT=1.00 | 7.708 | −16.02 | 40.90 | 0.3881 | 80.0% | 0 | 1.272 | 0.873 | 1.244 |
| C_coarse_5s | C a=0.75 ma=1.30 mb=1.15 mT=1.00 | 7.721 | −27.02 | 43.45 | 0.5150 | 68.0% | 0 | 1.272 | 1.434 | 1.244 |
| C_top_10s | C a=0.00 ma=1.15 mb=1.00 mT=1.15 | 7.434 | −13.31 | 38.64 | 0.4538 | 72.0% | 0 | 1.126 | 1.247 | 1.430 |
| C_top_10s | C a=0.75 ma=1.00 mb=0.70 mT=1.00 | 7.493 | −16.43 | 38.99 | 0.3149 | 83.0% | 0 | 0.979 | 0.873 | 1.244 |
| C_top_10s | C a=0.50 ma=1.30 mb=0.70 mT=1.00 | 7.708 | −77.46 | 40.31 | 2.8349 | 76.0% | 0 | 1.272 | 0.873 | 1.244 |
| C_top_10s | C a=0.25 ma=0.90 mb=0.85 mT=1.15 | 7.530 | −28.37 | 38.68 | 0.4451 | 64.0% | 0 | 0.881 | 1.060 | 1.430 |
| C_top_10s | C a=0.25 ma=1.30 mb=1.15 mT=1.00 | 7.721 | −16.71 | 41.10 | 0.3606 | 59.0% | 0 | 1.272 | 1.434 | 1.244 |
| C_top_10s | C a=0.00 ma=1.30 mb=0.70 mT=1.00 | 7.708 | −26.76 | 37.75 | 0.3422 | 77.0% | 0 | 1.272 | 0.873 | 1.244 |
| C_top_10s | C a=0.50 ma=0.90 mb=1.00 mT=1.15 | 7.605 | −14.50 | 40.42 | 0.4472 | 62.0% | 0 | 0.881 | 1.247 | 1.430 |
| C_top_10s | C a=0.00 ma=0.90 mb=1.00 mT=1.15 | 7.605 | +5.75 | 37.61 | 1.3350 | 60.0% | 22 | 0.881 | 1.247 | 1.430 |
| C_top_10s | C a=0.75 ma=0.90 mb=1.00 mT=1.15 | 7.605 | −5.57 | 41.06 | 0.8914 | 57.0% | 0 | 0.881 | 1.247 | 1.430 |
| C_top_10s | C a=0.75 ma=1.30 mb=0.70 mT=1.00 | 7.708 | −13.22 | 40.98 | 0.5243 | 78.0% | 0 | 1.272 | 0.873 | 1.244 |
| C_top_10s | C a=0.75 ma=1.00 mb=1.15 mT=1.15 | 7.514 | −14.57 | 42.15 | 0.4929 | 67.0% | 0 | 0.979 | 1.434 | 1.430 |
| C_top_10s | C a=0.25 ma=1.00 mb=0.70 mT=1.00 | 7.493 | −10.91 | 37.42 | 0.5344 | 77.0% | 0 | 0.979 | 0.873 | 1.244 |
| C_fine_10s | C a=0.75 ma=0.95 mb=0.70 mT=0.95 | 7.609 | −23.30 | 38.81 | 0.2070 | 88.0% | 0 | 0.930 | 0.873 | 1.182 |
| C_fine_10s | C a=0.75 ma=0.95 mb=0.70 mT=1.00 | 7.487 | −69.18 | 38.70 | 2.3945 | 83.0% | 0 | 0.930 | 0.873 | 1.244 |
| C_fine_10s | C a=0.75 ma=0.95 mb=0.70 mT=1.05 | 7.408 | −15.92 | 38.43 | 0.3232 | 91.0% | 0 | 0.930 | 0.873 | 1.306 |
| **C_fine_10s** | **C a=0.75 ma=0.95 mb=0.75 mT=0.95 (WINNER)** | **7.617** | **−20.43** | **39.31** | **0.1325** | **84.0%** | **0** | **0.930** | **0.935** | **1.182** |
| C_fine_10s | C a=0.75 ma=0.95 mb=0.75 mT=1.00 | 7.498 | −3.56 | 39.00 | 0.9295 | 81.0% | 0 | 0.930 | 0.935 | 1.244 |
| C_fine_10s | C a=0.75 ma=0.95 mb=0.75 mT=1.05 | 7.422 | +40.97 | 38.81 | 3.0506 | 82.0% | 0 | 0.930 | 0.935 | 1.306 |
| C_fine_10s | C a=0.75 ma=1.00 mb=0.70 mT=0.95 | 7.627 | −49.93 | 39.40 | 1.4949 | 85.0% | 0 | 0.979 | 0.873 | 1.182 |
| C_fine_10s | C a=0.75 ma=1.00 mb=0.70 mT=1.05 | 7.401 | −19.62 | 38.66 | 0.1531 | 85.0% | 0 | 0.979 | 0.873 | 1.306 |
| C_fine_10s | C a=0.75 ma=1.00 mb=0.75 mT=0.95 | 7.633 | +25.90 | 39.70 | 2.3559 | 78.0% | 0 | 0.979 | 0.935 | 1.182 |
| C_fine_10s | C a=0.75 ma=1.00 mb=0.75 mT=1.00 | 7.501 | −47.32 | 39.34 | 1.3687 | 79.0% | 0 | 0.979 | 0.935 | 1.244 |
| C_fine_10s | C a=0.75 ma=1.00 mb=0.75 mT=1.05 | 7.412 | +17.26 | 39.17 | 1.9286 | 77.0% | 0 | 0.979 | 0.935 | 1.306 |
| C_fine_10s | C a=0.75 ma=1.05 mb=0.70 mT=0.95 | 7.662 | −14.15 | 39.81 | 0.4469 | 83.0% | 0 | 1.028 | 0.873 | 1.182 |
| C_fine_10s | C a=0.75 ma=1.05 mb=0.70 mT=1.00 | 7.517 | −17.56 | 39.31 | 0.2699 | 86.0% | 0 | 1.028 | 0.873 | 1.244 |
| C_fine_10s | C a=0.75 ma=1.05 mb=0.70 mT=1.05 | 7.414 | −21.80 | 38.80 | 0.1348 | 83.0% | 0 | 1.028 | 0.873 | 1.306 |
| C_fine_10s | C a=0.75 ma=1.05 mb=0.75 mT=0.95 | 7.665 | +0.66 | 39.98 | 1.1587 | 81.0% | 0 | 1.028 | 0.935 | 1.182 |
| C_fine_10s | C a=0.75 ma=1.05 mb=0.75 mT=1.00 | 7.522 | −22.57 | 39.72 | 0.1975 | 75.0% | 0 | 1.028 | 0.935 | 1.244 |

---

## 5. How Well the Section Replay Works — and Its Weak Spots

- **What works:** Pre-check confirmed zero collisions (after adding ballistic stopping margin `4.0 m/s²` + `0.35 s` buffer to mid-section insertions), 10 Hz recording matches real US-101 cell coverage (`~0.71` vs `0.81`), and measured speeds respond clearly to different driver parameters (`−8.4 km/h` slow vs `−13.4 km/h` current vs free-flow clearing for aggressive drivers).
- **Weak spot 1 (density loss from skipped mid-section entries):** In Period 3, **47–55% of mid-section lane-change entries are skipped** for safety (e.g., Lane 3 skips `56/118`, Lane 4 skips `63/123`, Lane 5 skips `82/163`), while almost all mid-section exits **are** removed (`44`, `63`, `122`). That thins out traffic inside the section, letting cars accelerate to `60–75 km/h` mid-section before hitting the downstream queue (`mean = 51.3` vs real `30.3 km/h`; `drop = 43.9` vs real `31.2 km/h`; `<20 km/h = 4.9%` vs real `20.8%`).
- **Weak spot 2 (mean wave speed is sensitive to near-zero lag-slope outliers):** When a lane/seed has weak jam amplitude, the linear fit `tau = (1/c) * d` can return a tiny slope near `0`, exploding `c = 3.6 / slope` to `±100–1000 km/h`. That broke the arithmetic mean across **all three** models (`old_defaults: +5.44`, `current: +13.63`, `calibrated_v3: −5.32`), even while the median across all 150 runs was reasonably negative (`−13.41`, `−14.85`, `−15.87 km/h`).
- **Weak spot 3 (non-monotonic search surface):** Because of Weak Spot 2, neighboring Stage 3 candidates jumped wildly (`−69` → `−20` → `+41` km/h for `0.05` steps in `m_T`), meaning the automated mean-score rule selected partially on noise rather than a smooth basin.

---

## 6. Most Likely Reason It Failed — and One Concrete Suggestion

**Most likely reason:** A combination of (a) the **section replay leaking density** (skipping ~50% of mid-section lane-change entries while still removing exits, which inflates mid-section speed and `p90 − p10` across *every* model including old defaults and current drivers), and (b) **fitting/selecting on an outlier-prone arithmetic mean of `wave_speed_kmh`** while shrinking drivers to `alpha = 0.75` made the 2 km loop nearly string-stable (`drop = 6.2 km/h`).

**One suggestion for the next iteration (not run here):** Fix the test bed and summary metric before refitting again — replace the arithmetic mean of `c` with the **median** (or `1/c` slowness mean, which cannot blow up near zero slope), require **balanced mid-section flow** (skip an equal share of mid-section exits, or insert delayed lane-changes into the next safe gap instead of dropping half of them), and test directly on **uninspected I-24 MOTION stretches** where there are no short-section boundary artifacts.

---

## 7. Old Results That Would Need Rerunning

Since `calibrated_v3` **failed** the pre-registered Period 3 test, **do not replace the default model or rerun the `+74.5` headline yet.** The existing defaults remain untouched.

---

## 8. Verification & Repository Status

- **Tests:** `259 passed in 125.55s` (all 255 prior tests + 4 new tests in `tests/test_phase6_refit.py`).
- **`scripts/check_paper_numbers.py`:** `OK` (209 mean±CI pairs and 323 table numbers verified against 44 result files).
- **Free disk space:** `8.5 GiB` available on `/Users/dakshjain/phantom-jams` (above the 3 GB floor).
- **Hygiene:** zero `/Users/dakshjain` paths in any new/committed file; largest new file is `idm_calibrated_v3.json` (`459 KB`); figure is `257 KB`; no raw data or Parquet files staged.
- **Branch commits (`feat/phase6-refit`):**
  - `bd09667` `docs: commit pre-registered REFIT_PLAN.md before any Milestone 3 fitting`
  - `8d35f20` `feat: add calibrated_v3 driver option, section replay, and P1-P2 refit`
  - Plus the Period 3 evaluation and report commit added immediately after `pytest -q` passed.

- **Skipped / surprising items:**
  - Period 3 `wave_speed` and `slowdown_size` failed, so Period 3 was **not** adjusted or rerun.
  - `calibrated_v3` on the 2 km loop produced almost no stop-and-go waves (`drop = 6.2 km/h`, `<20 km/h = 0.06%`), so the `−120.3 km/h` output is a near-zero-slope artifact on tiny ripples, not a real backward jam wave.
  - `calibrated_v3` with `cutins_enabled=True` raises `NotImplementedError` rather than silently misaligning per-car lengths.
  - `current_calibrated` produced `56` collisions across 100 P1–P2 section-replay runs (mostly extreme tail drivers in the unshrunk bank), whereas every shrunk candidate (`alpha ≥ 0.25`) produced `0` collisions on both P1–P2 and Period 3.
  - `paper/phantom_jams.pdf` remains out of date (no `pdflatex` installed locally; untouched in this milestone).
