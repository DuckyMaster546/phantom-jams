# Phase 7 Report: Does Traffic Data Go Bad Before You Reach the Jam?

> **Timing-bug fix (2026-12-30):** An outside check caught a rounding bug in report-row selection (`round()` could pull data from after `t - age`, up to `80 s` into the future on the `60 s` commercial-style grid and `5 s` on the `5 s` grid). All results below are rerun with strictly finished report bins (`floor(...) - 1`). Previous numbers are kept under `before_timing_fix` in each JSON. **I-80 was run blind once, then rerun after a timing fix.**

**Finding in two sentences:** On a fine single-lane I-24 map (`500 m` ahead, `5 s × 20 m`), a raw traffic report goes bad after **`60 seconds`**, and shifting it backward at `20 km/h` using only information a real car has **fails** to beat leaving it alone at `3 minutes` old (`19.11` vs `19.43 km/h`; past 15-min usual speed gets `17.61 km/h`). **When reports are smoothed like commercial traffic feeds** (all 4 lanes, `60 s`, `800 m`), the exact same `20 km/h` shift clearly **wins** at every age from `0` to `300 s` (`16.23` vs `18.33 km/h` at 3 min; `17.24` vs `19.49 km/h` at 5 min).

- Plan & addenda: [docs/REPORT_AGE_PLAN.md](../docs/REPORT_AGE_PLAN.md) (`e8c0eec`, `3b7e9d1`, `2b37431`)
- Results: [report_age_i24_nov29.json](../results/phase7/report_age_i24_nov29.json), [i24_commercial_check.json](../results/phase7/i24_commercial_check.json), [report_age_us101.json](../results/phase7/report_age_us101.json), [report_age_i80_blind.json](../results/phase7/report_age_i80_blind.json), [altamont_pems_audit.json](../results/phase7/altamont_pems_audit.json)
- Extra checks (`n_boot = 2000`): [reports/phase7_extra_checks.md](phase7_extra_checks.md)
- Charts: [Chart 1](../results/phase7/chart1_error_vs_age_500m.png) · [Chart 2](../results/phase7/chart2_three_cities.png) · [Chart 3](../results/phase7/chart3_altamont_coverage.png) · [Chart 4](../results/phase7/chart4_real_vs_3min.png)

---

## 1. Main Results: Error by Report Age (MAE, km/h, 95% 5-min Block CI)

**I-24 Nov 29, 2022 WB — `500 m` ahead (`5 s × 20 m` Edie grid, fixed `c = 20 km/h`, after timing fix):**

| Age | `n` | As is | Shifted (causal) | Oracle (upper limit) | Usual (past 15 min) | Own speed | Shifted − As is (95% CI) |
|---:|---:|---:|---:|---:|---:|---:|---:|
| `0 s` | 129,153 | 12.49 | **11.53** | 10.46 | 15.55 | 18.71 | **−0.97** [−1.28, −0.70] |
| `10 s` | 126,587 | 13.35 | **12.35** | 11.20 | 15.73 | 18.73 | **−1.00** [−1.36, −0.61] |
| `30 s` | 123,542 | 14.79 | **13.65** | 12.39 | 16.00 | 18.53 | **−1.14** [−1.54, −0.73] |
| `60 s` | 118,356 | 16.31 | **15.20** | 13.83 | 16.34 | 18.41 | **−1.10** [−1.62, −0.64] |
| `120 s` | 108,575 | 18.23 | **17.56** | 16.13 | **16.98** | 18.62 | **−0.68** [−1.36, −0.03] |
| `180 s` | 99,294 | 19.43 | 19.11 | 17.72 | **17.61** | 18.66 | −0.32 [−1.00, +0.36] |
| `300 s` | 84,433 | 21.09 | 20.06 | 19.10 | 18.99 | **18.86** | −1.02 [−2.02, +0.01] |

- **When does a report go bad?** On I-24 (`500 m`), **`60 s`** (`1000 m`: **`0 s`**; `2000 m`: **`0 s`**). On US-101 (`200 m`): **`10 s`**. On I-80 (`200 m`): **`0 s`**.
- **What changed from the timing fix on fine I-24 (`500 m`):** `shift_works` moved from `[0, 10, 30, 60, 300]` to **`[0, 10, 30, 60, 120]`** (`120 s` barely excludes zero at `p = 0.040`; `300 s` barely includes zero at `p = 0.056`). `1000 m` `gone_bad` moved from `10 s` to `0 s` (`shift_works: [0, 10]`).
- **Missed jams (`< 20 km/h`):** Shifting cut missed jams from `70.5% → 45.5%` (`0 s`), `77.4% → 54.1%` (`60 s`), and `71.1% → 69.3%` (`180 s`), while lowering false alarms (`14.1% → 9.2%` at `180 s`).

---

## 2. Commercial-Style Check: Before vs After Timing Fix (`all 4 WB lanes, 60 s, 800 m`)

| Age | Before: As is | Before: Shifted | Before: Diff | After: As is | After: Shifted | After: Usual | After: Own | After: Shifted − As is (95% CI) | Extra Midpoint Shift (95% CI vs As is) |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `0 s` | 11.11 | 11.30 | +0.19 | 13.82 | **12.64** | 16.85 | 18.46 | **−1.18** [−1.35, −0.99] | 12.46 (**−1.42** [−1.72, −1.10]) |
| `60 s` | 13.07 | 12.66 | −0.40 | 16.04 | **13.80** | 17.44 | 18.38 | **−2.24** [−2.60, −1.90] | 13.86 (**−2.27** [−2.78, −1.76]) |
| `120 s` | 15.53 | 14.11 | −1.43 | 17.41 | **15.03** | 17.99 | 18.34 | **−2.38** [−2.84, −1.77] | 15.08 (**−2.46** [−3.03, −1.75]) |
| `180 s` | 17.19 | 15.36 | −1.83 | 18.33 | **16.23** | 18.59 | 18.40 | **−2.10** [−2.78, −1.35] | 15.83 (**−2.63** [−3.38, −1.77]) |
| `300 s` | 19.06 | 16.33 | −2.73 | 19.49 | **17.24** | 19.63 | 18.57 | **−2.26** [−3.27, −1.17] | 16.72 (**−2.82** [−3.92, −1.60]) |

*Removing the future leak made both `as_is` and `shifted` worse in absolute error, and made the `20 km/h` shift advantage **even larger** at `0–180 s` (and still decisive at `300 s`: `−2.26 [−3.27, −1.17]`). The extra midpoint-age sensitivity check (not replacing the main result) shifts by the true age of the finished row's midpoint and gains slightly more at `180 s` (`−2.63`) and `300 s` (`−2.82`).*

---

## 3. California Short Sections (`200 m` ahead; ages `≥ 60 s` 100% dropped by road length)

| Road | Age | `n` | Dropped OOB | As is | Shifted (causal) | Usual | Own speed | Shifted − As is (95% CI) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| US-101 (LA, check) | `0 s` | 3,796 | 3,678 | 8.32 | 7.98 | 9.22 | 12.05 | −0.34 [−1.10, +0.43] |
| US-101 (LA, check) | `10 s` | 2,770 | 5,420 | 9.48 | 9.64 | 9.41 | 11.11 | +0.16 [−1.14, +1.42] |
| US-101 (LA, check) | `30 s` | 1,102 | 8,246 | 10.70 | 12.41 | 9.76 | 10.79 | +1.71 [−0.57, +4.01] |
| **I-80 (run blind once, then rerun after a timing fix)** | `0 s` | 1,684 | 6,989 | 7.45 | 7.20 | 7.22 | 9.46 | −0.24 [−0.96, +0.40] |
| **I-80 (run blind once, then rerun after a timing fix)** | `10 s` | 998 | 8,312 | 8.17 | 7.94 | 7.46 | 9.55 | −0.24 [−1.00, +0.52] |
| **I-80 (run blind once, then rerun after a timing fix)** | `30 s` | 112 | 10,037 | 9.12 | 9.92 | 8.69 | 9.08 | +0.80 [−1.16, +2.87] |

Post-blind I-80 backward jam speed (`phase6_i24/wave_estimator.py`): **median `−18.95 km/h`**, mean `−23.01 km/h` (`16/18` lane-periods negative).

---

## 4. Altamont Pass Commute Audit (Part D)

**Mountain House commute (`I-205` D10 → `I-580` D10 + D4 Altamont Pass to Dublin, `114` mainline stations, Mon Dec 7 – Fri Dec 11, 2026):**
- Overall mean observed: **`67.0%`** (`WB: 69.0%`, `EB: 65.1%`) vs LA/OC freeways (`I-405 Sepulveda`: `0.0–1.2%`; `LA US-101`: `6.1–9.2%`; `I-10`: `20.5–32.1%`; `I-210`: `32.6–43.3%`; `OC I-405`: `14.8–38.1%`).
- Live stations (`≥ 50%` observed): **WB `41/57` (`71.9%`), EB `37/57` (`64.9%`)**. Stable across Week 2 (`66.9%`) and Weekend (`66.7%`).
- Largest live gaps (per-freeway `Abs_PM`): **WB `7.37 mi`** (`I-580 PM 10.396 W/O Valpico UC → PM 17.765 Grant Line Rd`); **EB `6.42 mi`** (`I-205 PM 3.801 W/O 11th St → PM 10.22 W/O Paradise Rd OC`).
- Morning WB backup (`I-205 W/O Mtn House Pkwy OC`, station `1013510`, `100%` observed): drops from `68–72 mph` overnight to `9–15 mph` from `05:00–08:00` every weekday. *(5-minute PeMS data cannot resolve individual stop-and-go waves.)*

---

## 5. Related Work

1. **Treiber & Helbing (2002), Adaptive Smoothing Method (ASM):** *Cooper@tive Transportation Dynamics* 1, 3.1–3.24 (arXiv:cond-mat/0202247). Introduced shifting spatio-temporal filters along characteristic wave speeds (`~−15 to −20 km/h` upstream in congestion). **What we add:** a strictly causal arrival-time forecast test against `usual` and `own_speed` baselines across three cities, explaining why fine single-lane shifting fails at 3 min while `60 s × 800 m` lane-averaging succeeds.
2. **Lee et al. (2024), CIRCLES 100-CAV Field Experiment:** arXiv:2402.17043 (Table 1). Documents the real INRIX feed on I-24: `60 s` ping period, `~180 s` (`~3 min`) latency, `~0.5 mi` (`~800 m`) segment length, lane-averaged.
3. **Wang et al. (2024), CIRCLES Hierarchical Speed Planner:** arXiv:2402.16993. Uses a self-attention neural net trained on historical INRIX data (Jan 2020 – Oct 2022) to forecast `3 minutes` ahead and counteract INRIX latency.
4. **Gloudemans et al. (2023), I-24 MOTION:** *Transportation Research Part C* 155, 104311. Source of the Nov 29, 2022 westbound trajectory data.
5. **Part E (Nov 30, 2022 I-24 blind day):** skipped (`6386d89efb3ff533c12df167__post10.zip` not present locally).
