# Phase 7 Report: Does Traffic Data Go Bad Before You Reach the Jam?

**Finding in two sentences:** On real Nashville I-24 traffic (`500 m` ahead), a fine-grained single-lane report goes bad after **`60 seconds`**, and shifting it backward at `20 km/h` using only information a real car has **fails** to beat leaving it alone at `2–3 minutes` old (`19.11` vs `19.44 km/h` at 3 min; causal 15-min usual speed gets `17.61 km/h`). **However, when reports are smoothed like commercial traffic feeds** (all 4 lanes, `60 s`, `800 m`), the same `20 km/h` shift clearly wins at 1, 2, 3, and 5 minutes (`15.36` vs `17.19 km/h` at 3 min; `16.33` vs `19.06 km/h` at 5 min).

- Pre-registered plan (with 2026-12-30 causal addendum): [docs/REPORT_AGE_PLAN.md](../docs/REPORT_AGE_PLAN.md) (`e8c0eec`, `3b7e9d1`)
- Results: [report_age_i24_nov29.json](../results/phase7/report_age_i24_nov29.json), [i24_commercial_check.json](../results/phase7/i24_commercial_check.json), [report_age_us101.json](../results/phase7/report_age_us101.json), [report_age_i80_blind.json](../results/phase7/report_age_i80_blind.json), [altamont_pems_audit.json](../results/phase7/altamont_pems_audit.json)
- Bonus robustness & sanity tests: [reports/phase7_extra_checks.md](phase7_extra_checks.md)
- Charts: [Chart 1](../results/phase7/chart1_error_vs_age_500m.png) · [Chart 2](../results/phase7/chart2_three_cities.png) · [Chart 3](../results/phase7/chart3_altamont_coverage.png) · [Chart 4](../results/phase7/chart4_real_vs_3min.png)

---

## 1. Main Results: Error by Report Age (MAE, km/h, 95% 5-min Block CI)

**I-24 Nov 29, 2022 WB — `500 m` ahead (`5 s × 20 m` Edie grid, already inspected; fixed `c = 20 km/h`):**

| Age | `n` | As is | Shifted (causal) | Oracle (upper limit) | Usual (past 15 min) | Own speed | Shifted − As is (95% CI) |
|---:|---:|---:|---:|---:|---:|---:|---:|
| `0 s` | 129,477 | 12.03 [11.63, 12.41] | **11.36** [11.08, 11.62] | 10.42 | 15.48 | 18.75 | **−0.67** [−0.96, −0.41] |
| `10 s` | 127,143 | 12.92 [12.47, 13.30] | **12.23** [11.96, 12.50] | 11.24 | 15.65 | 18.73 | **−0.69** [−1.05, −0.34] |
| `30 s` | 123,595 | 14.43 [13.97, 14.91] | **13.56** [13.23, 13.86] | 12.45 | 15.93 | 18.53 | **−0.87** [−1.29, −0.44] |
| `60 s` | 118,555 | 16.05 [15.46, 16.63] | **15.13** [14.74, 15.50] | 13.88 | 16.28 | 18.38 | **−0.92** [−1.47, −0.37] |
| `120 s` | 108,651 | 18.11 [17.43, 18.71] | 17.51 [16.93, 18.09] | 16.19 | **16.92** | 18.61 | −0.60 [−1.26, +0.06] |
| `180 s` | 99,443 | 19.44 [18.66, 20.16] | 19.11 [18.43, 19.74] | 17.81 | **17.61** | 18.66 | −0.32 [−0.99, +0.35] |
| `300 s` | 84,698 | 21.15 [20.05, 22.16] | 20.11 [19.25, 21.01] | 19.11 | 18.98 | **18.87** | **−1.04** [−2.04, −0.03] |

- **When does a report go bad?** On I-24 (`500 m`), **`60 s`** (`1000 m`: **`10 s`**; `2000 m`: **`0 s`**). On US-101 (`200 m`): **`10 s`**. On **blind I-80** (`200 m`): **`0 s`**.
- **Missed jams (`< 20 km/h`):** Even when MAE barely moves, shifting cut missed jams from `68.6% → 42.2%` (`0 s`), `76.7% → 52.1%` (`60 s`), and `71.5% → 67.8%` (`180 s`), while lowering false alarms (`14.1% → 9.1%` at `180 s`).

**Commercial-style check on I-24 Nov 29 (`all 4 WB lanes, 60 s, 800 m`, matching CIRCLES Table 1):**

| Age | `n` | As is | Shifted (causal) | Usual | Own speed | Shifted − As is (95% CI) |
|---:|---:|---:|---:|---:|---:|---:|
| `0 s` | 143,328 | **11.11** | 11.30 | 15.93 | 18.43 | +0.19 [+0.07, +0.32] |
| `60 s` | 133,010 | 13.07 | **12.66** | 16.68 | 18.35 | **−0.40** [−0.69, −0.10] |
| `120 s` | 123,652 | 15.53 | **14.11** | 17.38 | 18.32 | **−1.43** [−1.86, −0.95] |
| `180 s` | 114,038 | 17.19 | **15.36** | 18.03 | 18.39 | **−1.83** [−2.42, −1.20] |
| `300 s` | 96,507 | 19.06 | **16.33** | 19.08 | 18.56 | **−2.73** [−3.66, −1.73] |

**California short sections (`200 m` ahead; ages `≥ 60 s` 100% dropped by road length):**

| Road | Age | `n` | Dropped OOB | As is | Shifted (causal) | Usual | Own speed | Shifted − As is (95% CI) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| US-101 (LA, check) | `0 s` | 3,696 | 3,713 | 7.98 | 7.80 | 9.12 | 12.05 | −0.18 [−0.90, +0.57] |
| US-101 (LA, check) | `10 s` | 2,813 | 5,416 | 9.41 | 9.60 | 9.37 | 11.33 | +0.19 [−1.02, +1.38] |
| US-101 (LA, check) | `30 s` | 1,112 | 8,329 | 10.82 | 12.52 | 9.56 | 10.73 | +1.70 [−0.61, +3.85] |
| **I-80 (Bay Area, BLIND)** | `0 s` | 1,716 | 7,082 | 7.18 | 7.14 | 7.32 | 9.64 | −0.05 [−0.89, +0.76] |
| **I-80 (Bay Area, BLIND)** | `10 s` | 1,029 | 8,371 | 8.23 | 7.80 | 7.60 | 9.43 | −0.42 [−1.15, +0.36] |
| **I-80 (Bay Area, BLIND)** | `30 s` | 95 | 10,126 | 8.43 | 8.83 | 8.12 | 9.73 | +0.40 [−1.44, +2.74] |

Post-blind I-80 backward jam speed (`phase6_i24/wave_estimator.py`, measured **after** the blind run): **median `−18.95 km/h`**, mean `−23.01 km/h` (`16/18` lane-periods negative) — right next to US-101 (`−19.92 km/h` P3) and I-24 (`−18.96` to `−21.22 km/h`).

---

## 2. Altamont Pass Commute Audit (Part D)

**Mountain House commute (`I-205` D10 → `I-580` D10 + D4 Altamont Pass to Dublin, `114` mainline stations, Mon Dec 7 – Fri Dec 11, 2026):**
- Overall mean observed: **`67.0%`** (`WB: 69.0%`, `EB: 65.1%`). That is **far higher** than every LA/OC freeway we audited in Phase 1 (`D7 I-405 Sepulveda Pass`: `0.0–1.2%`; `D7 US-101`: `6.1–9.2%`; `D7 I-10`: `20.5–32.1%`; `D7 I-210`: `32.6–43.3%`; `D12 I-405 OC`: `14.8–38.1%`).
- Live stations (`≥ 50%` observed rule): **WB `41/57` (`71.9%`), EB `37/57` (`64.9%`)**. Stable on Week 2 (`66.9%`) and Weekend (`66.7%`).
- Largest live gaps (per-freeway `Abs_PM`): **WB `7.37 mi`** (`I-580 PM 10.396 W/O Valpico UC → PM 17.765 Grant Line Rd`); **EB `6.42 mi`** (`I-205 PM 3.801 W/O 11th St → PM 10.22 W/O Paradise Rd OC`).
- Morning WB backup (`I-205 W/O Mtn House Pkwy OC`, station `1013510`, `100%` observed): drops from `68–72 mph` overnight to `9–15 mph` from `05:00–08:00` every weekday. *(5-minute PeMS data cannot resolve individual stop-and-go waves.)*

---

## 3. Related Work

1. **Treiber & Helbing (2002), Adaptive Smoothing Method (ASM):** *Cooper@tive Transportation Dynamics* 1, 3.1–3.24 (arXiv:cond-mat/0202247). Introduced shifting spatio-temporal filters along characteristic propagation speeds (`~−15 to −20 km/h` upstream in congestion, vehicle speed downstream in free flow) to reconstruct traffic from sparse loop detectors. **What we add:** we test this physical shift strictly as a *causal arrival-time forecast* for delayed probe reports against honest `usual` and `own_speed` baselines across three cities, and show why fine single-lane shifting fails at 3 min while coarse commercial-style averaging succeeds.
2. **Lee et al. (2024), CIRCLES 100-CAV Field Experiment:** arXiv:2402.17043 (Table 1). Documents the real INRIX commercial feed used on I-24: `60 s` ping period, `~180 s` (`~3 min`) latency, `~0.5 mi` (`~800 m`) segment length, lane-averaged.
3. **Wang et al. (2024), CIRCLES Hierarchical Speed Planner:** arXiv:2402.16993. Uses a self-attention neural network trained on historical morning INRIX data (Jan 2020 – Oct 2022) to forecast traffic `3 minutes` ahead and counteract INRIX latency, fused with real-time 1 Hz AV observations. **What we add:** a zero-training, one-parameter (`20 km/h`) physics baseline tested with strict no-future-leak rules, plus a real-data explanation of why `60 s × 800 m` lane-averaging makes shifting work.
4. **Gloudemans et al. (2023), I-24 MOTION:** *Transportation Research Part C* 155, 104311. Source of the Nov 29, 2022 westbound trajectory data.
5. **Part E (Nov 30, 2022 I-24 blind day):** skipped because `6386d89efb3ff533c12df167__post10.zip` is not present locally.
