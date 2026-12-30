# Phase 7 Extra Checks (A1–D20)

> **Main result note:** All tests below are labeled **extra checks**, separate from the pre-registered primary result in [reports/phase7_report.md](phase7_report.md) and [docs/REPORT_AGE_PLAN.md](../docs/REPORT_AGE_PLAN.md). On the main fine-grid test (I-24 Nov 29, `500 m`, `5 s × 20 m`), **the honest causal `20 km/h` shift fails to beat `as_is` at `2–3 minutes` old** (`19.11` vs `19.44 km/h` at `180 s`, `p = 0.356`).

Figures: [Extra A (sanity)](../results/phase7/extra_a_sanity.png) · [Extra B (robustness)](../results/phase7/extra_b_robustness.png) · [Extra C (realism + C15 heatmap)](../results/phase7/extra_c_realism.png) · [Extra D (Altamont)](../results/phase7/extra_d_altamont.png)  
Data: [extra_checks_abc.json](../results/phase7/extra_checks_abc.json) · [i24_sparse_heatmap.json](../results/phase7/i24_sparse_heatmap.json) · [altamont_pems_audit.json](../results/phase7/altamont_pems_audit.json)

---

## Summary Table (All 20 Extra Checks)

| # | Test | Expected | What Happened | Survives? |
|---|---|---|---|---|
| **A1** | Fake `20 km/h` moving jam | Shift wins sharply | `as_is = 32.49` → `shifted = 14.97 km/h` (oracle `< 2.0`) | **Yes** |
| **A2** | Fake stationary slow zone | Shift does not help | `as_is = 0.00` → `shifted = 27.14 km/h` (hurts as expected) | **Yes** |
| **A3** | Shift wrong direction (real I-24) | Worse than `as_is` | `as_is = 19.13` → `shifted = 23.46 km/h` (`+4.33` worse) | **Yes** |
| **A4** | Shuffled report times (real I-24) | Benefit disappears | `as_is = 38.89` vs `shifted = 38.80 km/h` (`p = 0.72`) | **Yes** |
| **A5** | Independent scalar reimplementation | Exact match | `n = 13,217`; `as_is = 19.569 == 19.569`; `shifted = 19.002 == 19.002` | **Yes** |
| **B6** | Jam speed `12..28 km/h` (180 s) | Optimum near `18–22` | Best at `18 km/h` (`−0.53`, n.s.); hurts past `24 km/h` (`+0.20`, `+1.47` at `28`) | **Partly** |
| **B7** | 3 grids (`1s/10m`, `5s/20m`, `10s/50m`) | Similar pattern | `−1.19` (`1s/10m`), `−0.32` (`5s/20m`), `−0.28` (`10s/50m`); all CIs wide at 180 s | **Partly** |
| **B8** | Splits: lane / 30-min / situation | Helps entering jams, varies | Entering jam **`−4.86`**, leaving `−2.44`, free flow `+0.32`, inside `+3.69`; Lane 1 `−1.81` vs Lane 4 **`+1.32`**; 30-min blocks swing `−6.27` to `+4.53` | **Partly** |
| **B9** | Jam thresholds `20, 30, 40 km/h` | Fewer missed jams/FA | Missed jams: `71.5→67.8%` (`<20`), `54.8→54.0%` (`<30`), `37.8→42.2%` (`<40`); FA drops at all 3 (`−5` to `−8` pts) | **Partly** |
| **B10** | Leave-one-lane / period out | Robust to dropping one | Dropping **Lane 1 flips sign** (`−0.32 → +0.41`); dropping `03:00` flips to `+0.70` | **No** |
| **B11** | Missing data: drop vs worst-case | Similar conclusion | Drop: `19.44 → 19.11` (`−0.32`); Worst-case: `24.83 → 34.71` (**`+9.88` worse**) | **No** |
| **C12** | Update interval `10, 30, 60, 120 s` | Coarser smooths noise | Actually `as_is` improved faster (`19.00 → 15.93`) than `shifted` (`18.88 → 18.04`) as `dt` grew (keeping `dx = 20 m`) | **No** |
| **C13** | Spatial averaging `100..800 m` | Coarser helps shift | **`−0.47` (`100 m`), `−0.22` (`200 m`), `−1.02` (`400 m`), `−2.07 km/h` (`800 m`)** | **Yes** |
| **C14** | Noise (`5, 10 km/h`) & drops (`10–50%`) | Slight degradation | Noise `5/10 km/h`: `−0.35 / −0.41` (n.s.); drops `10/30/50%`: `−0.33 / −0.48 / −0.63` (n.s.) | **Partly** |
| **C15** | Sparse-track heatmap (`1–20%`, 30 draws) | Coverage drops steeply | At `1%`, usable queries collapse to `n ≈ 27–42` (from `~100k`); conditional MAE stays `~19.8 → 18.8` at `5–20%` (`180 s`) | **Partly** |
| **C16** | Warning time (`age = 180 s`) | Earlier jam warnings | `500 m`: `32.2%` vs `28.5%` caught (`93.9 s` vs `95.6 s` lead), false warns `9.1%` vs `14.1%`; `2000 m`: `shifted` catches fewer (`15.8%` vs `21.2%`) | **Partly** |
| **C17** | Frozen blend (`0.45 sh + 0.55 us`) | Beats single methods | **Yes everywhere:** I-24 `15.21` (vs `17.61` us / `19.44` as_is), US-101 `8.99` (vs `9.56`), **blind I-80 `7.00`** (vs `8.12`, `n = 95`) | **Yes** |
| **D18** | Altamont threshold `50, 75, 100%` | Coverage stays high | WB live: `41/57` (`50%`), `39/57` (`75%`), `33/57` (`100%`); EB: `37`, `34`, `32` | **Yes** |
| **D19** | Altamont Week 2 & Weekend | Stable over time | Overall obs: W1 **`67.0%`**, W2 **`66.9%`**, Weekend **`66.7%`** | **Yes** |
| **D20** | Top 5 Altamont gaps (`Abs_PM`) | Specific gap map | WB max `7.37 mi` (`I-580 PM 10.40→17.77`, Valpico→Grant Line); EB max `6.42 mi` (`I-205 PM 3.80→10.22`) | **Yes** |

---

## Multiple-Testing Note (Holm–Bonferroni)

With **27** paired hypothesis tests run in `extra_checks.py`, a few tests can look good or bad by luck. Applying Holm–Bonferroni at family `α = 0.05` requires `p ≤ 0.05 / 27 = 0.00185` for the strongest test. Because we used `n_boot = 300`, the smallest achievable two-sided bootstrap p-value is `1 / 301 = 0.00332`. Consequently, **0 of 27** extra checks formally clear Holm at `α = 0.05` under 300 draws — though five (`C13_dx_800m`, `C13_dx_400m`, `A3_wrong_direction`, `B11_impute_worst`, and `C12_dt_120s`) hit the `p = 0.00332` bootstrap floor with CIs far from zero.

---

## How This Could Still Be Wrong

1. **Only one I-24 morning (`Nov 29, 2022`):** Nov 30 (`post10.zip`) was unavailable locally. Another day with incidents, rain, or fewer waves could behave very differently.
2. **Short California sections (`500–560 m`) cannot test old reports:** On US-101 and blind I-80, 100% of queries at `60–300 s` fell outside the road, so California only tested `0–30 s`.
3. **Track fragmentation in I-24:** `49.3%` of WB tracks are shorter than `10 s` and `24.4%` overlap another track, so our sparse "share of tracks" (C15) is not strictly a share of distinct vehicles.
4. **Drop-missing bias (B11):** Our main score drops queries whose shifted cell hits a camera gap (Pole 25) or the road edge. When missing cells are instead imputed worst-case, `shifted` falls `+9.88 km/h` behind `as_is` — real deployments need a graceful fallback (like `usual`) whenever a shifted lookup misses.
5. **Lane 1 & time-window dependence (B10):** Dropping Lane 1 (the HOV lane, cleanest waves) flips the `180 s` fine-grid shift from `−0.32` to `+0.41 km/h`.
6. **Multiple comparisons:** Even with Holm–Bonferroni reported, `C17` (`blend`) and `C13` (`800 m`) should be confirmed on uninspected multi-kilometer days before treating their exact gains as general.
