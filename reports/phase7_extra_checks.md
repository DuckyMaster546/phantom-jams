# Phase 7 Extra Checks (A1–D20) — After Timing Fix (`n_boot = 2000`)

> **Timing-bug fix (2026-12-30):** All tests below were rerun using strictly finished report bins (`ti_p = floor((t_rep - t_min)/dt_p + 1e-9) - 1`). Previous values are preserved under `before_timing_fix` in each JSON. **I-80 was run blind once, then rerun after a timing fix.**
>
> **Main result note:** Everything below is labeled **extra checks**, separate from the primary result in [reports/phase7_report.md](phase7_report.md). On the fine single-lane I-24 map (`500 m`, `5 s × 20 m`), the causal `20 km/h` shift **fails** to beat `as_is` at `3 minutes` old (`19.11` vs `19.43 km/h`, `p = 0.376`).

Figures: [Extra A (sanity)](../results/phase7/extra_a_sanity.png) · [Extra B (robustness)](../results/phase7/extra_b_robustness.png) · [Extra C (realism + C15 heatmap)](../results/phase7/extra_c_realism.png) · [Extra D (Altamont)](../results/phase7/extra_d_altamont.png)  
Data: [extra_checks_abc.json](../results/phase7/extra_checks_abc.json) · [i24_sparse_heatmap.json](../results/phase7/i24_sparse_heatmap.json) · [altamont_pems_audit.json](../results/phase7/altamont_pems_audit.json)

---

## Summary Table (All 20 Extra Checks, After Timing Fix)

| # | Test | Expected | What Happened | Survives? |
|---|---|---|---|---|
| **A1** | Fake `20 km/h` moving jam | Shift wins sharply | `as_is = 31.82` → `shifted = 15.01 km/h` | **Yes** |
| **A2** | Fake stationary slow zone | Shift does not help | `as_is = 0.00` → `shifted = 27.14 km/h` (hurts as expected) | **Yes** |
| **A3** | Shift wrong direction (real I-24) | Worse than `as_is` | `as_is = 19.11` → `shifted = 23.45 km/h` (`+4.35` worse, Holm `p = 0.0135`) | **Yes** |
| **A4** | Shuffled report times (real I-24) | Benefit disappears | `as_is = 38.19` vs `shifted = 38.46 km/h` | **Yes** |
| **A5** | Independent scalar reimplementation | Exact match | `n = 13,198`; `as_is = 19.425 == 19.425`; `shifted = 18.866 == 18.866` | **Yes** |
| **B6** | Jam speed `12..28 km/h` (180 s) | Optimum near `18–22` | Best at `18 km/h` (`−0.41`, n.s.); hurts at `28 km/h` (`+1.24`, Holm `p = 0.046`) | **Partly** |
| **B7** | 3 grids (`1s/10m`, `5s/20m`, `10s/50m`) | Similar pattern | `−1.28` (`1s/10m`), `−0.32` (`5s/20m`), `−0.29` (`10s/50m`) | **Partly** |
| **B8** | Splits: lane / 30-min / situation | Helps entering jams | Entering **`−4.38`**, leaving `−2.26`, free flow `+0.25`, inside `+3.76`; Lane 1 `−1.75` vs Lane 4 `+1.33` | **Partly** |
| **B9** | Jam thresholds `20, 30, 40 km/h` | Fewer missed jams/FA | Missed jams slightly lower at `<20`/`<30`, worse at `<40`; FA lower at all 3 | **Partly** |
| **B10** | Leave-one-lane / period out | Robust to dropping one | Dropping **Lane 1 flips sign** (`−0.32 → +0.39`) | **No** |
| **B11** | Missing data: drop vs worst-case | Similar conclusion | Drop: `−0.32`; Worst-case: **`+10.03` worse** (Holm `p = 0.013`) | **No** |
| **C12** | Update interval `10, 30, 60, 120 s` (`dx=20m`) | Coarser smooths noise | `10 s −0.19`, `30 s +0.02`, `60 s +0.30`, `120 s` **`+1.70`** (Holm `p = 0.0125`) — wide `dt` at fine `dx` hurts shifting | **No** |
| **C13** | Spatial averaging `100..800 m` | Coarser helps shift | `100 m −0.52`, `200 m −0.28`, `400 m −1.04` (`p = 0.005`), **`800 m −2.14`** (Holm `p = 0.012`) | **Yes** |
| **C14** | Noise (`5, 10 km/h`) & drops (`10–50%`) | Slight degradation | Same pattern, wide CIs including 0 at `180 s` | **Partly** |
| **C15** | Sparse-track heatmap (`1–20%`, 30 draws) | Coverage drops steeply | Recomputed cleanly with finished bins (see `i24_sparse_heatmap.json`) | **Partly** |
| **C16** | Warning time (`age = 180 s`) | Earlier jam warnings | Similar modest gain at `500 m` with fewer false warnings; lower recall at `2000 m` | **Partly** |
| **C17** | Frozen blend (`0.45 sh + 0.55 us`) | Beats single methods | **I-24 is in-sample (not a fair test):** `15.22 [14.58, 15.87]`. **US-101 (`n=1,102`):** `9.06 [8.15, 9.96]` beats `as_is` (`−1.64 [−2.91, −0.42]`) but n.s. vs `usual` (`−0.71 [−1.99, +0.52]`). **I-80 rerun (`n=112`, hint only):** `7.62 [6.45, 8.85]`, n.s. vs `as_is` (`−1.50 [−3.20, +0.20]`), `−1.08 [−1.95, −0.17]` vs `usual` | **Partly (hint)** |
| **D18** | Altamont threshold `50, 75, 100%` | Coverage stays high | WB live: `41/57` (`50%`), `39/57` (`75%`), `33/57` (`100%`); EB: `37`, `34`, `32` | **Yes** |
| **D19** | Altamont Week 2 & Weekend | Stable over time | Overall obs: W1 **`67.0%`**, W2 **`66.9%`**, Weekend **`66.7%`** | **Yes** |
| **D20** | Top 5 Altamont gaps (`Abs_PM`) | Specific gap map | WB max `7.37 mi` (`I-580 PM 10.40→17.77`, Valpico→Grant Line); EB max `6.42 mi` (`I-205 PM 3.80→10.22`) | **Yes** |

---

## Multiple-Testing Result (`n_boot = 2000`, Holm–Bonferroni at `α = 0.05`)

With `n_boot = 2000`, the smallest achievable two-sided bootstrap p-value is `1 / 2001 = 0.00050`, which **can** clear `0.05 / 27 = 0.00185`. Across all 27 paired tests, **5 survive Holm–Bonferroni at family `α = 0.05`:**

1. **`C13_dx_800m`**: `raw_p = 0.0005`, adj `≈ 0.012` (`−2.14 [−2.77, −1.49] km/h` — spatial smoothing makes shifting work).
2. **`C12_dt_120s`**: `raw_p = 0.0005`, adj `≈ 0.0125` (`+1.70 [+0.94, +2.46] km/h` — wide time bins at fine `20 m` spacing hurt shifting).
3. **`B11_impute_worst`**: `raw_p = 0.0005`, adj `≈ 0.013` (`+10.03 km/h` — worst-case missing imputation breaks shifting).
4. **`A3_wrong_direction`**: `raw_p = 0.0005`, adj `≈ 0.0135` (`+4.35 km/h` — shifting the wrong direction hurts).
5. **`B6_c_28`**: `raw_p = 0.0020`, adj `≈ 0.046` (`+1.24 km/h` — shifting too fast at `28 km/h` hurts).

`C13_dx_400m` (`raw_p = 0.005`, adj `≈ 0.11`) and `B7_grid_1s_10m` (`raw_p = 0.019`, adj `≈ 0.399`) do not survive Holm at `α = 0.05`.

---

## C17 Honest Caveats

- **I-24 (`500 m, 180 s`):** the blend weight `w = 0.45` was picked on this exact I-24 slice, so its `15.22 km/h` score is **not** a fair out-of-sample test.
- **US-101 (`200 m, 30 s`, `n = 1,102`, 45 blocks):** `blend = 9.06 [8.15, 9.96]`, beats `as_is` (`−1.64 [−2.91, −0.42]`) and `shifted` (`−3.36 [−4.66, −1.96]`), does **not** clearly beat `usual` (`−0.71 [−1.99, +0.52]`).
- **I-80 rerun (`200 m, 30 s`, `n = 112`, 23 blocks):** **treat as a hint, not a result.** `blend = 7.62 [6.45, 8.85]`; does not clearly beat `as_is` (`−1.50 [−3.20, +0.20]`); `−1.08 [−1.95, −0.17]` vs `usual` and `−2.31 [−3.32, −1.16]` vs `shifted`.

---

## How This Could Still Be Wrong

1. **Only one I-24 morning (`Nov 29, 2022`):** Nov 30 (`post10.zip`) was unavailable locally.
2. **Short California sections (`500–560 m`):** 100% of queries at `60–300 s` fall off the road, so US-101 and I-80 only test `0–30 s`.
3. **Track fragmentation in I-24:** `49.3%` of WB tracks are `< 10 s` and `24.4%` overlap another same-lane track, so track share ≠ distinct vehicle share.
4. **Drop-missing bias (B11):** Scoring missing shifted cells worst-case flips `shifted` to `+10.03 km/h` worse than `as_is` (Holm `p = 0.013`).
5. **Lane 1 dependence (B10):** Dropping Lane 1 flips the fine-grid `180 s` shift from `−0.32` to `+0.39 km/h`.
6. **I-80 was rerun after the timing fix:** even though only the bin-completion bug changed, it is no longer a pristine single-shot run.
