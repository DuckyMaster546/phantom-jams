# Phase 7: Report-Age Prediction Plan

Written and committed **before** running any report-age experiment or looking at I-80. Do not modify after results are computed.

## 1. The Question

A traffic report says how fast cars are moving ahead of you. How old can it be before it stops helping? And does shifting the report backward in space for how jams move (`20 km/h` upstream) make old reports useful again across Nashville (I-24), Los Angeles (US-101), and the Bay Area (I-80)?

## 2. Prediction Target (Ground Truth)

At query point `(t, x)` on one lane's real speed grid (increasing `x` in the travel direction, never interpolating across camera gaps):
- Target distance: `D` meters ahead (`x_target = x + D`).
- **True arrival time `t_arr`:** integrate a virtual car forward from `(t, x)` to `x + D` through the **real** observed speed grid (small time steps `dt_step = 0.5 s`, holding last observed speed across brief single-cell dropouts, minimum step speed `0.5 m/s` so a stopped cell cannot stall forever; drop query if arrival exits the recording window or hits an unrecoverable gap).
- **Truth:** real speed at `(t_arr, x + D)`. If that cell is unobserved, drop the query.

## 3. Strict No-Future-Leak Rule

- The report-based methods (`as_is`, `shifted`, `usual`) may **only** read cells with timestamp `<= t - age`.
- `own_speed` reads the car's own current real speed at `(t, x)` only (never after `t`).
- A unit test must mutate all cells strictly after `t - age` (and after `t` for `own_speed`) and verify every prediction is **unchanged**.

## 4. The Four Methods (All Evaluated on the Exact Same Kept Queries)

1. **`as_is`:** reported speed at `(t - age, x + D)`.
2. **`shifted`:** reported speed at `(t - age, x_shift)` using one **fixed** backward jam speed `c_jam = 20.0 km/h` (`5.5556 m/s`) on **every** road (do **not** fit or tune `c_jam`):
   - `x_shift = x + D + c_jam * (age + dt_est)`
   - **Causal travel-time estimate `dt_est`:** integrate forward from `x` to `x + D` on the frozen report snapshot at `t - age` (floor speed `2.0 m/s`, never reading any time `> t - age`).
   - If `x_shift` falls outside the road, lands in a camera gap, or `(t - age, x_shift)` is unobserved, **drop that query for ALL four methods** and count the drop.
3. **`usual`:** mean of observed speeds at `x + D` over the past 15 minutes already old enough to have arrived: `[t - age - 900 s, t - age]` (if fewer than 30 observed cells exist in that window, drop that query for ALL four methods).
4. **`own_speed`:** the car's own current speed at `(t, x)`.

## 5. Settings & Grid Sizes

- **Speed grids (Edie or cell-mean, uninterpolated, missing cells kept as `NaN`):**
  - **I-24 (Nov 29 cache, and Nov 30 if present):** `5 s × 20 m`, per westbound lane (`1–4`), travel distance increasing in WB direction, Pole 25 outage left as `NaN` (not interpolated).
  - **US-101 & I-80:** `1 s × 10 m`, per mainline lane (`1–5` on US-101; confirm mainline lanes on I-80 after load), per recording period (`1, 2, 3`).
- **Report ages (s):** `0, 10, 30, 60, 120, 180, 300`.
- **Target distances (m):**
  - **I-24:** `500, 1000, 2000`.
  - **US-101 & I-80:** `200, 300, 400` (short sections of `~500–640 m`).
- **Query sampling:** stride evenly over `(t, x)` cells inside the valid recording window (e.g., every `10 s` and every `20 m` on I-24; every `5 s` and every `20 m` on US-101/I-80) so queries are uniform and fast while still covering every wave.

## 6. Geometric Age Limit on Short California Sections (Worked Out in Advance)

With fixed `c_jam = 20 km/h = 5.56 m/s`, the shift distance is `c_jam * (age + dt_est)`. For a typical congested speed of `10 m/s` (`36 km/h`) on a `560 m` section (US-101: `[40, 600] m`) or `~500 m` section (I-80):

| Distance `D` | Remaining road after `x_min + D` (560 m / 500 m) | `dt_est` at 10 m/s | Shift at `age = 0 s` | Shift at `age = 30 s` | Approximate max testable `age` (at 10 m/s) |
|---:|---:|---:|---:|---:|---:|
| `200 m` | `360 m` / `300 m` | `20 s` | `111 m` (fits) | `278 m` (fits) | `~45 s` (US-101) / `~34 s` (I-80) |
| `300 m` | `260 m` / `200 m` | `30 s` | `167 m` (fits) | `333 m` (drops) | `~17 s` (US-101) / `~6 s` (I-80) |
| `400 m` | `160 m` / `100 m` | `40 s` | `222 m` (drops) | `389 m` (drops) | `0 s` only when traffic is faster (`≳ 14 m/s`) |

So on US-101 and I-80, ages of `60, 120, 180, 300 s` will drop most or all queries at `D = 200–400 m` — that is a geometric property of short camera sites, not a failure of the method. Every dropped count will be reported alongside kept counts.

## 7. Scores & Uncertainty

- **Main score:** Mean Absolute Error (**MAE**, km/h) at **`D = 500 m` on I-24** (across all 4 WB lanes).
- **Secondary scores:**
  - **Missed jam rate (%):** true arrival speed `< 20 km/h`, predicted speed `≥ 20 km/h` (denominator = all true jam queries).
  - **False alarm rate (%):** true arrival speed `≥ 20 km/h`, predicted speed `< 20 km/h` (denominator = all true non-jam queries).
- **Uncertainty:** **95% confidence intervals** from block bootstrap resampling **5-minute (300 s) blocks of time** (never individual cars or single cells), `500` bootstrap draws, seed `42`. For paired method comparisons (`shifted - as_is`, `as_is - usual`, `as_is - own_speed`), bootstrap the **paired block differences**.

## 8. Pre-Registered Decision Rules

1. **A report has "gone bad"** at the first tested `age` where `as_is` MAE is **no longer clearly lower** than **BOTH** `usual` and `own_speed` (i.e., either paired 95% CI `as_is - usual` or `as_is - own_speed` includes `0` or lies above `0`).
2. **The `20 km/h` shift "works"** on a road (at a given `D` and `age`) only if the paired 95% CI for `shifted - as_is` MAE lies **entirely below `0`** (excludes zero).

## 9. Dataset Roles

- **I-24 Nov 29, 2022 (`cache_2022-11-29/`):** already inspected — used for building, debugging, and comparing with the owner's early hand-read table.
- **US-101, Periods 1–3 (`data/raw/ngsim_us101.csv`):** already inspected — second check.
- **I-80 Emeryville, Periods 1–3 (`8ect-6jqj`, `location='i-80'`):** **never opened — BLIND TEST**, run **once** after verifying clean loading only. I-80 jam speed is measured **after** the blind run and never used to change `20 km/h`.
- **I-24 Nov 30, 2022 (`post10.zip`):** **BLIND TEST**, run **once** only if the zip file exists locally (not present as of plan date; Part E skipped if absent).

## 10. I-24 Reality Checks (Nov 29 Only)

1. **Commercial-style reports:** average speed across all 4 WB lanes, `60 s` time bins, and `800 m` road chunks (matching CIRCLES' description of commercial probe data), then run the same `as_is` / `shifted` / `usual` / `own_speed` test at `age = 180 s` (3 min) and `300 s` (5 min).
2. **Sparse connected-car probe reports:** build the `5 s × 20 m` speed map from only **`1%, 2%, 5%, 10%, 20%` of tracks**, `30` random draws each. Because I-24 tracks are fragmented into pieces, state clearly that a share of tracks is not strictly a share of distinct vehicles.

---

## Addendum (2026-12-30, before any report-age run or I-80 inspection)

**What had already been looked at when this addendum was committed:** I-24 Nov 29 wave speeds (Milestone 1/1B) and US-101 Periods 1–3 wave speeds (Milestones 1B/3). Zero report-age results have been computed on any road, and I-80 has not been opened.

1. **Honest arrival time is the main result; oracle is upper limit only:**
   - The main `shifted` method uses **only** causal arrival time `dt_est` estimated from information available at or before `t - age` (integrating forward on the frozen `t - age` report snapshot; floor speed `2.0 m/s`), never the true arrival time.
   - A separate `shifted_oracle` variant using the true arrival time `t_arr` is reported **only** as an upper-limit diagnostic, clearly separated from the main result.
2. **Extra checks (A1–D20):** 20 additional robustness, sanity, realism, and Altamont tests are run after freezing the core code on I-24 Nov 29 + US-101, then executed once on blind I-80. Every bonus test is labeled **extra check** in `reports/phase7_extra_checks.md`.
   - Multiple-testing adjustment: **Holm–Bonferroni** across the hypothesis-testing extra checks (noting that running ~20 tests produces false positives/negatives by chance).
   - Blend opponent (Test 17): linear weight `w` between `shifted` and `usual` is learned on **I-24 Nov 29 only**, then frozen before US-101 and blind I-80.
   - If the honest causal arrival-time test fails to beat `as_is` (or fails to stay useful past `age = 0`), say that in the very first sentence of the report.

---

## Addendum 2 (2026-12-30, timing-bug fix after Phase 7 results were seen)

- **The bug:** `evaluate_queries` previously picked the report row using `ti_p = int(round((t_rep - pg.t_min_s) / dt_p))`. Because row `k` averages `[k*dt_p, (k+1)*dt_p)`, rounding could include data from **after** `t - age` (up to `80 s` into the future on the `60 s` commercial-style grid, and up to `5 s` on the `5 s` grid). This violated the no-future-leak rule and affected `as_is`, `shifted`, and `usual` together.
- **Discovery timing:** Found by an outside audit **after** the initial Phase 7 results (including I-80) had already been computed and viewed.
- **The fix (nothing else changes):** Pick only a report row completely finished by `t - age`:
  `ti_p = int(np.floor((t_rep - pg.t_min_s) / dt_p + 1e-9)) - 1`.
  The same fix is applied in `extra_checks.py` (A5), `run_sparse_i24.py`, and `make_charts.py` (Chart 4). The shift formula stays exactly `c_jam * (age + dt_est)`.
- **I-80 disclosure:** I-80 was **run blind once, then rerun after this timing fix** solely to remove the bin-completion leak. Previous values are preserved under `before_timing_fix` in each JSON.
- **Additional extra checks in this rerun:** (1) On the commercial-style grid, an extra sensitivity check shifts by the true age of the finished row's midpoint `c_jam * ((t - row_midpoint) + dt_est)` (does not replace the main result); (2) `extra_checks.py` uses `n_boot = 2000` so Holm–Bonferroni at family `α = 0.05` can resolve `p < 0.00185`.
