# Phase 6, Milestone 3: Driver Refit Plan (`calibrated_v3`)

Written and committed **before** any candidate fitting or Period 3 scoring. Do not modify after fitting starts.

## 1. Honest Disclosure & Data Split

- **Training data (fitting & model selection):** NGSIM US-101 **Periods 1 and 2 only** (`7:50–8:20 AM`, June 15, 2005; `4,583` clean car-following pairs, `3,769` unique followers; `10` lane-periods for section replay).
- **Final evaluation (scored EXACTLY ONCE at the very end):** NGSIM US-101 **Period 3 only** (`8:20–8:35 AM`; `2,312` clean car-following pairs, `1,770` unique followers; `5` lane-periods for section replay).
  - *Honesty note:* Period 3 is **not** used for fitting here, **but we have already seen its wave speed** (`−19.92 ± 1.35 km/h` in Milestone 1B), so it is **not a fully blind test**. The fully blind test will come later on uninspected I-24 MOTION days.
- **No I-24 data** is used anywhere in fitting or selection.
- **Confirmed baseline numbers** (`results/phase5/idm_calibrated.json`, `secondary_time_split`, Period 3 `2,312` pairs):
  - `old_defaults_mean` pooled spacing RMSE: **`8.1677 m`** (15% better target: **`≤ 6.9425 m`**)
  - `calibrated_median_fixed_v0` pooled spacing RMSE: **`6.3196 m`**
  - `calibrated_sampled_empirical` pooled spacing RMSE (informational only, not pass/fail): **`12.0789 m`**

## 2. Evaluation Road: Single-Lane Section Replay (`phase6_i24/section_replay.py`)

- One lane of the real US-101 section (`x in [40, 600] m`) at a time, using real per-car vehicle lengths.
- Mainline cars enter at `x = 40 m` at their real entry times and speeds.
- Downstream boundary: the leading car tracks the real recorded speed at `x = 600 m` (so real jams enter from downstream and propagate backward through **our** simulated drivers).
- Mid-section lane changes: real cars entering or exiting mid-section are handled by inserting/removing them gently **only when safe** (positive front and rear clearance ≥ `1.5 m`, matching speed; skipped insertions are logged and reported).
- Pre-check required before trusting the tool: verify on synthetic driver sets with different known wave speeds that the measured wave speed changes with the drivers (not dictated by boundary conditions).
- Wave speed is measured with the unbiased integer-lag estimator (`phase6_i24/wave_estimator.py`, `d in [100, 400] m`, uninterpolated `1 s × 10 m` grid). Slowdown size (`p90 − p10`), mean speed, and share `< 20 km/h` are measured on the same grid.

## 3. Candidates (All Use Real Per-Car Lengths, Zero-Delay IDM)

All candidates fit **Periods 1 and 2 only** (`v0 = 30.0 m/s` fixed, `delta = 4.0`, `dt = 0.1 s`):

- **Candidate A (Constrained regularized fit):** Fit each unique follower in P1–P2 on closed-loop spacing RMSE with tighter sensible bounds and mild quadratic ridge regularization toward typical driver priors (preventing pile-up at bounds):
  - `T in [0.5, 2.5] s` (prior `1.2 s`, mild pull)
  - `s0 in [1.0, 4.0] m` (prior `2.0 m`, mild pull)
  - `a_max in [0.5, 2.5] m/s²` (prior `1.2 m/s²`, mild pull)
  - `b in [0.6, 3.5] m/s²` (prior `1.6 m/s²`, mild pull)
  Report how many drivers still hit each bound.
- **Candidate B (A + reduced variety / shrinkage toward median driver):** Pull every driver partway toward the P1–P2 median driver:
  `p_new = (1 - alpha) * p_A + alpha * median(p_A)` for `alpha in {0.0, 0.25, 0.50, 0.75}`.
  (`alpha = 0.0` is Candidate A itself.)
- **Candidate C (B + global scaling of `a_max`, `b`, `T`):** For the best B shrinkage levels (or all 4), test bounded global multipliers `(m_a, m_b, m_T)` each within **`[0.70, 1.30]`** (±30%), clipping back to sensible physical limits, to minimize combined wave-speed and slowdown-size error on **Periods 1 and 2 only**.

## 4. Winner Selection Rule (Periods 1 and 2 Only)

1. Remove any candidate with **> 0 collisions** across the P1–P2 section replays (**≥ 10 seeds** per candidate).
2. Remove any candidate whose P1–P2 **median-driver pooled spacing RMSE** is **> 5% worse than Candidate A**.
3. Among remaining candidates, pick the smallest combined relative miss on P1–P2 section-replay wave speed and slowdown size:
   `score = |c_sim - c_real| / |c_real| + |drop_sim - drop_real| / drop_real`
   computed across P1–P2 lane-periods (primarily congested P2 plus P1; reported both ways — primary score uses P1–P2 mean across all 10 lane-periods).
4. If two candidates are within `0.02` in score, choose the simpler one (smaller `alpha`, multipliers closer to `1.0`).
5. Flag any unrealistic winner (e.g., median comfortable `a_max` outside `[0.5, 2.5] m/s²` or parameter pinned at search edge).

## 5. Pass / Fail Rule (Evaluated ONCE on Period 3, 30 Seeds)

Save and commit `results/phase6_i24/idm_calibrated_v3.json` **before** touching Period 3. Then score once with 30 seeds (`42..71`). **PASS requires all four:**

1. **Wave speed:** mean within **±10%** of real Period 3 (**`−17.93` to `−21.92 km/h`** around `−19.92 km/h`), using `estimate_wave_speed_integer_lag`.
2. **Slowdown size (`p90 − p10`):** **`0.8×` to `1.2×`** real Period 3 on the same section-replay grid.
3. **Following distance error:** pooled spacing RMSE on Period 3's `2,312` pairs scored with the **group's median driver** is **≥ 15% better** than saved `old_defaults_mean` (`8.1677 m` → **`≤ 6.9425 m`**). Also report random-draw pooled spacing RMSE (informational only; not pass/fail).
4. **Collisions:** **`0`** across all 30 seeds × 5 lanes.

If any rule fails, report the failure honestly and stop. Do **not** adjust and retest on Period 3.

## 6. Extra Check (Not Pass/Fail)

- Run the winner on the 2 km loop (30 seeds, 50 veh/km) and report wave speed and slowdown size alongside I-24 `2022-11-29` (`−19.0` to `−21.2 km/h`, explicitly labeled **already inspected**).
- Do **not** rerun the `+74.5` headline yet.
- Existing defaults remain unchanged; new drivers are added strictly as `driver_params="calibrated_v3"`.
