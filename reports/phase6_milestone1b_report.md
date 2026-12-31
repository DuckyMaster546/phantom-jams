# Phase 6, Milestone 1B Report (Updated with Follow-Up Ablations & Paired CIs)

Branch: `feat/phase6-i24-loader` (no PR opened, not merged, not committed to `main`).
All old files in `results/phase1..phase5f/` remain untouched except the approved `i24_motion` status note in `results/phase5/wave_validation.json`. All new outputs live in `results/phase6_i24/`.

---

## 1. Part A1 Audit Table

| Claim / Estimator | Where it appears | Status |
| --- | --- | --- |
| `measure_waves()` global-mean + linear spatial interpolation | `phase5_trajectories/wave_validation.py` | **Wrong (biased)** — 9/30 within `1 km/h`, max error `11.25 km/h` (docstring warning added; logic kept for reproducibility) |
| `estimate_backward_wave_speed_kmh()` binary `< 5 m/s`, `15 s` lag | `phase2_sim/highway_env.py` (line 336), `calibrate_idm.py` (line 488) | **Wrong (biased)** — `NaN` on 5/5 clean waves, 1/30 within `1 km/h`, max error `19.20 km/h`, sticks at `−4.80 km/h` on 13/15 slow zones |
| "Calibrated ring matches real US-101 Period 3 within 4%" (`−15.96` vs `−15.40 km/h`) | `README.md`, `RESULTS.md`, `phase5_trajectories/README.md`, `paper/phantom_jams.tex` | **Wrong** — corrected to `−16.61 ± 0.42` vs `−19.92 ± 1.35 km/h` (**16.65% slower**) |
| "1-lane bottleneck matches US-101 wave speed" (`−12.43` vs `−12.28 km/h`) | `README.md`, `RESULTS.md`, `paper/phantom_jams.tex`, `bottleneck_us101_sanity.py` | **Wrong** — rerun on congested 560 m window: `−16.93 ± 1.76` vs `−20.56 ± 0.94 km/h` |
| 2-lane bottleneck wave speed (`−4.41 km/h` from `measure_waves`) | `phase5e_realistic_bottleneck.py` | **Needs rerun (done)** — v2 shows mild congestion, not sustained backward waves (`1/30` seeds with `R² ≥ 0.5` over 3 km; `7/30` over 560 m) |
| `density_sweep.py` wave-speed plot & table (`axhspan(-16.5, -14.5)`) | `phase5_trajectories/density_sweep.py:188`, `phase5_trajectories/README.md` | **Wrong (old band)** — density sweep 40–60 rerun (`−16.07` to `−16.59 km/h`) |
| `demo/ring_road_demo.py` (`−13.69 km/h`) | `demo/outputs/metrics.txt` | **Different estimator** — standalone demo script; not used in headline claims |
| `web/` & `CITATION.cff` | `web/`, `CITATION.cff` | **Unaffected** — no wave-speed match claims |
| `paper/phantom_jams.pdf` | `paper/phantom_jams.pdf` | **Out of date** — `pdflatex` is not installed on this Mac; `.tex` updated and verified by `check_paper_numbers.py` |
| `+74.5 ± 48.5 veh/h` headline, `32.2 → 15.2 km/h` slowdown, `+0.80` queue growth | `open_road_bottleneck_2lane.py`, `phase5f_2lane_robustness.py`, `bottleneck_us101_sanity.py` | **Computation unaffected, scope limited** — zero calls to `measure_waves`, but the 2-lane scenario reflects **mild congestion**, not large sustained waves (Section 5 below) |
| `2.13× → 1.13×` open-road amplitude overshoot diagnosis | `open_road_replay.py`, docs, paper | **Still true** — uses `p90 − p10` speed drop, not wave speed |

---

## 2. Is the `+74.5 ± 48.5 veh/h` Headline Safe?

**Computationally yes, with an important scope limitation.** Tracing the code directly shows zero calls to `measure_waves`: `throughput_veh_h` (`open_road_bottleneck_2lane.py:574`) is `det_crossings / (scored_s / 3600.0)` at `x = 3,500 m`, `peak_upstream_drop_kmh` (`32.2 → 15.2 km/h`, line 589) is `max(p90 − p10)` of raw vehicle speeds across upstream zones, and `queue_growth_560m_kmh` (`+0.80`, `bottleneck_us101_sanity.py:67`) is the linear slope of grid cells below `40 km/h`. However, auditing the all-human 2-lane road shows it represents **mild congestion**, not large sustained stop-and-go waves (see Section 5).

---

## 3. Old vs New Wave Speeds (Everything Rerun)

| Case | Old `measure_waves` (km/h) | New v2 estimator (km/h) | Notes |
| --- | ---: | ---: | --- |
| I-24 WB `2022-11-29` (4 lanes, 2 stretches, 3 grids) | −4.00 to −16.00 | **−18.96 to −21.22** | 3 grids agree within `0.04–0.28 km/h`; `R² = 0.983–1.000` |
| Real US-101 Period 1 (n=5) | −6.05 ± 3.40 | −22.25 ± 2.19 | Light/onset traffic; wide block-bootstrap CIs |
| Real US-101 Period 2 (n=5) | −15.50 ± 1.60 | −19.63 ± 1.19 | Uninterpolated grid, `d in [100, 400] m` |
| **Real US-101 Period 3 (n=5)** | −15.40 ± 1.47 | **−19.92 ± 1.35** | Matches I-24 (`−19.0` to `−21.2 km/h`) |
| Real US-101 all 15 lane-periods | −12.32 ± 2.72 | **−20.56 ± 0.94** | Old `measure_waves` pulled P1 toward zero |
| **Calibrated ring (50 veh/km, 30 seeds)** | −15.96 ± 0.42 | **−16.61 ± 0.42** | **16.65% slower** than real US-101 P3 (4% claim fails) |
| Default ring (50 veh/km, 30 seeds) | −10.92 ± 0.05 | −10.93 ± 0.04 | **45.15% slower** than real US-101 P3 |
| 1-lane High bottleneck (`match_560m`, 30 seeds) | −11.71 ± 0.66 | **−16.93 ± 1.76** | 30/30 negative, median `R² = 0.989` |
| 1-lane High bottleneck (`full_3km`, 30 seeds) | −12.43 ± 0.62 | median −16.98 (mean +114.6 ± 290.9) | 29/30 negative; 1 transient-onset outlier with `R² < 0` |
| 1-lane Medium bottleneck (`match_560m`, 30 seeds) | −9.03 ± 0.99 | −10.20 ± 4.32 (median −14.14) | 27/30 negative; weaker jams |
| 2-lane High bottleneck (`full_3km`, 30 seeds) | −4.41 ± 0.77 | median +56.74 (5/26 negative) | Forward platoon motion dominates mild queue |
| 2-lane High bottleneck (`match_560m`, 30 seeds) | −4.50 ± 0.71 | median +17.54 (11/30 negative) | Only 7/30 seeds have backward wave with `R² ≥ 0.5` |

Synthetic 30-case test (`5 s × 20 m`, `20%` missing, noise `0/2/4 m/s`, fixed slow zone): Phase 2 estimator **1/30** (max err `19.20`), Phase 5 `measure_waves` **9/30** (max err `11.25`), new v2 **30/30** within `1 km/h` (max err **`0.33 km/h`**).

---

## 4. B1 Answer (One Sentence)

**The ~17% gap is real, not a measuring-window artifact:** cutting the 2 km × 3,400 s calibrated ring down to the exact US-101 window (`560 m × 914 s`) shifts wave speed by only **0.01 km/h** (`−16.61 ± 0.42` vs `−16.62 ± 0.49 km/h`, compared with real US-101 Period 3 `−19.92 ± 1.35 km/h`).

---

## 5. Does the 2-Lane Headline Scenario Contain Real Backward Stop-and-Go Waves?

**No — it reflects mild congestion, not sustained stop-and-go waves.**

| Scenario | Backward wave detected | `R² ≥ 0.5` backward | Speed drop `p90 − p10` (km/h) | Cells `< 20 km/h` | Mean speed (km/h) |
| --- | ---: | ---: | ---: | ---: | ---: |
| **Real I-24 `2022-11-29` (`5s/20m`, 8 stretch-lanes)** | **8/8 (100%)** | **8/8 (100%)** | **61.2** | **19.1%** | **39.8** |
| **Real US-101 Period 3 (5 lanes)** | **5/5 (100%)** | **5/5 (100%)** | **30.6 ± 2.0** | **18.2%** | **31.3** |
| 2-lane all-human (`full_3km`, 30 seeds) | 5/30 (16.7%) | **1/30 (3.3%)** | 15.8 ± 5.6 (med 10.7) | **1.2 ± 0.8%** (med 0.0%) | **87.4 ± 1.4** |
| 2-lane all-human (`match_560m`, 30 seeds) | 11/30 (36.7%) | **7/30 (23.3%)** | 34.5 ± 10.1 (med 16.4) | **5.1 ± 3.3%** (med 0.0%) | **79.5 ± 4.5** |

This limitation has been added to `README.md`, `RESULTS.md`, and `paper/phantom_jams.tex`: the `+74.5 ± 48.5 veh/h` headline shows a throughput gain in mild congestion, **not** proof of removing large stop-and-go waves.

---

## 6. B2 Theory & Full Paired B3 Table (Including `a_max`, `b`, Safety Shield & Combos)

**B2 exact IDM theory** (`c = −3.6 (L + s0) / T`, from the 2,928 fitted drivers: `T_mean = 1.282 s`, `s0_mean = 3.121 m`, real US-101 car length `4.503 m`, mixed all `4.644 m`): fleet mean ratio is **`−22.80 km/h`** at `L = 5.0 m` (`−21.41 km/h` at `4.503 m`; median per-driver at `v = 0 / 30 / 40 km/h`: `−24.02 / −23.18 / −21.07 km/h`).

**Full paired ablation table** (30 paired seeds `42..71`, `2 km` ring, `d in [100, 400] m`, uninterpolated grid; baseline: `c = −16.59 ± 0.39 km/h`, `drop = 63.6 km/h`, `jam = 27.6%`, shield overrides **`7.95%`** / **`47.7` per car-min**, **`0` collisions**):

| Rank | Change from baseline | `c` (km/h) | Paired `Δc` [95% CI] | Effect | Drop (`Δdrop`) | Shield ov (%) | Collisions |
| ---: | --- | ---: | :---: | :---: | ---: | ---: | ---: |
| 1 | `a_max_minus_40pct` | −11.77 ± 0.34 | +4.82 [+4.61, +5.04] | clear effect | 56.6 (−7.0) | 11.67% | 0 |
| 2 | `a_max_plus_40pct` | −20.13 ± 0.45 | −3.54 [−4.05, −3.04] | clear effect | 15.5 (−48.1) | 1.17% | 0 |
| 3 | `b_minus_40pct` | −20.04 ± 0.62 | −3.45 [−4.02, −2.87] | clear effect | 11.5 (−52.2) | 1.19% | 0 |
| 4 | `a_max_plus_20pct` | −18.85 ± 0.49 | −2.26 [−2.65, −1.87] | clear effect | 39.3 (−24.3) | 3.10% | 0 |
| 5 | `a_max_minus_20pct` | −14.37 ± 0.37 | +2.22 [+2.04, +2.40] | clear effect | 65.2 (+1.5) | 11.00% | 0 |
| 6 | `combo_homo_carL_s0_1_4` | −18.65 ± 0.07 | −2.06 [−2.44, −1.68] | clear effect | 10.3 (−53.4) | 0.00% | 0 |
| 7 | `combo_homo_carL` | −18.65 ± 0.07 | −2.06 [−2.44, −1.68] | clear effect | 10.3 (−53.4) | 0.00% | 0 |
| 8 | `homogeneous_median_driver` | −18.01 ± 0.24 | −1.42 [−1.83, −1.01] | clear effect | 24.0 (−39.6) | 0.00% | 0 |
| 9 | `b_minus_20pct` | −17.89 ± 0.60 | −1.30 [−1.69, −0.93] | clear effect | 43.5 (−20.1) | 4.04% | 0 |
| 10 | `a_max_plus_10pct` | −17.71 ± 0.44 | −1.12 [−1.29, −0.95] | clear effect | 55.1 (−8.5) | 5.44% | 0 |
| 11 | `a_max_minus_10pct` | −15.52 ± 0.38 | +1.07 [+0.90, +1.23] | clear effect | 64.8 (+1.2) | 9.23% | 0 |
| 12 | `car_length_us101_car_mean` | −15.56 ± 0.37 | +1.03 [+0.97, +1.08] | clear effect | 65.1 (+1.5) | 7.74% | 0 |
| 13 | `combo_hetero_carL_s0_1_4` | −15.72 ± 0.37 | +0.87 [+0.60, +1.13] | clear effect | 52.3 (−11.3) | 3.08% | 0 |
| 14 | `car_length_us101_mixed_all` | −15.87 ± 0.41 | +0.72 [+0.59, +0.85] | clear effect | 64.4 (+0.8) | 7.57% | 0 |
| 15 | `shield_off` | −15.87 ± 0.39 | +0.72 [+0.62, +0.81] | clear effect | 64.7 (+1.0) | 0.00% | 0 |
| 16 | `b_plus_40pct` | −15.87 ± 0.39 | +0.72 [+0.55, +0.89] | clear effect | 65.8 (+2.1) | 8.76% | 0 |
| 17 | `T_plus_20pct` | −15.90 ± 0.40 | +0.68 [+0.22, +1.15] | clear effect | 39.4 (−24.2) | 2.35% | 0 |
| 18 | `s0_plus_20pct` | −15.96 ± 0.42 | +0.63 [+0.45, +0.81] | clear effect | 65.5 (+1.9) | 10.34% | 0 |
| 19 | `density_40` | −16.07 ± 0.36 | +0.52 [+0.18, +0.86] | clear effect | 50.8 (−12.9) | 2.58% | 0 |
| 20 | `s0_minus_20pct` | −17.10 ± 0.41 | −0.52 [−0.84, −0.19] | clear effect | 48.6 (−15.0) | 3.41% | 0 |
| 21 | `b_plus_20pct` | −16.20 ± 0.40 | +0.39 [+0.29, +0.49] | clear effect | 66.4 (+2.7) | 8.70% | 0 |
| 22 | `s0_minus_10pct` | −16.92 ± 0.38 | −0.33 [−0.45, −0.21] | clear effect | 58.8 (−4.8) | 5.96% | 0 |
| 23 | `s0_plus_10pct` | −16.28 ± 0.40 | +0.31 [+0.16, +0.46] | clear effect | 65.5 (+1.9) | 9.33% | 0 |
| 24 | `combo_s0_clip_1_4` | −16.85 ± 0.39 | −0.26 [−0.51, −0.01] | clear effect | 51.9 (−11.7) | 3.22% | 0 |
| 25 | `T_minus_20pct` | −16.40 ± 0.42 | +0.19 [−0.03, +0.41] | **no clear effect** | 72.4 (+8.8) | 11.66% | 0 |
| 26 | `density_60` | −16.41 ± 0.41 | +0.18 [−0.05, +0.42] | **no clear effect** | 57.5 (−6.1) | 10.42% | 0 |
| 27 | `T_plus_10pct` | −16.41 ± 0.34 | +0.18 [−0.04, +0.41] | **no clear effect** | 53.6 (−10.0) | 5.00% | 0 |
| 28 | `density_55` | −16.49 ± 0.40 | +0.10 [−0.05, +0.25] | **no clear effect** | 60.7 (−3.0) | 9.56% | 0 |
| 29 | `density_46` | −16.53 ± 0.48 | +0.06 [−0.13, +0.26] | **no clear effect** | 60.1 (−3.6) | 5.50% | 0 |
| 30 | `T_minus_10pct` | −16.55 ± 0.41 | +0.04 [−0.16, +0.23] | **no clear effect** | 69.2 (+5.6) | 9.94% | 0 |

*(Note: `combo_homo_carL_s0_1_4` equals `combo_homo_carL` because the median fitted `s0 = 2.984 m` already lies inside `[1.0, 4.0] m`.)*

**B4 identifiability:** `corr(T, s0) = −0.247`, `49.4%` of `s0` values sit at bounds (`26.7%` at `0.5 m`, `22.7%` at `6.0 m`), and on 40 real US-101 pairs, **15/48** `(T, s0)` points fit spacing RMSE within 5% of optimal (`5.369 m`) while spanning **`−34.0` to `−13.2 km/h`**.

---

## 7. Most Likely Reason & Confidence (Careful Wording)

Our evidence **suggests** — rather than proves — that the ~17% wave-speed gap comes primarily from the **acceleration/braking dynamics (`a_max` and `b`) and driver heterogeneity of the fitted IDM bank** operating far from equilibrium, not from window size, car length, or the safety shield:
- `a_max` (`−40%` to `+40%`) shifts wave speed monotonically by **8.36 km/h**, and `b` (`−40%` to `+40%`) shifts it by **4.17 km/h** — far larger than `T` (`0.68 km/h`, with 3/4 shifts showing no clear effect) or `s0` (`1.15 km/h` across ±20%).
- Every single adjustment that pushed simulated wave speed close to `−20 km/h` (`a_max +40%`, `b −40%`, `combo_homo_carL`) simultaneously **collapsed jam depth** to `10.3–15.5 km/h` (far shallower than real US-101 `30.6` and real I-24 `61.2 km/h`), indicating a genuine model/parameter mismatch rather than a single mis-set scalar.
- Removing the safety shield (`shield_off`, 0 collisions across all 30 all-human seeds) made waves **0.72 km/h slower**, not faster — so the shield is not causing the deficit (though it overrides drivers on `7.95%` of car-steps in baseline).
- Shorter, realistic US-101 car length (`4.503 m`) shifts waves **+1.03 km/h slower**, making the gap larger.

**Confidence:** **High** that window size (`B1`), car length, and the safety shield do not explain the slower waves. **Medium** on the exact root cause inside the driver model, because `a_max`, `b`, heterogeneity, and unidentifiable `(T, s0)` all trade off against wave depth and have not yet been jointly refit against real trajectories.

---

## 8. Updated Recalibration Plan (Fixed Hold-Out Split — Do Not Apply Yet)

1. **Important split correction:** US-101 **Period 3 is *not* truly unseen**, because the original `calibrate_idm.py` `primary_vehicle_split` drew its 70/30 random follower split across all three periods (so Period 3 followers appear in the 2,928-driver bank). Likewise, **I-24 `2022-11-29` has already been inspected** and should not be treated as a pristine final test day.
2. **What to fit and on which data:** Refit from scratch using a **strict time split**: train only on **US-101 Periods 1–2** (plus a pre-declared subset of **uninspected** I-24 days once Milestone 2 catalogs all 10 days). Fix realistic car length (`4.50 m` or class mix), regularize `s0` (e.g., toward `~2.0 m`), and jointly penalize spacing RMSE, congested wave speed (`estimate_wave_speed_integer_lag`), and open-road speed-drop amplitude — specifically checking whether `a_max` and `b` can hit both wave speed and depth simultaneously. Keep the safety shield on for AV/cut-in runs and continue logging its override rate.
3. **Truly untouched held-out test data:**
   - **US-101 Period 3** becomes a valid held-out test *only* after refitting solely on Periods 1–2.
   - **Uninspected I-24 days** (chosen from the remaining 9 released days and locked before any fitting) serve as the primary blind cross-corridor test.
   - Report **I-24 `2022-11-29`** separately as an *already-inspected diagnostic day*, never as a blind test.
4. **Pre-registered pass/fail rule:** v2 wave speed within **±10%** of blind held-out US-101 P3 and blind held-out I-24 days (overlapping 95% CIs); open-road replay speed drop within **±20%** (`0.8×–1.2×`, ring depth ≤ baseline); hold-out spacing RMSE ≥ **15%** better than old defaults; **0 collisions**.
5. **Rerun scope & ETA:** `calibrate_idm.py` → `wave_validation.py` → `open_road_replay.py` → bottleneck / `phase5e` / `phase5f` (~**35–50 min** on this Mac).

---

## 9. Tests, Disk, Commits & Push

See final message (updated after final `pytest -q`, commit, and push).

---

## 10. Surprises & Skipped Items

- `a_max` (`8.36 km/h` swing) and `b` (`4.17 km/h` swing) dominate wave speed far more than `T` or `s0`, yet pushing either one enough to hit `−20 km/h` collapses jam depth to `11–16 km/h`.
- `shield_off` produced **0 collisions** across all 30 all-human ring seeds and made waves **0.72 km/h slower** despite the shield overriding `7.95%` of car-steps in baseline.
- The 2-lane headline scenario has **mild congestion** (`87.4 km/h` mean over 3 km, median `0.0%` `< 20 km/h`, only `1/30` clean backward waves), not large sustained stop-and-go waves.
- **Skipped:** Rebuilding `paper/phantom_jams.pdf` (`pdflatex` not installed on this Mac).
