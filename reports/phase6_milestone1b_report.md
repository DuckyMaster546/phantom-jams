# Phase 6, Milestone 1B Report: Wave-Speed Correction & Diagnosis

Branch: `feat/phase6-i24-loader` (no PR opened, not merged, not committed to `main`).
All old files in `results/phase1..phase5f/` remain untouched except the approved `i24_motion` status note in `results/phase5/wave_validation.json`. All new outputs live in `results/phase6_i24/`.

---

## 1. Part A1 Audit Table

| Claim / Estimator | Where it appears | Status |
| --- | --- | --- |
| `measure_waves()` global-mean + linear spatial interpolation | `phase5_trajectories/wave_validation.py` | **Wrong (biased)** — 9/30 within `1 km/h`, max error `11.25 km/h` (docstring warning added; logic kept for reproducibility) |
| `estimate_backward_wave_speed_kmh()` binary `< 5 m/s`, `15 s` lag | `phase2_sim/highway_env.py` (line 336), `calibrate_idm.py` (line 488) | **Wrong (biased)** — `NaN` on 5/5 clean waves, 1/30 within `1 km/h`, max error `19.20 km/h`, sticks at `−4.80 km/h` on 13/15 slow zones |
| "Calibrated ring matches real US-101 Period 3 within 4%" (`−15.96` vs `−15.40 km/h`) | `README.md` (Step 3), `RESULTS.md`, `phase5_trajectories/README.md`, `paper/phantom_jams.tex` (lines 50, 78, 83) | **Wrong** — corrected to `−16.61 ± 0.42` vs `−19.92 ± 1.35 km/h` (**16.65% slower**) |
| "1-lane bottleneck matches US-101 wave speed" (`−12.43` vs `−12.28 km/h`) | `README.md` (Step 4), `RESULTS.md`, `paper/phantom_jams.tex` (line 91), `bottleneck_us101_sanity.py` | **Wrong** — rerun on congested 560 m window: `−16.93 ± 1.76` vs `−20.56 ± 0.94 km/h` |
| 2-lane bottleneck wave speed (`−4.41 km/h` from `measure_waves`) | `phase5e_realistic_bottleneck.py` | **Needs rerun (done)** — v2 exposes dominant *forward* motion (`median +56.74 km/h` full 3 km; `median +17.54 km/h` on 560 m, 11/30 negative), because queue growth is mild (`+0.80 km/h`) |
| `density_sweep.py` wave-speed plot & table (`axhspan(-16.5, -14.5)`) | `phase5_trajectories/density_sweep.py` (line 188), `phase5_trajectories/README.md` | **Wrong (old band)** — density sweep 40–60 rerun in B3 (`−16.07` to `−16.59 km/h`) |
| `demo/ring_road_demo.py` (`−13.69 km/h`) | `demo/outputs/metrics.txt` | **Different estimator** — standalone demo script; not used in headline claims |
| `web/` & `CITATION.cff` | `web/`, `CITATION.cff` | **Unaffected** — no wave-speed match claims |
| `paper/phantom_jams.pdf` | `paper/phantom_jams.pdf` | **Out of date** — `pdflatex` is not installed on this Mac; `.tex` updated and verified by `check_paper_numbers.py` |
| `+74.5 ± 48.5 veh/h` headline, `32.2 → 15.2 km/h` slowdown, `+0.80` queue growth | `open_road_bottleneck_2lane.py`, `phase5f_2lane_robustness.py`, `bottleneck_us101_sanity.py` | **Still true** — zero dependence on `measure_waves` |
| 2.13× → 1.13× open-road amplitude overshoot diagnosis | `open_road_replay.py`, `README.md`, `RESULTS.md`, `paper/phantom_jams.tex` | **Still true** — uses `p90 − p10` speed drop, not wave speed |

---

## 2. Is the `+74.5 ± 48.5 veh/h` Headline Safe?

**Yes.** Tracing the code directly shows zero calls to `measure_waves` in any headline metric: `throughput_veh_h` in `phase5_trajectories/open_road_bottleneck_2lane.py:574` is `det_crossings / (scored_s / 3600.0)` (raw vehicle crossings past `x = 3,500 m`), `peak_upstream_drop_kmh` (`32.2 → 15.2 km/h`, line 589) is `max(p90 − p10)` of raw vehicle speeds across upstream zones, and `queue_growth_560m_kmh` (`+0.80` vs `+0.52` to `+1.21 km/h`, `bottleneck_us101_sanity.py:67`) is the linear slope of cell counts below `40 km/h`.

---

## 3. Old vs New Wave Speeds (Everything Rerun)

| Case | Old `measure_waves` (km/h) | New v2 estimator (km/h) | Notes |
| --- | ---: | ---: | --- |
| I-24 WB `2022-11-29` (all 4 lanes, 2 stretches, 3 grids) | −4.00 to −16.00 | **−18.96 to −21.22** | 3 grids agree within `0.04–0.28 km/h`; `R² = 0.983–1.000` |
| Real US-101 Period 1 (n=5) | −6.05 ± 3.40 | −22.25 ± 2.19 | Light/onset traffic; wide block-bootstrap CIs |
| Real US-101 Period 2 (n=5) | −15.50 ± 1.60 | −19.63 ± 1.19 | Uninterpolated grid, `d in [100, 400] m` |
| **Real US-101 Period 3 (n=5)** | −15.40 ± 1.47 | **−19.92 ± 1.35** | Matches I-24 (`−19.0` to `−21.2 km/h`) |
| Real US-101 all 15 lane-periods | −12.32 ± 2.72 | **−20.56 ± 0.94** | Old `measure_waves` pulled P1 toward zero |
| **Calibrated ring (50 veh/km, 30 seeds)** | −15.96 ± 0.42 | **−16.61 ± 0.42** | **16.65% slower** than real US-101 P3 (4% claim fails) |
| Default ring (50 veh/km, 30 seeds) | −10.92 ± 0.05 | −10.93 ± 0.04 | **45.15% slower** than real US-101 P3 |
| 1-lane High bottleneck (`match_560m`, 30 seeds) | −11.71 ± 0.66 | **−16.93 ± 1.76** | 30/30 negative, median `R² = 0.989` |
| 1-lane High bottleneck (`full_3km`, 30 seeds) | −12.43 ± 0.62 | median −16.98 (mean +114.6 ± 290.9) | 29/30 negative; 1 transient-onset outlier with `R² < 0` skewed the mean |
| 1-lane Medium bottleneck (`match_560m`, 30 seeds) | −9.03 ± 0.99 | −10.20 ± 4.32 (median −14.14) | 27/30 negative; weaker jams |
| 2-lane High bottleneck (`full_3km`, 30 seeds) | −4.41 ± 0.77 | median **+56.74** (5/26 negative) | Forward platoon motion dominates mild queue; old estimator forced negative |
| 2-lane High bottleneck (`match_560m`, 30 seeds) | −4.50 ± 0.71 | median +17.54 (11/30 negative) | Same: no dominant backward jam wave across 560 m |

Synthetic 30-case test (`5 s × 20 m`, `20%` missing, noise `0/2/4 m/s`, fixed slow zone): Phase 2 estimator **1/30** (max err `19.20`), Phase 5 `measure_waves` **9/30** (max err `11.25`), new v2 **30/30** within `1 km/h` (max err **`0.33 km/h`**).

---

## 4. B1 Answer (One Sentence)

**The ~17% gap is real, not a measuring-window artifact:** cutting the 2 km × 3,400 s calibrated ring down to the exact US-101 window (`560 m × 914 s`) moves the wave speed by only **0.01 km/h** (`−16.61 ± 0.42` vs `−16.62 ± 0.49 km/h`, compared with real US-101 Period 3 `−19.92 ± 1.35 km/h`).

---

## 5. B2 Theory & B3 Ablation Table (Ranked by `|Δ wave speed|`)

**B2 exact IDM theory** (`c = −3.6 (L + s0) / T`, with finite-`v0` check from the 2,928 fitted drivers: `T_mean = 1.282 s`, `T_med = 1.166 s`, `s0_mean = 3.121 m`, `s0_med = 2.984 m`, real US-101 car length `4.503 m`, mixed all `4.644 m`):
- Fleet mean ratio (`L = 5.0 m`): **`−22.80 km/h`** (median ratio: `−24.64 km/h`; per-driver median at `v = 0 / 30 / 40 km/h`: `−24.02 / −23.18 / −21.07 km/h`).
- With real US-101 car length (`4.503 m`): **`−21.41 km/h`** (mixed `4.644 m`: `−21.80 km/h`).
- To bring *theory* down from `−22.80` to `−20.0 km/h`: `T` `+14.0%` (`1.282 → 1.462 s`), or `s0` `−32.0%` (`3.121 → 2.123 m`), or `L` `−20.0%` (`5.0 → 4.002 m`).
- **Key puzzle:** Equilibrium theory is *faster* than real US-101 (`−22.8` vs `−19.9 km/h`), yet the simulator runs *slower* (`−16.59 km/h`).

**B3 one-factor-at-a-time ablations** (30 paired seeds, `2 km` ring, `d in [100, 400] m`, uninterpolated grid; baseline `c = −16.59 ± 0.39 km/h`, `p90 − p10` drop = **`63.64 ± 4.36 km/h`**):

| Rank | Change from baseline | Wave speed (km/h) | `Δc` (km/h) | Speed drop (km/h) | `Δ drop` (km/h) |
| ---: | --- | ---: | ---: | ---: | ---: |
| 1 | `homogeneous_median_driver` | **−18.01 ± 0.24** | **−1.42** | **23.99 ± 1.62** | **−39.65** |
| 2 | `car_length_us101_car_mean` (`4.503 m`) | −15.56 ± 0.37 | +1.03 | 65.13 ± 4.45 | +1.49 |
| 3 | `car_length_us101_mixed_all` (`4.644 m`) | −15.87 ± 0.41 | +0.72 | 64.44 ± 4.32 | +0.80 |
| 4 | `T_plus_20pct` | −15.90 ± 0.40 | +0.68 | 39.43 ± 6.84 | −24.21 |
| 5 | `s0_plus_20pct` | −15.96 ± 0.42 | +0.63 | 65.49 ± 2.32 | +1.85 |
| 6 | `density_40` (veh/km) | −16.07 ± 0.36 | +0.52 | 50.76 ± 7.56 | −12.88 |
| 7 | `s0_minus_20pct` | −17.10 ± 0.41 | −0.52 | 48.61 ± 6.24 | −15.03 |
| 8 | `s0_minus_10pct` | −16.92 ± 0.38 | −0.33 | 58.83 ± 5.59 | −4.81 |
| 9 | `s0_plus_10pct` | −16.28 ± 0.40 | +0.31 | 65.53 ± 3.16 | +1.89 |
| 10 | `T_minus_20pct` | −16.40 ± 0.42 | +0.19 | 72.44 ± 1.95 | +8.80 |
| 11 | `density_60` (veh/km) | −16.41 ± 0.41 | +0.18 | 57.52 ± 2.78 | −6.12 |
| 12 | `T_plus_10pct` | −16.41 ± 0.34 | +0.18 | 53.64 ± 6.26 | −10.00 |
| 13 | `density_55` (veh/km) | −16.49 ± 0.40 | +0.10 | 60.65 ± 4.05 | −2.99 |
| 14 | `density_46` (veh/km) | −16.53 ± 0.48 | +0.06 | 60.07 ± 5.88 | −3.57 |
| 15 | `T_minus_10pct` | −16.55 ± 0.41 | +0.04 | 69.21 ± 2.86 | +5.57 |

Closed loop vs open road (from A2): the congested 560 m window of the 1-lane open-road bottleneck gives `−16.93 ± 1.76 km/h`, almost identical to the ring (`−16.61 ± 0.42`). So the ring causes the **depth** overshoot (`2.13× → 1.13×`), not the wave-speed gap.

**B4 identifiability:** Across the 2,928 fitted drivers, `corr(T, s0) = −0.247`, `49.4%` of `s0` values sit at bounds (`26.7%` at `0.5 m`, `22.7%` at `6.0 m`), and implied per-driver wave speeds span **`−69.22` (p10) to `−10.36 km/h` (p90)**. On 40 real US-101 pairs, **15 / 48** `(T, s0)` grid points fit spacing RMSE within 5% of optimal (`5.369 m`) while spanning **`−34.0` to `−13.2 km/h`**. Spacing RMSE alone cannot pin down wave speed.

---

## 6. Most Likely Reason & Confidence

The simulator runs **~17% slower than real waves** and **~6 km/h slower than its own equilibrium theory** because **driver heterogeneity and unidentifiable `(T, s0)` draws create unstable, deep, slow-discharging jams** — not because of window size or car length. Evidence: (1) switching `s0 −20%` moves waves *faster* (`−17.10`) and shallower (`48.6`), while `T −20%` moves them *slower* (`−16.40`) and deeper (`72.4`) — the *opposite* sign of equilibrium `−(L + s0)/T`; (2) switching to one identical median driver jumps speed to `−18.01 km/h` and cuts drop from `63.6` to `24.0 km/h`; and (3) real car length (`4.50 m`) pushes speed the *wrong* way (`−15.56 km/h`).

**Confidence:** **High** that window size (`B1`) and car length (`B3`) do not cause the deficit; **Medium-High** that heterogeneous non-equilibrium jam discharge (with bound-pinned `(T, s0)`) is the dominant cause. We did not separately ablate `a_max`, `b`, or `apply_safety_shield`, so their exact share remains open.

---

## 7. One-Page Recalibration Plan (Do Not Apply Yet)

1. **What to fit and on which data:**
   - Replace independent per-driver unconstrained `(T, s0)` fits with a **constrained joint calibration**: fix realistic car length (`4.50 m` passenger car or real class mix from US-101/I-24), regularize `s0` toward realistic standstill spacing (`~2.0 m` prior instead of letting 49.4% hit `0.5 / 6.0 m`), and jointly optimize spacing RMSE **plus** macroscopic congested wave speed (with `estimate_wave_speed_integer_lag`) and open-road speed-drop amplitude.
   - Use **NGSIM US-101 Periods 1–2** (training) plus only the pre-declared calibration days from I-24 (in Milestone 2) for any macroscopic fit.
   - Separately ablate `apply_safety_shield`, `a_max`, and `b` before changing driver parameters, to separate shield braking from IDM dynamics.
2. **Untouched held-out test data:**
   - Keep **NGSIM US-101 Period 3** completely untouched for final US-101 validation.
   - Keep **all held-out I-24 days** (and **Nov 29, 2022** until calibration is frozen!) completely untouched for final cross-corridor testing.
3. **Pre-registered pass/fail rule (decided in advance):**
   - **Wave speed (open-road/matched 560 m, unbiased v2 estimator):** mean within **±10%** of held-out real US-101 Period 3 (`[−17.9, −21.9 km/h]`) AND held-out I-24 wave speed, with overlapping 95% CIs.
   - **Slowdown depth (`p90 − p10`, open-road replay):** within **±20%** of real follower chains (`0.8×–1.2×` ratio), without worsening the 2.13× ring depth (must be ≤ baseline on the ring too).
   - **Spacing accuracy:** hold-out US-101 spacing RMSE must remain at least **15% better** than old defaults (currently `−20.7%`).
   - **Safety:** **0 collisions** across all seeds.
4. **What would need rerunning & rough runtime on this Mac:**
   - `calibrate_idm.py` (~2–4 min), `wave_validation.py` (~3 min), `open_road_replay.py` (~2 min), `open_road_bottleneck.py` & `bottleneck_us101_sanity.py` (~5–8 min), `phase5e_*` (~10–15 min), `phase5f_2lane_robustness.py` & `phase5f_phase4_30seed.py` (~10–15 min), total **~35–50 minutes**.

---

## 8. Tests, Disk, Commits & Push

Updated in Part A5 right after running final tests, commits, and push (see final message).

---

## 9. Surprises & Skipped Items

- **Surprise 1:** Real US-101 Period 3 (`−19.92 km/h`) and real I-24 (`−19.0` to `−21.2 km/h`) actually **agree closely** — it was `measure_waves()` that hid that by pulling both down to `−15.25 / −16.0 km/h`.
- **Surprise 2:** In `B3`, `T −20%` and `s0 +20%` moved wave speed **opposite** to equilibrium theory `−(L + s0)/T`, proving heterogeneous non-equilibrium jam discharge controls the ring wave speed.
- **Surprise 3:** On the 2-lane bottleneck, the unbiased estimator reports **forward** motion (`median +56.74 km/h` over 3 km), showing no strong backward jam wave spans the corridor (the old estimator forced negative speeds).
- **Surprise 4:** The Phase 2 estimator (`estimate_backward_wave_speed_kmh`) is even more biased than `measure_waves` (`1/30` within `1 km/h`, max error `19.20 km/h`).
- **Skipped:** Rebuilding `paper/phantom_jams.pdf` (`pdflatex` is not installed on this Mac — did not install it per rules; `.tex` is updated and `check_paper_numbers.py` passes). Also did not ablate `a_max`, `b`, or `apply_safety_shield` separately in `B3` (outside requested list; flagged in the recalibration plan).
