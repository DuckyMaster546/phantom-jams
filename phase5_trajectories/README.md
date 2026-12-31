# Phase 5 — real trajectory data (Milestone 1: data loader)

> Wave speeds from the old measure_waves() tool on this page are superseded. See ../docs/WAVE_SPEED_CORRECTION.md.

This folder loads the public NGSIM US-101 vehicle trajectories so later
milestones can calibrate the human-driver model on real car-following.

## Data source and license

- Dataset: U.S. DOT / FHWA, "Next Generation Simulation (NGSIM) Vehicle
  Trajectories and Supporting Data", data.transportation.gov dataset
  `8ect-6jqj`.
- Filter: `location = 'us-101'` only (southbound US-101, Los Angeles,
  June 15, 2005, mainline lanes 1-5, three recording periods).
- License listed on the dataset page: Creative Commons
  Attribution-ShareAlike 3.0 Unported (CC BY-SA 3.0).
- Recommended citation from the dataset metadata: "U.S. Department of
  Transportation Federal Highway Administration. (2016). Next Generation
  Simulation (NGSIM) Vehicle Trajectories and Supporting Data. [Dataset].
  Provided by ITS DataHub through Data.transportation.gov."
  DOI: 10.21949/1504477.
- Raw trajectories are **not** committed. `data/` is git-ignored. Only the
  download script, checksums, a small summary JSON, and one figure are in git.

## Download

```bash
python phase5_trajectories/download_ngsim.py
python phase5_trajectories/download_ngsim.py --verify
```

The script writes `data/raw/ngsim_us101.csv` and checks its SHA-256 and row
count against `checksums.json`. A mismatch exits with status 1.

The export contains exact duplicate rows. The loader drops them and records
both counts in `results/ngsim_us101_summary.json`.

Vehicle IDs restart in each recording period, and the dataset metadata says
repeats are not the same vehicle. Trajectories are therefore keyed by
`(period, vehicle_id)`. The period is recovered from
`global_time - 100 * frame_id`, which is constant within a period.

## Loader, units, smoothing

```bash
python phase5_trajectories/loader.py
```

- Units: feet to metres (× 0.3048), ft/s to m/s, ft/s² to m/s², milliseconds
  to seconds.
- Smoothing: symmetric exponential moving average (sEMA) of Thiemann,
  Treiber and Kesting (2008), "Estimating Acceleration and Lane-Changing
  Dynamics from Next Generation Simulation Trajectory Data",
  Transportation Research Record 2088, doi:10.3141/2088-10
  (arXiv:0804.0108). Applied to longitudinal position `Local_Y`, with
  smoothing width T = 1.0 s.
- Boundary handling: Thiemann et al. shrink the window near trajectory ends,
  which leaves endpoints unsmoothed. This loader pads both ends by odd
  reflection so the window stays full and symmetric. Constant-speed motion is
  unchanged; constant acceleration is slightly bent within about 3 s of each
  end.
- Speed and acceleration are central differences of the smoothed position, so
  position, speed and acceleration stay consistent. The published `v_Acc`
  column is bounded and is not used as the raw acceleration.
- Leader-follower pairs: same mainline lane (1-5), same leader from the NGSIM
  `preceding` field, consecutive 0.1 s frames, no lane change, positive
  bumper-to-bumper gap, both vehicles passenger cars (`v_Class` = 2), at least
  150 frames. 150 frames at 10 Hz span 14.9 s from the first sample to the
  last.

Outputs:

- `results/ngsim_us101_summary.json`
- `figures/ngsim_smoothing_before_after.png`

## I-24 MOTION access

Access to I-24 MOTION (https://i24motion.org) has been approved for the
repository owner. Milestone 1 of Phase 6 lives in `phase6_i24/`: it streams
westbound I-24 MOTION v1.x trajectories directly from the per-day zip archive
into a local Parquet cache outside the repo, audits track quality and camera
gaps, builds Edie space-time speed fields, and runs `measure_waves()` unmodified.
See [`docs/DATA_SOURCES.md`](../docs/DATA_SOURCES.md) for data use terms and
the required Gloudemans et al. (2023) citation.

Note: the CIRCLES 100-CAV experiment on I-24 took place November 14–18, 2022,
before the released November 21–December 2, 2022 dataset window.

---

## Smoothing sensitivity, gap sanity, and vehicle classes (Part 1 follow-up)

```bash
python phase5_trajectories/smoothing_check.py
```

Writes `results/ngsim_smoothing_sensitivity.json` and `figures/ngsim_smoothing_sensitivity.png`.

### Over-smoothing check (`T = 0.5, 1.0, 1.5 s`)

| Smoothing width `T` | `|a|` p50 | `|a|` p95 | `|a|` p99 | `|a|` p99.9 | Min `a` (m/s²) | Max `a` (m/s²) | Stop-and-go speed drop (median, km/h) | Mainline speed p95−p05 (km/h) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `0.5 s` | 0.38 | 1.48 | 2.15 | 3.48 | −26.61 | +15.85 | 47.0 | 51.6 |
| **`1.0 s` (chosen)** | **0.33** | **1.12** | **1.59** | **2.25** | **−9.16** | **+6.34** | **45.4** | **50.9** |
| `1.5 s` | 0.29 | 0.96 | 1.34 | 1.83 | −4.94 | +3.59 | 44.0 | 50.2 |

Why `T = 1.0 s`: `T = 0.5 s` still passes unphysical camera-tracking spikes (−26.6 and +15.8 m/s²), whereas `T = 1.5 s` visibly blunts hard braking (`p99.9 |a| = 1.83 m/s²`). `T = 1.0 s` removes the tracking spikes (0.0038% of frames above 4 m/s²) while keeping stop-and-go speed-drop amplitude within 1.5 km/h (3.2%) of `T = 0.5 s`. Calibration also fits closed-loop **spacing** (position), not acceleration.

### Vehicle class and post-smoothing gap sanity

- All-class mainline pairs (≥ 150 frames, positive raw gap): **7,429**
- Passenger cars only (`v_Class == 2` for both vehicles): **7,043** (excluded **386** non-car/mixed pairs: 334 truck-involved, 54 motorcycle-involved, with 2 motorcycle-truck overlap)
- Post-smoothing gap check on the 7,043 cars-only pairs (`T = 1.0 s`): **18** pairs had smoothed `min_gap <= 0 m` (worst: −1.62 m) and **148** pairs (including those 18) had smoothed `min_gap < 1.0 m`. All 148 are dropped before calibration, leaving **6,895 clean cars-only pairs** (5,539 unique followers, all with `min_gap >= 1.0 m`).

---

## Milestone 2: Closed-loop IDM calibration

```bash
python phase5_trajectories/calibrate_idm.py
```

Writes `results/phase5/idm_calibrated.json` and `figures/idm_calibration_fit.png`.

### Method

- **Model**: Exact zero-delay Intelligent Driver Model (`delta = 4.0`, `safe_gap = max(gap, 0.25)`, `a` clipped to `[-6.0, 2.5]` m/s², trapezoidal position update at `dt = 0.1 s`) matching `phase2_sim/highway_env.py`. Inspection of Phases 2–4 confirmed human drivers in the simulator run zero-delay IDM (only Cloud Look-Ahead AVs have a telemetry delay `tau_cloud_s`). Adding a 0.2 s or 0.5 s reaction delay slightly worsened hold-out spacing RMSE (6.91 → 6.94 → 7.01 m) and speed RMSE (0.766 → 0.779 → 0.807 m/s).
- **Objective**: Simulate each follower closed-loop behind its real smoothed leader from initial `(y0, v0)` and minimize bumper-to-bumper **spacing RMSE** using `scipy.optimize.least_squares` (`method="trf"`, fixed seed 42).
- **Bounds**: `v0 in [15.0, 40.0]` m/s, `T in [0.3, 3.0]` s, `s0 in [0.5, 6.0]` m, `a_max in [0.3, 3.5]` m/s², `b in [0.5, 4.5]` m/s².
- **Zero-leakage splits**:
  - **Primary (70/30 by follower vehicle)**: 5,539 unique followers split 70/30 (seed 42); any training pair whose leader is a test-set follower is dropped (1,358 cross-boundary pairs dropped), guaranteeing **0** test followers appear in training as either follower or leader (3,464 train pairs across 2,928 drivers; 2,073 test pairs).
  - **Secondary (time split)**: Periods 1–2 (7:50–8:20 AM, 4,583 pairs) train vs Period 3 (8:20–8:35 AM, 2,312 pairs) test.

### Parameter identifiability and fitted distribution

In the 5-parameter free fit, `v0` piled up at its bounds in **52.7%** of drivers (18.8% at 15 m/s, 33.9% at 40 m/s) because congested US-101 traffic rarely reaches free-flow speed. Fixing `v0 = 30.0 m/s` (108 km/h, matching US-101's 65 mph speed limit and `highway_env.py`) improved hold-out spacing RMSE (6.95 → 6.91 m) and avoids presenting an unmeasured `v0` as calibrated. Even with `v0` fixed, both `s0` (49.5% at bounds) and `b` (60.5% at bounds) are also **weakly identified** on congested 15–60 s runs, whereas `T` (7.2% at bounds) and `a_max` (14.1% at bounds) are well identified. The simulator samples whole per-driver `(v0, T, s0, a_max, b)` vectors from the fitted empirical bank so parameter correlations (such as `T` vs `s0`) are preserved.

| Parameter | Old default (`highway_env.py`) | Calibrated median (fixed `v0`) | Calibrated IQR (25th–75th) | % at bounds (lo / hi) | Notes |
|---|---:|---:|---:|---:|---|
| `v0` (m/s) | 30.0 ± 2.0 | 30.0 (fixed) | — | 52.7% in free fit (18.8 / 33.9) | **Weakly identified** in congestion; fixed at 30.0 m/s |
| `T` (s) | 1.00 ± 0.12 | **1.17** | 0.79 – 1.64 | 7.2% (4.2 / 3.0) | Well identified |
| `s0` (m) | 2.00 (const) | **2.98** | 0.50 – 5.80 | 49.5% (26.7 / 22.8) | **Weakly identified**; trades off with `T` (`r = -0.247`, Spearman `ρ = -0.274`) |
| `a_max` (m/s²) | 0.65 ± 0.08 | **1.00** | 0.61 – 1.62 | 14.1% (6.4 / 7.7) | Higher than hand-picked 0.65 default |
| `b` (m/s²) | 1.60 ± 0.15 | **0.95** | 0.50 – 4.12 | 60.5% (37.2 / 23.2) | **Weakly identified** on gentle-braking runs |

### Hold-out accuracy (closed-loop replay, 0 negative-gap pairs)

| Split | Model | Pooled spacing RMSE (m) | Median pair spacing RMSE (m) | Pooled speed RMSE (m/s) |
|---|---|---:|---:|---:|
| **70/30 vehicle split** (2,073 pairs) | Old defaults (mean) | 8.71 | 5.12 | 0.974 |
| **70/30 vehicle split** (2,073 pairs) | **Calibrated median** | **6.91 (−20.7%)** | **4.38 (−14.5%)** | **0.766 (−21.3%)** |
| **Time split P1–2 → P3** (2,312 pairs) | Old defaults (mean) | 8.17 | 4.76 | 0.979 |
| **Time split P1–2 → P3** (2,312 pairs) | **Calibrated median** | **6.32 (−22.6%)** | **4.08 (−14.2%)** | **0.765 (−21.9%)** |

### 50 veh/km loop honesty check

Running 10 seeds (42–51) on the all-human 100-car / 2000 m loop with drivers drawn from the calibrated empirical bank (`--driver-params calibrated`) vs old defaults:

- **Old defaults**: mean speed 27.65 km/h, speed std **30.55 km/h**, 363.7 hard brakes, backward waves in **10/10** seeds (−13.7 km/h).
- **Calibrated drivers**: mean speed 31.16 km/h, speed std **9.53 km/h**, 56.4 hard brakes, backward waves in **4/10** seeds (−16.8 km/h), 0 collisions.

Real US-101 drivers have higher median `a_max` (1.00 vs 0.65 m/s²) and longer `T` (1.17 vs 1.00 s), which makes the ring road substantially more stable at 50 veh/km. This is reported as an honest finding and not tuned away; Milestone 3 (wave validation) will compare real US-101 waves directly against both driver sets.

### Using calibrated drivers in the simulators

All Phase 2–4 benchmark runners keep `--driver-params default` as the default and support `--driver-params calibrated` (sampling per-driver parameter vectors from `results/phase5/idm_calibrated.json`):

```bash
python phase2_sim/run_phase2.py --driver-params calibrated --fast
python phase3_resilient/run_benchmarks.py --driver-params calibrated --seeds 5
python phase3_adversarial/run_adversarial.py --driver-params calibrated --seeds 5
python phase4_multilane/run_benchmarks.py --driver-params calibrated --seeds 42 43
```

---

## Milestone 3A: Wave validation (Real US-101 vs Default Sim vs Calibrated Sim)

```bash
python phase5_trajectories/wave_validation.py
```

Writes `results/phase5/wave_validation.json`, `results/phase5/wave_validation.csv`, and `figures/wave_validation_spacetime.png`.

### Method (one shared measurement function)

Both real highway trajectories (smoothed at `T = 1.0 s`) and simulated 10 Hz trajectories are binned onto the **exact same** 2D space-time speed grid (`dt = 1.0 s`, `dx = 10.0 m`) and passed to the same `measure_waves()` function in `phase5_trajectories/wave_validation.py`:

- **Backward wave propagation speed (km/h, negative = upstream)**: multi-lag spatial cross-correlation of detrended speed anomalies over lags `10, 15, 20, 25, 30 s`, searching `-35` to `-3 km/h` at `0.25 km/h` resolution via continuous linear interpolation (periodic wrap on the ring road; valid interior overlap on the open US-101 section).
- **Oscillation period (s), diagnostic only**: detrended temporal autocorrelation of each fixed-position speed series, averaged across positions (weighted by variance). The period is the lag of the first prominent positive peak after the first zero-crossing, refined with parabolic interpolation, so it does not snap to FFT bins. PR #21 used an unpadded periodogram on a 400 s window, which can only land on 400, 200, 133… s, so every simulated run read 200 s. Simulated runs are now 3,600 s long (200 s warmup, **3,400 s scored**). Each period is reported with its cycle count `n_cycles = scored window / period`; estimates with **fewer than 3 cycles are flagged low-confidence (\*)**. On the 2,000 m closed ring the period equals the ring lap time `L / |c|` divided by the number of jams on the ring (for example one jam at −11 km/h takes 2.0 / 11 × 3600 ≈ 655 s, two jams take about 327 s). **The ring period is a closed-loop geometry effect and says nothing about open-highway periodicity, so period is never used to claim that real and simulated waves match or do not match.**
- **Speed-drop amplitude (km/h)**: `p90 − p10` of the space-time speed grid, alongside grid mean speed, speed std, and jam fraction (`%` of cells `< 20 km/h`).
- **Geometry caveat**: The simulator runs a `2,000 m` closed 1-lane loop with no merges or lane changes, whereas NGSIM US-101 is a `640 m` open 5-lane freeway section with active weaving and ramps. Open-road platoon replay (Part 3C) removes the ring geometry.
- **I-24 MOTION status**: Blocked pending the repository owner creating an account and accepting the data-use agreement at `i24motion.org` (no account was created). `evaluate_open_corridor_dataframe()` is ready for I-24 trajectories to slot in later.

### Two metric families (kept separate on purpose)

- **Space-time grid metrics** (grid mean speed, speed std, speed drop, jam fraction, wave speed): computed with the same grid method on real US-101 and on the simulator. The real-vs-sim table below uses only these, so both sides are measured the same way.
- **Vehicle-weighted simulator metrics** (`SimResult.mean_speed_kmh`, `SimResult.speed_std_kmh`, `hard_brake_events` from `phase2_sim/highway_env.py`): averaged over cars, on the canonical benchmark window (420 s run, scored `t` in [200, 420] s). Used for sim-only tables (density sweep, benchmarks, the PR #20 jam check).

**Why the 50 veh/km numbers differed between PR #20 and PR #21:** PR #21's tables showed the space-time grid mean speed, while PR #20 showed the vehicle-weighted `SimResult` mean speed. In stop-and-go traffic cars spend more time inside the slow jams, so the vehicle average (27.65 km/h for old defaults, seeds 42–51) is much lower than the average over road cells (52.1 km/h). Hard brakes differed because they are counted over the scored window: PR #20 scored 220 s (`t` in [200, 420] s) and PR #21 scored 400 s (`t` in [200, 600] s), and calibrated drivers brake hard much more often later in the run. With the canonical window, the new scripts reproduce PR #20 exactly on seeds 42–51: old defaults 27.65 km/h and 363.7 hard brakes, calibrated 31.16 km/h and 57.2 hard brakes. (The committed PR #20 JSON lists 56.4 calibrated hard brakes; rerunning `calibrate_idm.py`'s own check on the committed fitted drivers gives 57.2.)

### Real US-101 vs Simulator wave table (space-time grid metrics; 30 paired seeds 42–71; sim: 3,600 s runs, `t` in [200, 3,600] s scored)

> **Correction (Phase 6, Milestone 1B — wave-speed column *superseded*):** The `Wave speed` column below was produced by the biased `measure_waves()` estimator (9/30 within `1 km/h` on synthetic tests; max error `11.25 km/h`). The unbiased integer-lag estimator (`phase6_i24/wave_estimator.py`; 30/30 within `1 km/h`, max error `0.33 km/h`) gives: real US-101 Period 3 **`−19.92 ± 1.35 km/h`**, real US-101 all 15 lane-periods **`−20.56 ± 0.94 km/h`**, calibrated sim (50 veh/km) **`−16.61 ± 0.42 km/h`** (**16.65% slower** — the 4% match does not hold), and default sim (50 veh/km) **`−10.93 ± 0.04 km/h`** (45.15% slower). See [`docs/WAVE_SPEED_CORRECTION.md`](../docs/WAVE_SPEED_CORRECTION.md). The old values below are kept only to reproduce Phase 5.

| Source | Density (veh/km) | Grid mean speed (km/h) | Speed std (km/h) | Speed drop p90−p10 (km/h) | Jam `<20 km/h` (%) | Waves detected | Wave speed (km/h, mean ± 95% CI) | Period, diagnostic (s, mean ± 95% CI) | Cycles (mean ± 95% CI) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Real US-101 Period 1 (7:50–8:05, 5 lanes) | 40.5 | 44.9 | 14.0 | 35.6 | 5.9% | 100.0% | −6.0 ± 3.4 | 365 ± 221 \* | 3.2 ± 2.9 |
| Real US-101 Period 2 (8:05–8:20, 5 lanes) | 46.5 | 36.1 | 13.2 | 34.4 | 13.0% | 100.0% | **−15.5 ± 1.6** | 366 ± 16 \* | 2.5 ± 0.1 |
| **Real US-101 Period 3 (8:20–8:35, 5 lanes)** | **50.4** | **31.3** | **11.7** | **30.6** | **18.2%** | **100.0%** | **−15.4 ± 1.5** | 260 ± 145 | 4.1 ± 2.0 |
| Real US-101 All (15 lane-periods) | 45.8 | 37.4 | 13.0 | 33.5 | 12.4% | 100.0% | −12.3 ± 2.7 | 330 ± 69 \* | 3.3 ± 0.9 |
| Real I-24 MOTION | — | — | — | — | — | — | *Blocked pending owner account / DUA (`i24motion.org`)* | — | — |
| Sim — Old default (46 veh/km, US-101 avg) | 46.0 | 57.7 | 33.7 | 92.6 | 20.8% | 100.0% | −11.0 ± 0.1 | 646 ± 26 | 5.4 ± 0.5 |
| Sim — Calibrated US-101 (46 veh/km, US-101 avg) | 46.0 | 42.4 | 21.5 | 61.4 | 17.0% | 100.0% | −16.0 ± 0.5 | 431 ± 18 | 8.0 ± 0.5 |
| Sim — Old default (50 veh/km, Period 3 / benchmark) | 50.0 | 53.4 | 33.7 | 89.9 | 24.1% | 100.0% | −10.9 ± 0.1 | 614 ± 45 | 5.9 ± 0.8 |
| **Sim — Calibrated US-101 (50 veh/km, Period 3 / benchmark)** | **50.0** | **39.5** | **22.9** | **65.2** | **22.0%** | **100.0%** | **−16.0 ± 0.4** | 438 ± 12 | 7.8 ± 0.2 |

\* = low-confidence period: more than half of the lane-periods (or seeds) have fewer than 3 cycles. Real US-101 windows are about 870–920 s long. Period is diagnostic only (see Method).

**Period diagnostic vs ring lap time:** at 50 veh/km the old defaults have a median period of 659 s and a ring lap time `L / |c|` of about 660 s (one jam on the ring); a few seeds show about 330 s or 260 s (two or more jams). Calibrated drivers have a median period of 444 s and a lap time of about 453 s. This is why the simulated period tracks the ring size and wave speed rather than anything about US-101.

**Plain-English verdict (long runs):** Only wave speed, speed-drop amplitude and speed std are compared. **Calibrated US-101 drivers are still closer to real US-101 than the old defaults, but once the runs are long enough for the calibrated jams to fully grow, they no longer match real wave amplitude.** At 50 veh/km, calibrated backward wave speed is −16.0 km/h vs −15.4 km/h in real Period 3, but the speed drop is 65.2 vs 30.6 km/h (about 2× too large) and speed std is 22.9 vs 11.7 km/h (about 2× too large). Old defaults are further off: −10.9 km/h, 89.9 km/h drop, std 33.7 km/h. The share of cells below 20 km/h is 22.0% for calibrated drivers vs 18.2% in real Period 3 (24.1% for defaults).

**Why this differs from PR #21:** PR #21 scored only `t` in [200, 600] s. Recomputed on that same early window, the new code gives the PR #21 numbers exactly: calibrated at 50 veh/km wave speed −15.3 km/h, speed drop 30.5 km/h, speed std 11.2 km/h, jam fraction 10.3%. In the longer runs, calibrated waves keep growing until roughly `t` = 1,200 s and then stay strong (for seed 42 at 50 veh/km, speed drop 20.0 km/h in [200, 600] s, 29.8 in [200, 1,200] s, 71.8 in [1,200, 2,200] s, 73.0 in [2,200, 3,600] s). So the close amplitude match in PR #21 was measured before the calibrated jams had fully developed. The old early-window numbers are kept in `early_window_400s` in the JSON.

| Sim, 50 veh/km | Window | Wave speed (km/h) | Speed drop (km/h) | Speed std (km/h) | Jam `<20 km/h` (%) |
|---|---|---:|---:|---:|---:|
| Real US-101 Period 3 | ~914 s | −15.4 | 30.6 | 11.7 | 18.2% |
| Old default | early [200, 600] s (PR #21) | −11.0 | 88.6 | 31.9 | 21.9% |
| Old default | long [200, 3,600] s | −10.9 | 89.9 | 33.7 | 24.1% |
| Calibrated | early [200, 600] s (PR #21) | −15.3 | 30.5 | 11.2 | 10.3% |
| Calibrated | long [200, 3,600] s | −16.0 | 65.2 | 22.9 | 22.0% |

![Real US-101 vs Default Sim vs Calibrated Sim space-time speed field](figures/wave_validation_spacetime.png)

The simulated panels show a 400 s slice from the middle of the long run (`t` = 1,700–2,100 s); the numbers in each panel are full-window metrics.

---

## Milestone 3B: All-human density sweep (40–80 veh/km, 30 paired seeds)

```bash
python phase5_trajectories/density_sweep.py
```

Writes `results/phase5/density_sweep.json`, `results/phase5/density_sweep.csv`, and `figures/density_sweep.png`. All runs had **0 collisions**. Vehicle mean speed, vehicle speed std and hard brakes are the vehicle-weighted `SimResult` metrics on the canonical window (420 s run, scored `t` in [200, 420] s). Wave metrics are space-time grid metrics over the long window `t` in [200, 3,600] s.

| Driver set | Density (veh/km) | Vehicle mean speed (km/h) | Vehicle speed std (km/h) | Hard brakes / run (canonical) | Grid speed std (km/h) | Speed drop p90−p10 (km/h) | Jam `<20 km/h` (%) | Waves detected | Wave speed (km/h, mean ± 95% CI) | Period, diagnostic (s) | Cycles |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Old default | 40 | 52.9 | 21.1 | 140.0 | 31.8 | 92.9 | 15.8% | 100.0% | −11.0 ± 0.1 | 642 | 5.5 |
| Old default | 50 | 27.3 | 29.9 | 460.0 | 33.7 | 89.9 | 24.1% | 100.0% | −10.9 ± 0.1 | 614 | 5.9 |
| Old default | 60 | 17.6 | 24.9 | 661.3 | 30.9 | 81.6 | 32.0% | 100.0% | −10.9 ± 0.1 | 606 | 6.0 |
| Old default | 70 | 12.9 | 19.9 | 874.3 | 25.6 | 68.1 | 40.6% | 100.0% | −10.9 ± 0.0 | 489 | 8.9 |
| Old default | 80 | 9.9 | 15.5 | 1,091.3 | 20.2 | 52.5 | 50.7% | 100.0% | −11.0 ± 0.0 | 313 | 13.3 |
| Calibrated US-101 | 40 | 44.1 | 7.8 | 7.8 | 17.6 | 47.7 | 9.1% | 96.7% | −15.7 ± 0.4 | 448 | 7.6 |
| **Calibrated US-101** | **50** | **30.9** | **9.1** | **58.6** | **22.9** | **65.2** | **22.0%** | **100.0%** | **−16.0 ± 0.4** | 438 | 7.8 |
| Calibrated US-101 | 60 | 21.0 | 10.9 | 533.1 | 21.6 | 59.1 | 36.2% | 100.0% | −15.9 ± 0.4 | 405 | 9.0 |
| Calibrated US-101 | 70 | 14.1 | 11.1 | 1,610.1 | 18.0 | 47.4 | 49.0% | 100.0% | −15.8 ± 0.4 | 310 | 13.5 |
| Calibrated US-101 | 80 | 9.5 | 9.9 | 3,391.8 | 13.6 | 34.9 | 64.9% | 100.0% | −15.7 ± 0.4 | 247 | 17.9 |

No density-sweep period is low-confidence (all have at least 3 cycles on average).

**Calibrated jam density for Part 3D:** the rule is unchanged from PR #21 (waves detected in at least 95% of seeds, grid speed std at least 10 km/h, jam fraction at least 15%). On the **long window the lowest qualifying density is 50 veh/km** (100% of seeds with waves, grid speed std 22.9 km/h, jam fraction 22.0%). On the **early window [200, 600] s it is still 60 veh/km** (at 50 veh/km the early jam fraction is only 10.3%). Because the standard benchmark runs are 420 s long, and because the review asked for both, **Part 3D should run both 50 and 60 veh/km** (for the 3-lane test: 300 and 360 cars on the 2 km road).

![Phase 5 density sweep 40-80 veh/km](figures/density_sweep.png)


---

## Milestone 3C: Open-road platoon replay

```bash
python phase5_trajectories/open_road_replay.py
```

Writes `results/phase5/open_road_replay.json`, `results/phase5/open_road_replay.csv`, and `figures/open_road_replay.png`.

**Question:** on a straight open road (no ring, no wrap-around), do 1 or 2 self-driving cars calm down the stop-and-go waves made by a real US-101 leader?

### Setup

- **Leader (car 0):** a real NGSIM US-101 passenger car, replayed exactly from its smoothed trajectory (sEMA, T = 1.0 s, from `loader.py`) at 10 Hz. The leader is not simulated.
- **Followers (cars 1–20):** 20 simulated cars behind the leader. Human followers use the same zero-delay IDM as `phase2_sim/highway_env.py`, with whole per-driver `(v0, T, s0, a_max, b)` rows drawn from the calibrated bank `results/phase5/idm_calibrated.json` (`v0` = 30 m/s), the same small acceleration noise (0.08 m/s²), and the same safety shield. Gaps are plain front-to-back distances; nothing wraps around, and there is no traffic ahead of the leader.
- **Start (pre-roll):** before `t = 0`, the leader drives for 10 s at its constant starting speed. All 20 followers, including the cars that later become AVs, drive as calibrated humans and start at each driver's IDM equilibrium gap for that speed. With noise off, the pre-roll stays exactly at equilibrium. With noise on, follower speeds at `t = 0` are within 0.28 m/s of the starting speed. AV controllers switch on at `t = 0`, and only `t >= 0` is scored.
- **AV placement:** 1 AV (5%) sits in slot 5, so 15 followers are behind it. 2 AVs (10%) sit in slots 5 and 12, so 8 followers are behind the last AV. Slot 1 is the car directly behind the leader.
- **Controllers:** FollowerStopper, Cloud Look-Ahead (no delay, `tau = 0 s`, and the Phase 3 default delay, `tau = 2 s`), and Resilient Cloud (`tau = 2 s`). They call the same controller code as `phase2_sim/controllers.py` and `phase3_resilient/controllers.py`, with the same 25 s local reference-speed EMA and the same 250–550 m look-ahead window. On the open road the reference-speed clip uses the desired speed of 30 m/s instead of a ring equilibrium speed, and it never binds here.
- **Runs:** 10 leaders × 10 paired driver draws = 100 replays per condition, 900 replays in total. The same seed gives the same 20 drivers in every condition.

### Leader selection rule

Passenger cars (`v_Class` = 2) only. Each trajectory is split into runs that stay in one mainline lane (1–5) with consecutive 0.1 s frames, so there are no lane changes and no time gaps. A run is eligible if it is in period 2 or 3, lasts at least 50 s, drops below 15 km/h, has a speed swing (max − min) of at least 35 km/h, has no NaNs, and has smoothed acceleration within ±4 m/s². For each of the 10 (period, lane) pairs, the eligible run with the largest speed swing is chosen (ties: longer run, then lower vehicle id, then earlier start). A vehicle is used at most once. There were 1,934 eligible runs.

| Period | Vehicle | Lane | Duration (s) | Min speed (km/h) | Max speed (km/h) | Speed swing (km/h) | Speed std (km/h) | Min accel (m/s²) | Max accel (m/s²) |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 2 | 5 | 1 | 84.5 | 0.0 | 70.8 | 70.8 | 21.1 | −1.96 | 2.02 |
| 2 | 4 | 2 | 65.0 | 7.3 | 70.4 | 63.1 | 19.5 | −1.25 | 1.23 |
| 2 | 961 | 3 | 64.2 | 1.1 | 63.7 | 62.6 | 18.8 | −2.75 | 1.85 |
| 2 | 1824 | 4 | 97.6 | 0.0 | 59.1 | 59.1 | 14.6 | −1.37 | 1.86 |
| 2 | 958 | 5 | 66.1 | 2.0 | 69.1 | 67.0 | 16.8 | −1.01 | 1.67 |
| 3 | 357 | 1 | 94.4 | 0.0 | 68.2 | 68.2 | 16.9 | −2.53 | 1.69 |
| 3 | 313 | 2 | 76.8 | 0.0 | 63.7 | 63.7 | 17.8 | −2.77 | 1.90 |
| 3 | 378 | 3 | 84.7 | 0.8 | 63.5 | 62.7 | 15.1 | −1.36 | 1.15 |
| 3 | 448 | 4 | 81.7 | 3.9 | 63.0 | 59.1 | 18.4 | −1.41 | 1.34 |
| 3 | 278 | 5 | 88.4 | 1.2 | 66.4 | 65.2 | 15.4 | −1.36 | 1.73 |

All 10 leaders have realistic speeds and accelerations and no NaNs.

### Metrics

- **Oscillation reaching the tail:** speed std of the last 5 cars (cars 16–20) divided by the leader's speed std. Also reported: last car only (car 20).
- **Speed-drop ratio:** speed drop (p90 − p10, same definition as wave validation) of car 20 divided by the leader's speed drop.
- **Platoon mean speed std:** average speed std over the 20 followers.
- **Hard brakes:** counted the same way as `highway_env.py`, one event each time a follower's acceleration drops below −2.0 m/s².
- **Collisions** and **minimum gap** are safety checks.

Means and 95% CIs are across the 10 leaders, after averaging the 10 paired draws within each leader.

### Results (100 replays per row)

| Condition | Tail oscillation ratio (last 5 cars) | Tail oscillation ratio (car 20) | Speed-drop ratio (car 20) | Car 20 speed std (km/h) | Platoon mean speed std (km/h) | Hard brakes / replay | Collisions | Smallest gap (m) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| All-human (0 AV) | 0.606 ± 0.093 | 0.581 ± 0.106 | 0.568 ± 0.123 | 9.9 ± 1.2 | 12.50 ± 1.00 | 53.9 ± 27.8 | 0 | 1.18 |
| 1 AV FollowerStopper | 0.632 ± 0.093 | 0.605 ± 0.106 | 0.589 ± 0.122 | 10.3 ± 1.2 | 13.00 ± 0.95 | 60.8 ± 28.8 | 0 | 1.18 |
| 1 AV Cloud Look-Ahead (tau = 0 s) | 0.632 ± 0.093 | 0.605 ± 0.106 | 0.589 ± 0.122 | 10.3 ± 1.2 | 13.00 ± 0.95 | 60.8 ± 28.8 | 0 | 1.18 |
| 1 AV Cloud Look-Ahead (tau = 2 s) | 0.632 ± 0.093 | 0.605 ± 0.106 | 0.589 ± 0.122 | 10.3 ± 1.2 | 13.00 ± 0.95 | 60.8 ± 28.8 | 0 | 1.18 |
| 1 AV Resilient Cloud (tau = 2 s) | 0.632 ± 0.093 | 0.605 ± 0.106 | 0.589 ± 0.122 | 10.3 ± 1.2 | 13.00 ± 0.95 | 60.8 ± 28.8 | 0 | 1.18 |
| 2 AV FollowerStopper | 0.663 ± 0.089 | 0.633 ± 0.103 | 0.620 ± 0.119 | 10.8 ± 1.1 | 13.27 ± 1.02 | 63.7 ± 29.3 | 0 | 1.18 |
| 2 AV Cloud Look-Ahead (tau = 0 s) | 0.661 ± 0.088 | 0.631 ± 0.102 | 0.616 ± 0.118 | 10.8 ± 1.1 | 13.26 ± 1.02 | 63.8 ± 29.3 | 0 | 1.18 |
| 2 AV Cloud Look-Ahead (tau = 2 s) | 0.663 ± 0.089 | 0.633 ± 0.104 | 0.620 ± 0.119 | 10.8 ± 1.2 | 13.27 ± 1.02 | 63.8 ± 29.3 | 0 | 1.18 |
| 2 AV Resilient Cloud (tau = 2 s) | 0.663 ± 0.089 | 0.633 ± 0.104 | 0.620 ± 0.119 | 10.8 ± 1.2 | 13.27 ± 1.02 | 63.8 ± 29.3 | 0 | 1.18 |

Paired difference against all-human, same leader and same drivers:

- **1 AV (any controller):** tail oscillation ratio +0.026 (95% CI [+0.016, +0.036], about +4%); hard brakes +6.9 per replay ([+3.4, +10.3], about +13%).
- **2 AV FollowerStopper:** tail oscillation ratio +0.057 ([+0.041, +0.073], about +9%); hard brakes +9.8 ([+5.7, +13.9], about +18%).
- **2 AV Cloud Look-Ahead and Resilient Cloud:** almost the same as 2 AV FollowerStopper (+0.055 to +0.056 on the tail ratio, +9.9 hard brakes).

![Open-road platoon replay behind real US-101 leaders](figures/open_road_replay.png)

### Why the ring overshoots wave amplitude: real followers vs calibrated vs old default drivers

PR #22 found that on the 3,600 s ring, calibrated drivers match the real backward wave speed but overshoot wave amplitude by about 2× (speed drop 65.2 vs 30.6 km/h, speed std 22.9 vs 11.7 km/h). To see whether that comes from the driver model or from the ring, the same open-road replay was also run with **old default drivers** (all-human, same 10 leaders, same paired seeds), and compared with the **real US-101 followers** behind those same leaders.

**Real follower chain rule:** behind each leader, follow the NGSIM `preceding` links backward. The next car is the vehicle whose `preceding` field is the current car, in the same lane and period, inside the leader's time window. The chain stops if there is no such car, if the next car is not a passenger car, or if the longest unbroken 0.1 s window shared by the leader and all chain cars would drop below 30 s. At each depth `c`, cars 0..c are measured on the window shared by cars 0..c, and the simulated platoons are measured on that same window.

| Leader | Real followers k | Shared window at depth k (s) | Why the chain stopped |
|---|---:|---:|---|
| P2, vehicle 5, lane 1 | 10 | 35.3 | next car would shorten the shared window below 30 s |
| P2, vehicle 4, lane 2 | 9 | 33.7 | next car would shorten the shared window below 30 s |
| P2, vehicle 961, lane 3 | 2 | 30.2 | next car would shorten the shared window below 30 s |
| P2, vehicle 1824, lane 4 | 13 | 62.0 | next car would shorten the shared window below 30 s |
| P2, vehicle 958, lane 5 | 0 | — | the next vehicle behind is a truck |
| P3, vehicle 357, lane 1 | 8 | 42.2 | next car would shorten the shared window below 30 s |
| P3, vehicle 313, lane 2 | 10 | 47.1 | next car would shorten the shared window below 30 s |
| P3, vehicle 378, lane 3 | 6 | 47.5 | the next vehicle behind is a truck |
| P3, vehicle 448, lane 4 | 10 | 47.0 | next car would shorten the shared window below 30 s |
| P3, vehicle 278, lane 5 | 6 | 39.7 | next car would shorten the shared window below 30 s |

Nine leaders have at least one real passenger-car follower. The comparison below uses each of those 9 leaders at its deepest real follower (k = 2 to 13).

| At the deepest real follower | Real US-101 followers | Calibrated IDM | Old default IDM | Calibrated / real | Old default / real |
|---|---:|---:|---:|---:|---:|
| Speed drop p90 − p10 (km/h) | 24.5 | 27.6 | 32.4 | 1.13 | 1.32 |
| Speed std (km/h) | 8.9 | 10.4 | 12.1 | 1.17 | 1.37 |
| Speed swing max − min (km/h) | 30.9 | 32.3 | 37.1 | 1.04 | 1.20 |
| Speed drop ÷ leader speed drop | 0.63 | 0.71 | 0.84 | | |

The ratios are pooled (sum over leaders of the follower amplitude divided by sum over leaders of the real amplitude). Across the 9 leaders, the per-leader calibrated/real speed-drop ratio averages 1.22 (95% CI [0.86, 1.58]), and the old default/real ratio averages 1.45 ([0.95, 1.96]). Pooled over every depth from 1 to k, calibrated followers are 1.04× real on speed drop and old defaults are 1.11× real.

On the full leader window, at the simulated car 20, the speed std is 9.9 km/h for calibrated followers and 12.0 km/h for old default followers (old default / calibrated = 1.22). Both still swing less than the leader: car 20 speed std ÷ leader speed std is 0.57 for calibrated and 0.69 for old default.

Old default all-human platoon, full window: tail oscillation ratio (last 5 cars) 0.757 ± 0.096, platoon mean speed std 14.75 ± 1.42 km/h, hard brakes 8.0 ± 10.1 per replay, 0 collisions, smallest gap 1.30 m. Old default followers swing more than calibrated followers, but they brake hard less often, because their accelerations are smaller (a_max about 0.65 m/s²).

**Amplitude verdict:** On the open straight road, at the deepest real follower behind each leader, calibrated IDM followers have 1.13× the speed-drop amplitude of the real US-101 followers (27.6 vs 24.5 km/h) and 1.17× their speed std (10.4 vs 8.9 km/h). Old default followers have 1.32× the real speed-drop amplitude and 1.37× the real speed std. On the 3,600 s ring the calibrated speed drop was 2.13× the real one (65.2 vs 30.6 km/h). The 2× amplitude overshoot is mostly a ring-geometry effect: on the open road it shrinks to a modest overshoot. A smaller driver-model part remains, because calibrated followers still swing somewhat more than real followers, and old default followers swing more than calibrated ones. On the ring, waves keep going around and passing through the same cars again, so small extra swings can build up over time.

Limits of this diagnosis: real chains are short (2–13 cars) and their shared windows are 30–62 s, the real followers include their own lane-keeping and the effect of vehicles around them, and the ring numbers are space-time grid metrics over a much longer run. So this shows that the large overshoot does not appear on the open road; it does not by itself prove the exact ring mechanism.

### Verdict

**On this open straight road, the AVs did not damp the real US-101 waves. They made the tail swing slightly more, and they caused more hard braking.** The effect is small but consistent: every AV condition is worse than all-human on the paired comparison, and 2 AVs are worse than 1 AV.

Two reasons show up in the data:

1. **The calibrated human followers already smooth the leader's wave.** In the all-human platoon, the speed swing gets smaller from car to car, and the last cars swing only about 60% as much as the leader (ratio 0.61). So there is no growing wave here for an AV to absorb. This is different from the ring, where waves keep circling and growing.
2. **Cloud Look-Ahead has almost nothing to look at.** Its window is 250–550 m ahead, but a 20-car platoon is short, and there is no traffic in front of the real leader. With 1 AV at slot 5, the window held another car on only about 0.4–1% of checks. With 2 AVs, the car in slot 12 sometimes sees far enough ahead, and the window was filled on about 13–16% of checks. When the window is empty, Cloud Look-Ahead falls back to its local reference speed and acts like FollowerStopper. Resilient Cloud only changes behavior after a cut-in, and there are no lane changes on this straight road, so it matched Cloud Look-Ahead exactly (0 cut-ins detected).

Limits: the replays are short (64–98 s), the platoon is only 20 cars, and there is one lane with no cut-ins. The smallest gap was 1.18 m, with 0 collisions; the shared safety shield brakes hard when gaps get that small.

## Milestone 3C-EXT: 5 km open-road bottleneck test & safety-shield audit

Part 3C's 20-car replay was short (64–98 s) and had no bottleneck, so there was no growing wave to damp and Cloud Look-Ahead's 250–550 m window was almost always empty. Part 3C-EXT gives AV controllers a fair open-road test with a real growing stop-and-go bottleneck, and audits the shared safety shield across both Part 3C and Part 3C-EXT.

```bash
python phase5_trajectories/open_road_bottleneck.py
```

Outputs: `results/phase5/open_road_bottleneck.json`, `results/phase5/open_road_bottleneck.csv`, `results/phase5/safety_shield_audit.json`, `results/phase5/safety_shield_audit.csv`, `phase5_trajectories/figures/open_road_bottleneck.png`, and `phase5_trajectories/figures/safety_shield_audit.png`.

### Setup

- **Road:** 5,000 m (5 km) straight single-lane open road with a 600 m exit buffer past 5 km so cars near the exit still see downstream traffic. No ring and no wrap-around.
- **Traffic:** Constant main-line inflow of 1,750 veh/h (106–150 active calibrated human drivers on the 5 km road at all times, drawing whole `(v0, T, s0, a_max, b)` rows from `results/phase5/idm_calibrated.json`).
- **On-ramp merge at 3,000 m (3 km):** Injects calibrated human drivers at three fixed rates: **low** (120 veh/h, free-flowing), **medium** (300 veh/h, near capacity), and **high** (480 veh/h, triggers a full stop-and-go bottleneck propagating upstream of 3 km in all-human runs).
- **Run length:** 600 s total; first 120 s warm-up is not scored; `t in [120, 600] s` (480 s) is scored.
- **AVs & seeds:** 0%, 5%, and 10% AV penetration spread evenly among main-line vehicles, tested across 30 paired seeds (42..71; 810 total runs, **0 collisions**).
- **Throughput definition:** Fixed-detector vehicle crossings at `x = 3,500 m` (500 m past the merge) divided by `480 s / 3,600`, **not** `density × speed`.
- **Cloud Look-Ahead window:** Real downstream traffic filled the 250–550 m window on **100.0%** of controller checks across every merge rate and penetration.

### Open-road bottleneck results (mean ± 95% CI, paired difference vs all-human in parentheses)

#### Low merge rate (120 veh/h — free-flowing, ~106 active cars)

| Setup | AV % | Throughput past merge (veh/h) | 5 km travel time (s) | Speed std (km/h) | Peak upstream wave drop (km/h) | Hard brakes | Min gap (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| All-human | 0% | 1,840 ± 11 | 213.8 ± 2.0 | 5.5 ± 0.4 | 10.9 ± 1.1 | 38.3 ± 2.3 | 6.18 |
| FollowerStopper | 5% | 1,825 ± 16 (−15 ± 7) | 214.5 ± 2.3 (+0.7 ± 1.1) | 5.9 ± 0.6 (+0.4 ± 0.4) | 14.5 ± 2.7 (+3.6 ± 1.9) | 36.6 ± 2.1 (−1.7 ± 2.2) | 6.10 |
| Cloud Look-Ahead (tau=0 s) | 5% | 1,834 ± 9 (−6 ± 5) | 214.6 ± 1.8 (+0.8 ± 0.8) | 4.8 ± 0.2 (−0.7 ± 0.3) | 10.3 ± 0.9 (−0.5 ± 0.9) | 33.8 ± 2.0 (−4.5 ± 2.0) | 6.41 |
| Cloud Look-Ahead (tau=2 s) | 5% | 1,833 ± 9 (−7 ± 5) | 214.7 ± 1.8 (+0.9 ± 0.8) | 4.7 ± 0.2 (−0.7 ± 0.3) | 10.1 ± 0.9 (−0.8 ± 0.9) | 34.2 ± 2.1 (−4.1 ± 1.9) | 6.41 |
| Resilient Cloud (tau=2 s) | 5% | 1,796 ± 18 (−44 ± 13) | 221.4 ± 2.8 (+7.6 ± 1.9) | 6.4 ± 0.6 (+0.9 ± 0.5) | 14.4 ± 2.4 (+3.6 ± 2.0) | 35.6 ± 2.1 (−2.7 ± 2.2) | 6.29 |
| FollowerStopper | 10% | 1,815 ± 18 (−25 ± 10) | 215.4 ± 2.5 (+1.6 ± 1.5) | 5.8 ± 0.7 (+0.4 ± 0.5) | 15.2 ± 3.0 (+4.3 ± 2.2) | 34.3 ± 1.9 (−4.0 ± 2.8) | 6.16 |
| Cloud Look-Ahead (tau=0 s) | 10% | 1,822 ± 8 (−17 ± 6) | 213.9 ± 1.7 (+0.1 ± 1.2) | 3.8 ± 0.2 (−1.6 ± 0.3) | 7.1 ± 1.0 (−3.8 ± 1.0) | 31.4 ± 2.5 (−6.9 ± 2.6) | 6.33 |
| Cloud Look-Ahead (tau=2 s) | 10% | 1,823 ± 7 (−17 ± 5) | 214.1 ± 1.7 (+0.3 ± 1.2) | 3.9 ± 0.2 (−1.6 ± 0.3) | 7.2 ± 1.0 (−3.7 ± 0.9) | 30.7 ± 2.0 (−7.6 ± 2.2) | 6.42 |
| Resilient Cloud (tau=2 s) | 10% | 1,698 ± 39 (−142 ± 33) | 231.5 ± 4.4 (+17.7 ± 3.6) | 9.2 ± 1.4 (+3.7 ± 1.3) | 21.9 ± 3.3 (+11.1 ± 2.7) | 33.5 ± 2.1 (−4.8 ± 2.2) | 5.41 |

#### Medium merge rate (300 veh/h — near capacity / merge breakdown, ~120 active cars)

| Setup | AV % | Throughput past merge (veh/h) | 5 km travel time (s) | Speed std (km/h) | Peak upstream wave drop (km/h) | Hard brakes | Min gap (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| All-human | 0% | 1,674 ± 56 | 244.8 ± 6.3 | 23.5 ± 2.5 | 71.7 ± 5.9 | 278.3 ± 141.8 | 2.13 |
| FollowerStopper | 5% | 1,809 ± 57 (+135 ± 45) | 234.3 ± 4.7 (−10.5 ± 3.4) | 16.0 ± 2.5 (−7.5 ± 1.9) | 54.0 ± 10.1 (−17.8 ± 8.3) | 160.9 ± 43.2 (−117.4 ± 122.9) | 2.85 |
| Cloud Look-Ahead (tau=0 s) | 5% | 1,861 ± 29 (+186 ± 45) | 235.1 ± 3.5 (−9.7 ± 4.5) | 12.5 ± 1.1 (−11.0 ± 2.1) | 32.5 ± 3.5 (−39.2 ± 5.7) | 71.5 ± 2.7 (−206.8 ± 141.8) | 3.82 |
| Cloud Look-Ahead (tau=2 s) | 5% | 1,856 ± 31 (+182 ± 43) | 234.7 ± 3.7 (−10.1 ± 4.5) | 12.6 ± 1.1 (−10.9 ± 2.0) | 32.8 ± 3.4 (−39.0 ± 5.6) | 71.5 ± 2.6 (−206.8 ± 141.6) | 3.73 |
| Resilient Cloud (tau=2 s) | 5% | 1,663 ± 51 (−12 ± 39) | 252.3 ± 4.3 (+7.5 ± 4.1) | 19.6 ± 2.1 (−4.0 ± 1.7) | 62.5 ± 5.9 (−9.2 ± 3.9) | 113.8 ± 32.6 (−164.5 ± 147.0) | 2.21 |
| FollowerStopper | 10% | 1,834 ± 71 (+159 ± 62) | 232.2 ± 6.8 (−12.6 ± 5.5) | 13.9 ± 2.6 (−9.6 ± 2.6) | 42.7 ± 10.5 (−29.0 ± 9.6) | 174.1 ± 84.2 (−104.2 ± 140.3) | 3.66 |
| Cloud Look-Ahead (tau=0 s) | 10% | 1,930 ± 12 (+256 ± 51) | 230.0 ± 2.3 (−14.8 ± 4.7) | 6.7 ± 0.4 (−16.9 ± 2.4) | 15.2 ± 1.3 (−56.5 ± 5.8) | 61.4 ± 2.6 (−216.9 ± 141.4) | 5.34 |
| Cloud Look-Ahead (tau=2 s) | 10% | 1,926 ± 12 (+252 ± 51) | 230.4 ± 2.4 (−14.4 ± 4.6) | 7.0 ± 0.4 (−16.5 ± 2.4) | 16.2 ± 1.3 (−55.5 ± 5.9) | 61.3 ± 2.7 (−217.0 ± 141.7) | 5.10 |
| Resilient Cloud (tau=2 s) | 10% | 1,641 ± 45 (−33 ± 42) | 269.1 ± 4.8 (+24.3 ± 3.5) | 16.5 ± 1.5 (−7.0 ± 1.9) | 54.5 ± 5.7 (−17.2 ± 4.6) | 67.3 ± 5.7 (−211.0 ± 141.0) | 2.54 |

#### High merge rate (480 veh/h — full stop-and-go bottleneck, ~140 active cars)

| Setup | AV % | Throughput past merge (veh/h) | 5 km travel time (s) | Speed std (km/h) | Peak upstream wave drop (km/h) | Hard brakes | Min gap (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| All-human | 0% | 1,459 ± 23 | 288.8 ± 6.1 | 31.4 ± 0.5 | 83.3 ± 2.3 | 678.0 ± 232.7 | 1.36 |
| FollowerStopper | 5% | 1,432 ± 32 (−26 ± 20) | 293.0 ± 7.9 (+4.2 ± 3.9) | 29.6 ± 0.7 (−1.9 ± 0.5) | 84.5 ± 2.4 (+1.2 ± 2.5) | 766.0 ± 199.2 (+88.0 ± 212.9) | 1.30 |
| Cloud Look-Ahead (tau=0 s) | 5% | 1,489 ± 31 (+30 ± 20) | 288.3 ± 6.9 (−0.5 ± 5.1) | 24.9 ± 0.3 (−6.6 ± 0.5) | 63.1 ± 1.3 (−20.2 ± 2.3) | 79.0 ± 8.6 (−599.1 ± 226.6) | 1.79 |
| Cloud Look-Ahead (tau=2 s) | 5% | 1,486 ± 30 (+27 ± 18) | 287.5 ± 6.4 (−1.3 ± 4.9) | 24.8 ± 0.4 (−6.7 ± 0.5) | 62.7 ± 1.3 (−20.6 ± 2.4) | 75.4 ± 7.4 (−602.6 ± 229.3) | 1.88 |
| Resilient Cloud (tau=2 s) | 5% | 1,392 ± 28 (−66 ± 18) | 301.6 ± 5.7 (+12.8 ± 3.5) | 28.4 ± 0.7 (−3.1 ± 0.6) | 79.6 ± 2.5 (−3.7 ± 2.5) | 545.1 ± 181.5 (−132.9 ± 207.2) | 1.34 |
| FollowerStopper | 10% | 1,396 ± 65 (−63 ± 55) | 297.0 ± 11.9 (+8.2 ± 9.0) | 27.8 ± 1.2 (−3.6 ± 1.1) | 84.2 ± 2.4 (+0.8 ± 2.7) | 957.7 ± 236.9 (+279.6 ± 269.0) | 1.30 |
| Cloud Look-Ahead (tau=0 s) | 10% | 1,726 ± 47 (+267 ± 34) | 265.2 ± 6.2 (−23.6 ± 4.9) | 16.8 ± 0.9 (−14.6 ± 0.9) | 41.8 ± 2.3 (−41.6 ± 3.1) | 96.6 ± 3.7 (−581.5 ± 233.2) | 2.45 |
| Cloud Look-Ahead (tau=2 s) | 10% | 1,724 ± 55 (+266 ± 44) | 266.3 ± 7.1 (−22.5 ± 5.8) | 17.1 ± 1.0 (−14.4 ± 1.0) | 42.2 ± 2.5 (−41.1 ± 3.2) | 94.5 ± 3.6 (−583.6 ± 233.5) | 2.45 |
| Resilient Cloud (tau=2 s) | 10% | 1,294 ± 33 (−164 ± 22) | 316.2 ± 6.5 (+27.4 ± 4.7) | 25.0 ± 0.9 (−6.5 ± 0.8) | 71.7 ± 3.1 (−11.6 ± 3.3) | 315.2 ± 139.7 (−362.8 ± 230.6) | 1.47 |

![5 km open-road on-ramp bottleneck results](figures/open_road_bottleneck.png)

### Bottleneck verdict

**When a real growing bottleneck forms on an open road and the 250–550 m look-ahead window is filled (100% of checks), Cloud Look-Ahead works strongly — while local-only FollowerStopper breaks down at high demand and Resilient Cloud is hurt by false cut-in lockouts.**

- **Cloud Look-Ahead (`tau = 0 s` and `2 s`) is the clear winner:** At 10% AV, it stops the capacity drop at Medium (+256 veh/h past the 3.5 km detector, −14.8 s travel time, peak upstream wave drop 71.7 → 15.2 km/h) and cuts the High-rate bottleneck in half (+267 veh/h throughput, −23.6 s travel time, peak upstream wave drop 83.3 → 41.8 km/h, hard brakes down 86%). Adding 2 s of cloud delay barely changes anything (1,724 vs 1,726 veh/h).
- **FollowerStopper (local-only) helps at Medium (+159 veh/h at 10%) but fails at High:** Without downstream look-ahead, it lowers throughput (−63 ± 55 veh/h), adds travel time (+8.2 ± 9.0 s), leaves peak wave drop unchanged (+0.8 km/h), and increases hard brakes (+280/run).
- **Resilient Cloud (`tau = 2 s`) hurts throughput at every merge rate (−44 to −164 veh/h):** Normal on-ramp merges look like sudden front-gap drops (~2–11 detections per run), permanently tripping its fleet-wide alert and locking every AV into conservative `T = 1.4 s` IDM for the rest of the run. A real highway deployment would need a temporary or merge-aware alert rather than a permanent fleet-wide switch.

### Safety-shield audit (Part 3C and Part 3C-EXT)

We audited `apply_safety_shield` (keeping the shield active) by counting true braking overrides (`a < min(a_raw, a_max_phys) - 1e-9`) per car per minute, split by human vs AV, and splitting hard-brake onset events (`a < -2.0 m/s²`) into shield-triggered vs non-shield (controller/IDM-only) events.

| Scenario & setup | Human ov/car/min | AV ov/car/min | Total HB (vs human) | Shield HB | Non-shield HB (vs human) |
|---|---:|---:|---:|---:|---:|
| **3C Replay:** All-human (0 AV) | 8.81 ± 2.00 | — | 53.9 ± 9.4 (ref) | 52.3 ± 9.4 | 1.6 ± 0.8 (ref) |
| **3C Replay:** 1 AV (any controller) | 9.35 ± 1.95 | 0.03 ± 0.04 | 60.8 ± 10.1 (+6.9 ± 3.0) | 58.3 ± 10.0 | 2.5 ± 1.4 (+0.9 ± 0.9) |
| **3C Replay:** 2 AV (any controller) | 9.37 ± 1.95 | 0.02 ± 0.03 | 63.8 ± 10.5 (+9.8 ± 3.3) | 61.3 ± 10.4 | 2.5 ± 1.3 (+0.8 ± 0.9) |
| **3C-EXT High:** All-human (0%) | 3.92 ± 1.55 | — | 678.0 ± 232.7 (ref) | 492.5 ± 203.7 | 185.5 ± 37.3 (ref) |
| **3C-EXT High:** FollowerStopper (10%) | 5.69 ± 1.70 | 3.82 ± 1.11 | 957.7 ± 236.9 (+279.6 ± 269.0) | 641.1 ± 196.2 | 316.5 ± 51.9 (+131.0 ± 43.5) |
| **3C-EXT High:** Cloud tau=0 s (10%) | 1.67 ± 0.45 | 0.28 ± 0.18 | 96.6 ± 3.7 (−581.5 ± 233.2) | 1.2 ± 1.2 | 95.4 ± 3.3 (−90.2 ± 37.7) |
| **3C-EXT High:** Cloud tau=2 s (10%) | 1.65 ± 0.44 | 0.47 ± 0.23 | 94.5 ± 3.6 (−583.6 ± 233.5) | 1.2 ± 0.9 | 93.3 ± 3.7 (−92.3 ± 37.8) |
| **3C-EXT High:** Resilient tau=2 s (10%) | 4.24 ± 1.07 | 0.01 ± 0.02 | 315.2 ± 139.7 (−362.8 ± 230.6) | 253.7 ± 134.2 | 61.5 ± 10.5 (−124.1 ± 32.4) |

![Safety-shield audit across Part 3C and Part 3C-EXT](figures/safety_shield_audit.png)

**Shield-audit verdict:**
- **In Part 3C (20-car replay), 97% of all hard brakes are safety-shield overrides on calibrated human cars** (52.3 of 53.9 in all-human; 8.81–9.37 overrides/car/min on humans vs 0.02–0.03 on AVs), because the empirical US-101 driver bank includes short-headway drivers who close in tightly on braking leaders. Excluding shield-triggered brakes shrinks the 2-AV hard-brake difference from **+9.8 ± 3.3** down to **+0.8 ± 0.9** (statistically flat — AVs still do not reduce hard brakes, but the large +9.8 penalty was mostly human cars hitting the shield rather than controller-commanded braking).
- **In Part 3C-EXT (High bottleneck), 73% of all-human hard brakes are shield-triggered (492.5 of 678.0), and excluding them does NOT change any controller ranking:** Cloud Look-Ahead (10% AV) still cuts non-shield hard brakes roughly in half (−90.2 ± 37.7 at `tau = 0 s`, −92.3 ± 37.8 at `tau = 2 s`) while nearly eliminating shield-triggered hard brakes (492.5 → 1.2). FollowerStopper (10% AV) still worsens non-shield hard brakes significantly (+131.0 ± 43.5).

## Tests

```bash
python -m pytest -q tests/test_phase5_loader.py tests/test_phase5_calibration.py tests/test_phase5_wave_validation.py tests/test_phase5_open_road_replay.py tests/test_phase5_open_road_bottleneck.py
```
