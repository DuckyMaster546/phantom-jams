# Phase 5 — real trajectory data (Milestone 1: data loader)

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

I-24 MOTION is the planned out-of-sample dataset. Its official documentation
(`I24-MOTION/I24M_documentation`) says the data are free to download from
https://i24motion.org and includes a data use agreement that applies "by
acquiring and using" the data. The official tutorial
(`I24-MOTION/data_tutorial`) says: "You will need to download the data file
from i24motion.org/data using your account credentials." The GitHub
organization page says to use the project website for data download.

From this environment, `https://i24motion.org/` and
`https://i24motion.org/data` returned an HTTP 200 page titled
"Request Rejected", so the download page itself could not be inspected.
No anonymous trajectory download was found on the I-24 MOTION GitHub
organization. No account was created and no agreement was accepted.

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

## Tests

```bash
python -m pytest -q tests/test_phase5_loader.py tests/test_phase5_calibration.py
```
