# Paper Outline — Phantom Jams (Bullet Points Only)

- **1. Title & Opening Question**
  - Can a small share of connected self-driving cars smooth stop-and-go phantom jams, and how badly does delayed traffic data hurt before you reach the jam?
  - Motivate with real commuter traffic (LA 405/101, Nashville I-24, Mountain House Altamont Pass)
  - Scope upfront: simulation + real-data observational study; no field test, no real AVs

- **2. Why Public Freeway Sensors Aren't Enough (Phase 1 + Phase 7 Altamont)**
  - LA/OC PeMS 5-min audit (`results/phase1_multicorridor/pct_observed_heatmap.png`): I-405 Sepulveda `95.2–100%` imputed, LA US-101 `90.8–93.3%` imputed, I-10 `66.1–77.7%`, I-210 `53.7–64.4%`, OC I-405 `55.9–77.2%`
  - Altamont Pass I-205 / I-580 contrast (`results/phase7/chart3_altamont_coverage.png`): `67.0%` observed (`WB 69.0%`, `EB 65.1%`), `41/57` WB / `37/57` EB live at `≥50%`, max WB gap `7.37 mi` (Valpico → Grant Line), morning backup real (`1013510`, `100%` obs, `15 mph` at `06:00`)
  - Limit: 5-min PeMS aggregates cannot resolve single stop-and-go waves

- **3. Calibrated Simulation & What Broke Along the Way (Phases 2–6)**
  - IDM + MOBIL calibration on NGSIM US-101 (`6,895` pairs, `2,928` drivers; `−20.7%` spacing error vs old defaults; `phase5_trajectories/figures/idm_calibration_fit.png`)
  - Wave-speed estimator bias discovery (`docs/WAVE_SPEED_CORRECTION.md`): old `measure_waves()` gave `9/30` within `1 km/h` (max error `11.25 km/h`); new `phase6_i24/wave_estimator.py` gives `30/30` (max error `0.33 km/h`); old "4% match" disappeared (`−16.61` sim vs `−19.92` real US-101 P3, `−18.96` to `−21.22` I-24 Nov 29, `−18.95` median blind I-80)
  - 1-lane stress test (`+265.5 ± 43.9 veh/h`) vs realistic 2-lane bottleneck (`+74.5 ± 48.5 veh/h` at 10% AV, `32.2 → 15.2 km/h` worst slowdown; holds at 10 s delay `+91.0 ± 56.6` and 30% drops `+74.0 ± 50.1`; `2%` and `5%` AVs n.s.; `results/phase5f/bottleneck_2lane_robustness.png`)
  - Limit: 2-lane headline is **mild congestion** (`87.4 km/h` mean over 3 km, median `<20 km/h` `0.0%`), not large sustained waves
  - Resilient Cloud failure in multi-lane traffic (`−120.9 ± 118.4 veh/h` vs Cloud Look-Ahead, `4/30` churn seeds; `results/phase5f/phase4_30seed.png`)
  - Milestone 3 refit (`calibrated_v3`, `reports/phase6_refit_report.md`): `2/4` passed (`0` collisions, spacing RMSE `6.35 m`, random-draw `11.86 → 6.45 m`), inconclusive on wave speed/drop because section replay skipped `47–55%` of mid-section merges; `no real wave formed` on 2 km loop; defaults kept unchanged

- **4. Core New Question: Does Traffic Data Go Bad Before You Reach the Jam? (Phase 7)**
  - Pre-registered plan & causal no-future-leak rule (`docs/REPORT_AGE_PLAN.md`, 2026-12-30 addendum)
  - Four methods: `as_is`, causal `shifted` (`20 km/h` fixed), causal `usual` (past 15 min), `own_speed`; separate `shifted_oracle` upper limit
  - Main result (`results/phase7/chart1_error_vs_age_500m.png`): I-24 Nov 29 `500 m` goes bad at `60 s`; causal shift helps at `0–60 s` (`−0.67` to `−0.92 km/h`) and `300 s` (`−1.04`), **fails** at `120 s` (`−0.60`, n.s.) and `180 s` (`−0.32`, n.s.); causal `usual` (`17.61`) beats both at `180 s` — even oracle (`17.81`) trails `usual`
  - Commercial-style surprise (`results/phase7/i24_commercial_check.json`): all 4 lanes, `60 s`, `800 m` (matching CIRCLES Table 1) turns shift into a clear winner at `60–300 s` (`−1.83 km/h` at 3 min, `−2.73 km/h` at 5 min)
  - Three-city comparison (`results/phase7/chart2_three_cities.png`): US-101 goes bad at `10 s`, blind I-80 at `0 s`; ages `≥ 60 s` 100% dropped on short California sections; post-blind I-80 jam speed median `−18.95 km/h`
  - Visual intuition (`results/phase7/chart4_real_vs_3min.png`): real road vs 3-min-old report
  - Extra checks (`reports/phase7_extra_checks.md`, `extra_{a,b,c,d}_*.png`): A1–A5 pass exact; C13 spatial averaging `100 → 800 m` explains why shift jumps from `−0.47` to `−2.07 km/h`; C17 frozen blend (`0.45` shifted + `0.55` usual) beats every single method on I-24 (`15.21`), US-101 (`8.99`), and blind I-80 (`7.00`); B8 entering-jam gain `−4.86 km/h` vs free-flow `+0.32` and lane 4 `+1.32`

- **5. Related Work (Proper Credit)**
  - Treiber & Helbing (2002), Adaptive Smoothing Method (ASM): shifting along characteristic wave speed (`~−15 to −20 km/h`)
  - Lee et al. (2024, arXiv:2402.17043), CIRCLES 100-CAV field experiment: INRIX `60 s`, `~3 min` latency, `~0.5 mi` (`~800 m`), lane-averaged
  - Wang et al. (2024, arXiv:2402.16993), CIRCLES Speed Planner: self-attention net trained on historical INRIX to forecast 3 min ahead
  - Gloudemans et al. (2023), I-24 MOTION dataset; FHWA NGSIM US-101 & I-80 (2007/2016)
  - What this project adds: open reproducible causal evaluation, estimator-bias audit, honest negative/nuanced findings, and explanation of spatial smoothing vs fine-grid noise

- **6. Limits & How This Could Still Be Wrong**
  - Only one I-24 morning (`Nov 29, 2022`); Nov 30 blind zip unavailable
  - Fine-grid shifting failed when missing cells were imputed worst-case (`+9.88 km/h` worse) and flipped sign without Lane 1 (`+0.41`)
  - Short California sections (`500–560 m`) cannot test ages `≥ 60 s`
  - I-24 tracks are fragmented (`49.3% < 10 s`, `24.4%` overlap), so track share ≠ distinct vehicle share
  - Holm–Bonferroni correction across 27 extra tests leaves `0` passing at `n_boot = 300` (`min p = 0.00332 > 0.00185`)
  - Simulation headline is mild congestion with simplified lanes/controllers; `paper/phantom_jams.pdf` needs LaTeX rebuild once user finishes editing `.tex`

- **7. Conclusion**
  - Short, plain-English summary combining the simulation lesson, the sensor-reality check, and the report-age lesson (smooth first, then shift, and blend with recent usual speed)
