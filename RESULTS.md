# Results Summary

A plain-English summary of every milestone in this project: what we tested, what worked, what did not, the key figures, and one command to reproduce each result. Every simulation benchmark uses paired random seeds, 95% Student-*t* confidence intervals, and **0 collisions** across all runs.

---

## 1. Phase 1 — Real Freeway Sensor Audit (Caltrans PeMS)

We checked five clean weekdays (Nov–Dec 2026) of real Caltrans PeMS 5-minute loop-detector data across five Southern California freeways (D7 I-405 Sepulveda Pass, D12 I-405 Orange County, I-10, I-210, and US-101) to see if roadside sensors could measure phantom jams directly. Almost all detectors on the I-405 Sepulveda Pass (**95.2%–100%** of cells) and LA County US-101 (**90.8%–93.3%**) were offline and silently filled in by Caltrans with smooth historical average templates that erase real waves; across 50 corridor-days, only **1** candidate backward wave appeared (I-10 WB, −10.51 km/h). What worked was catching the silent data-imputation problem before trusting PeMS; what did not work was using 5-minute loop sensors to validate short-lived stop-and-go waves, which motivated switching to individual car trajectories in Phase 5.

- **Key figures:** [Sepulveda Pass I-405 audit](results/phase1_i405/sepulveda_pass_2026_12_02_nb_sb.png) · [Multi-corridor observed-share heatmap](results/phase1_multicorridor/pct_observed_heatmap.png)
- **Reproduce:** `python phase1_pems/run_multicorridor.py`

---

## 2. Phases 2 & 3 — 1-Lane Loop Benchmarks, Cut-Ins, and Adversarial Alerts

We tested 100 cars on a 2 km closed ring (50 cars/km, 30 paired seeds) with hand-set human drivers to compare local-only AV controllers (FollowerStopper, Bilateral) against Cloud Look-Ahead (which reads average traffic speed 250–550 m ahead with a delay), both with and without impatient human cut-ins and fake/malicious alerts. Without cut-ins, Cloud Look-Ahead worked strongly—boosting flow from **1,362.8 ± 29.9** to **1,866.2 ± 31.6 veh/h** at 5% AV (`tau = 2 s`) with 0 hard brakes and still reaching **1,743.5 veh/h** even at a 10 s delay—while a simple **k = 3 consensus filter** completely blocked up to 5 fake-alert cars (**1,876.9 veh/h**). What did not work was leaving Cloud Look-Ahead undefended against cut-ins (throughput crashed to **1,243.8** at 5% AV and **1,025.3 veh/h** at 10% AV), or stopping physical brake-checkers (even **1** car slamming on its brakes dropped flow to **1,144.5 veh/h** regardless of filter); our Resilient Cloud controller recovered the lost flow under cut-ins (**+150.2** at 5% AV, **+369.1 veh/h** at 10% AV) and cut hard brakes by 80–83%, though it did not clearly beat all-human throughput (**+31.2 veh/h**, 95% CI [−34.2, +96.7]).

- **Key figures:** [Controller comparison](results/phase2_sim/controller_comparison.png) · [Cut-in resilience & tradeoff](phase3_resilient/figures/phase3_sensitivity_and_tradeoff.png) · [Adversarial attack vs. defense](phase3_adversarial/figures/adversarial_attack_defense.png)
- **Reproduce:** `python phase2_sim/run_phase2.py && python phase3_resilient/run_benchmarks.py && python phase3_adversarial/run_adversarial.py`

---

## 3. Phase 4 — 3-Lane Ring with Natural Lane Changes (MOBIL)

We moved from forced 1-lane cut-ins to a 3-lane, 2 km loop (210 cars, 5 paired seeds) where human drivers change lanes naturally using the MOBIL model while AVs stay in their lane. The winner flipped: plain **Cloud Look-Ahead** beat all-human traffic (**7,414.3 ± 50.9** at 5% AV and **7,547.0 ± 103.9 veh/h** at 10% AV vs. **7,282.2 ± 62.8** all-human) and wiped out hard braking (**0.0** at 10% AV). What did not work was Resilient Cloud's permanent cut-in alert: on 3 of 10 runs, normal lane changes tripped its detector and caused weaving churn (up to **73.8** hard brakes and **165.2** cut-ins at 10% AV), foreshadowing the merge-zone bug we later fixed in Milestone 3D.

- **Key figures:** [3-lane MOBIL comparison](phase4_multilane/figures/phase4_multilane_comparison.png) · [3-lane space-time diagram](phase4_multilane/figures/phase4_lane_spacetime.png)
- **Reproduce:** `python phase4_multilane/run_benchmarks.py`

---

## 4. Phase 5A (PR #19–#20) — Real US-101 Trajectory Smoothing & Driver Calibration

To replace hand-set human driver parameters with real driving data, we loaded the NGSIM US-101 dataset (45 minutes of 10 Hz car trajectories across 5 lanes), smoothed positions with the Thiemann et al. (2008) symmetric exponential moving average (`T = 1.0 s`), and fit individual IDM parameter rows `(v0, T, s0, a_max, b)` to real leader-follower pairs (`results/phase5/idm_calibrated.json`). What worked was capturing realistic human heterogeneity (median headway, acceleration, and braking distributions that reproduce real car-following trajectories cleanly); what did not work was expecting calibrated drivers to behave like the old hand-set defaults—on the 50 cars/km ring, calibrated drivers were slightly faster (**31.2** vs. **27.7 km/h**) and braked far less often (**57.2** vs. **363.7** hard brakes) because they do not form jams as abruptly at 50 cars/km.

- **Key figures:** [NGSIM smoothing before/after](phase5_trajectories/figures/ngsim_smoothing_before_after.png) · [IDM calibration fit](phase5_trajectories/figures/idm_calibration_fit.png)
- **Reproduce:** `python phase5_trajectories/loader.py && python phase5_trajectories/calibrate_idm.py`

---

## 5. Phase 5B (PR #21–#22) — Ring Wave Validation & the ~2× Ring Overshoot

We compared simulated 2 km ring waves (30 paired seeds, full 3,600 s runs with 3,400 s scored) against real US-101 waves using the exact same space-time speed-grid method on both sides. What worked was **backward wave speed**: calibrated drivers at 50 cars/km matched real US-101 Period 3 within 4% (**−15.96 ± 0.42** vs. **−15.40 ± 1.47 km/h**, compared with **−10.92 km/h** for old defaults), and time spent crawling under 20 km/h was close (**22.0%** vs. **18.2%** real). What did not work was wave **amplitude** on long ring runs: once jams finished growing, calibrated drivers overshot real US-101 speed drop by **~2×** (**65.2** vs. **30.6 km/h** real; speed spread **22.9** vs. **11.7 km/h** real), showing that PR #21's tight 400 s match was an early-transient artifact. We also replaced the 400 s FFT period estimator with a detrended autocorrelation estimator and marked **oscillation period as diagnostic only**, because on a closed ring the period is just the ring lap time (`2,000 m / wave speed`) divided by the jam count, not an open-highway property.

- **Key figures:** [Real vs. simulated space-time waves](phase5_trajectories/figures/wave_validation_spacetime.png) · [Density sweep](phase5_trajectories/figures/density_sweep.png)
- **Reproduce:** `python phase5_trajectories/wave_validation.py && python phase5_trajectories/density_sweep.py`

---

## 6. Phase 5C (PR #23) — Open-Road 20-Car Replay Behind Real US-101 Leaders (Null Result for AVs)

To test whether the ~2× ring overshoot came from the closed loop or from the driver model, we replayed 20 simulated followers on a straight open road (no ring) behind 10 real US-101 stop-and-go leaders (100 replays per setup) and compared them against real US-101 follower chains behind the same leaders. What worked was diagnosing the overshoot: on the open road, the calibrated speed-drop overshoot shrank from **2.13×** on the ring down to **1.13×** (**27.6** vs. **24.5 km/h** real; speed spread **1.17×**, **10.4** vs. **8.9 km/h**), proving the 2× ring overshoot is mostly a **ring-geometry effect** with a smaller driver-model part. What did **not** work was AV wave damping in this short open-road platoon: calibrated human followers already smoothed out the leader's wave on their own (last-5-car amplitude **0.606×** the leader), and adding 1 or 2 AVs slightly *increased* amplitude (**0.632×**, **0.663×**) and hard brakes (**53.9 → 60.8 → 63.7**); Cloud Look-Ahead had almost nobody in its 250–550 m look-ahead window ahead of the short platoon, so it behaved identically to local FollowerStopper.

- **Key figure:** [Open-road 20-car replay & amplitude diagnosis](phase5_trajectories/figures/open_road_replay.png)
- **Reproduce:** `python phase5_trajectories/open_road_replay.py`

---

## 7. Phase 5C-EXT (PR #24) — 5 km Open-Road On-Ramp Bottleneck & Safety-Shield Audit

To give AVs a fair open-road test with a real growing jam and full traffic inside the 250–550 m look-ahead window (100% fill), we built a 5 km straight single-lane road with constant main-line inflow (1,750 veh/h) and a 3 km on-ramp injecting cars at low (120), medium (300), and high (480 veh/h) merge rates (30 paired seeds, fixed-detector throughput at 3.5 km). What worked was **Cloud Look-Ahead (10% AV)**: once there was a real bottleneck to damp, it stopped the capacity drop at Medium (**+251.5 ± 50.5 veh/h** at `tau = 2 s`, peak upstream drop **71.7 → 16.2 km/h**) and cut the jam in half at High (**+265.5 ± 43.9 veh/h**, travel time **−22.5 ± 5.8 s**, peak wave drop **83.3 → 42.2 km/h**, hard brakes down **86%**). What did **not** work was local-only FollowerStopper at High (**−63.0 ± 54.5 veh/h**, **+280** hard brakes) and the old Resilient Cloud (**−43.5** to **−164.5 veh/h**) because normal on-ramp merges tripped its permanent cut-in alert. Our safety-shield audit showed that **97%** of Part 3C hard brakes and **73%** of High-bottleneck all-human hard brakes were shield overrides on calibrated human cars; excluding shield-triggered brakes made Part 3C's 2-AV hard-brake penalty statistically flat (**+0.8 ± 0.9**) and left every bottleneck controller ranking unchanged.

- **Key figures:** [Open-road bottleneck comparison](phase5_trajectories/figures/open_road_bottleneck.png) · [Safety-shield audit](phase5_trajectories/figures/safety_shield_audit.png)
- **Reproduce:** `python phase5_trajectories/open_road_bottleneck.py`

---

## 8. Phase 5D (PR #25) — Fixed Resilient Cloud, Robustness Sweep, Low-Merge Trade-Off, and US-101 Sanity Check

We fixed Resilient Cloud by making its cut-in detector **merge-aware** (ignoring ramp-vehicle front-gap drops within ±100 m of the 3 km merge) and **temporary** (expiring 10 s after the last non-merge detection), ran a High-merge robustness sweep for Cloud Look-Ahead (30 paired seeds, 0 collisions), diagnosed the small Low-merge throughput dip, and sanity-checked the all-human bottleneck against real US-101 near the Ventura Blvd on-ramp. What worked: **Fixed Resilient Cloud** ignored 1.8–27.8 normal ramp merges per run, fired **0.00** false alerts, and matched Cloud Look-Ahead (`tau = 2 s`) **identically (0.0 ± 0.0 veh/h difference)** across all merge rates and AV shares (High 10% AV: **1,724.2 ± 55.3 veh/h**, up from **1,294.2** in PR #24). In the High-merge robustness sweep, the **smallest statistically significant AV share is 5%** (**+27.0 ± 18.2 veh/h**; 1% and 2% were flat at **−5.8 ± 8.3** and **−10.2 ± 13.5 veh/h**), scaling to **+265.5 ± 43.9** (10%), **+430.2 ± 50.8** (15%), and **+533.2 ± 33.9 veh/h** (20%); gains stayed strong up to **10 s** cloud delay (**+204.5 ± 43.9 veh/h**), **30%** dropped cloud updates (**+246.2 ± 43.0 veh/h**), and across **100–400 m** (**+149.2 ± 50.0**), **250–550 m** (**+265.5 ± 43.9**), and **500–1000 m** (**+269.8 ± 38.9 veh/h**, all 100% window fill). Two honest caveats / trade-offs: (1) at the **Low merge rate** (free flow), 10% Cloud Look-Ahead slightly lowers detector throughput by **−17.0 ± 5.4 veh/h** because AVs leave larger front gaps (**56.8 ± 2.2** vs. **44.7 ± 0.5 m**, **2.46 ± 0.10** vs. **1.86 ± 0.01 s** headway) and cruise ~2.6 km/h slower, storing **+1.93** extra cars on the 0–3.5 km road over the 480 s window with identical inflow; and (2) in the **US-101 Ventura on-ramp sanity check**, the all-human High bottleneck's backward wave speed (**−12.43 ± 0.62 km/h**) closely matches the US-101 15-lane-period average (**−12.28 ± 2.70 km/h**) and Ventura-adjacent Lane 5 (**−13.5** to **−13.8 km/h**, ~20% slower than Period 2–3 all-lane **−15.4 km/h**), **but its upstream queue grows much faster** than real US-101 (**+2.94 ± 0.43 km/h** on the matched 560 m window and **+10.44 ± 0.40 km/h** on the full 3 km corridor vs. **+0.52 ± 0.11** to **+1.21 ± 0.09 km/h** on real 5-lane US-101), because forcing 2,230 veh/h into a single lane with no off-ramp or adjacent lanes is a much steeper stress test than real 5-lane morning buildup.

- **Key figures:** [Fixed Resilient Cloud & robustness sweep](results/phase5/bottleneck_robustness.png) · [All-human bottleneck vs. real US-101 sanity check](results/phase5/bottleneck_us101_sanity.png)
- **Reproduce:** `python phase5_trajectories/bottleneck_robustness.py && python phase5_trajectories/bottleneck_us101_sanity.py`

---

## 9. Phase 5E — Stress-Testing the PR #25 Fixes (Cut-Ins, Merge-Map Ablation, Realistic 2-Lane Bottleneck, and Free-Flow Tweak)

We stress-tested every fix from PR #25 under harsher and more realistic conditions (same calibrated driver bank, safety shield, paired seeds, 95% Student-*t* CIs, and **0 collisions** across all 1,150 runs, written to `results/phase5e/`). **(1) Real cut-ins:** On the Phase 3 1-lane forced cut-in ring (30 seeds), Fixed Resilient Cloud (10 s temporary alert) kept essentially all of the old cut-in recovery (**1,383.7 ± 75.6** at 5% AV, **+139.9 ± 77.5 veh/h** vs. undefended Cloud; **1,378.4 ± 93.5** at 10% AV, **+353.2 ± 104.0 veh/h**; hard brakes cut **81.2%** and **78.1%** vs. all-human, statistically tied with the old permanent latch). On the Phase 4 3-lane MOBIL ring (10 seeds), 5% AV improved (**7,410.6 ± 24.8 veh/h**, 0/10 churn), **but at 10% AV weaving churn was NOT eliminated**: seeds 43 and 46 still churned (**2/10 seeds**, **35.6 ± 54.5** hard brakes, **81.1 ± 124.1** cut-ins, **7,372.9 ± 261.5** vs. **7,545.8 ± 43.2 veh/h** for plain Cloud Look-Ahead) because rapid weaving continuously re-arms the 10 s timer before it can expire. **(2) Merge-awareness ablation (High merge, 10% AV, 30 seeds):** Exact map (`0 m`, `±100 m`), position errors of **±50 m** and **±100 m**, and ignore widths of **±50 m** and **±200 m** all kept **0.00** false alerts and full **1,724.2 ± 55.3 veh/h** (**+265.5 ± 43.9** vs. all-human); however, **±200 m** map errors or **no merge map at all** (10 s temporary alert only) fired **19.13 ± 1.42** false alerts/run and collapsed throughput to **1,473.2 ± 33.2 veh/h** (**−251.0 ± 43.2** vs. exact map; **+14.5 ± 21.7** vs. all-human, not significant), showing that ~100 m merge-map accuracy is load-bearing. **(3) Realistic US-101-matched bottleneck (30 seeds):** Even lowering 1-lane main-line inflow to 1,500 or 1,600 veh/h at High merge still grew the queue 3–4× faster than real US-101 (**+3.18 ± 0.69** and **+4.54 ± 0.37 km/h** on the 560 m window); adding a **2-lane MOBIL bottleneck** (1,650 veh/h/lane + 480 veh/h right-lane ramp) matched real US-101 queue growth squarely (**+0.80 ± 0.42 km/h** on 560 m, **+0.82 ± 0.44 km/h** on 3 km vs. real US-101 **+0.52 to +1.21 km/h**). On that realistic 2-lane bottleneck, **the single-lane +265.5 veh/h gain shrinks substantially**: 10% Cloud Look-Ahead still gives a statistically significant gain (**3,687.2 ± 28.7** vs. **3,612.8 ± 60.5 veh/h** all-human, **+74.5 ± 48.5** total or **+37.2 ± 24.2 veh/h/lane**, cutting peak upstream drop from **32.2** to **15.2 km/h** and hard brakes from **181.5** to **153.3**), while 5% Cloud Look-Ahead is flat (**−24.8 ± 59.5**), local FollowerStopper is mildly positive (**+57.5 ± 42.9** at 5%, **+43.5 ± 43.9** at 10%), and **Fixed Resilient Cloud hurts flow** (**−118.0 ± 54.5** at 5%, **−52.8 ± 51.9 veh/h** at 10%) because natural MOBIL lane changes outside the ramp zone trigger **79.8–152.8** alerts/run and extra weaving. **(4) Low-merge headway-cap tweak (10% AV, 30 seeds):** Capping AV free-flow headway at **1.85 s** when downstream speed ≥ 64.8 km/h eliminated the **−17.0 ± 5.4 veh/h** Low-merge dip (**1,848.2 ± 8.8**, **+8.5 ± 6.1** vs. all-human), **but hurt High merge by −78.0 ± 45.5 veh/h** (**1,646.2 ± 64.5**, still **+187.5 ± 54.2** vs. human) and nearly doubled hard brakes (**94.5 → 183.5**), so we keep the original Cloud Look-Ahead controller unchanged as default.

- **Key figures:** [Cut-in ring & 3-lane MOBIL validation](results/phase5e/cutin_ring_and_3lane.png) · [Merge-awareness ablation](results/phase5e/merge_awareness_ablation.png) · [Realistic 2-lane bottleneck & free-flow tweak](results/phase5e/realistic_bottleneck_comparison.png)
- **Reproduce Part 1 (Phase 3 & Phase 4 cut-in validation):** `python phase5_trajectories/phase5e_cutin_validation.py`
- **Reproduce Part 2 (Merge-awareness ablation):** `python phase5_trajectories/phase5e_merge_ablation.py`
- **Reproduce Parts 3 & 4 (Realistic 2-lane bottleneck & low-merge tweak):** `python phase5_trajectories/phase5e_realistic_bottleneck.py`
