# Phantom Jams

[![CI](https://github.com/DuckyMaster546/phantom-jams/actions/workflows/ci.yml/badge.svg)](https://github.com/DuckyMaster546/phantom-jams/actions/workflows/ci.yml)
[![License: Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![Release: v2.0.0](https://img.shields.io/badge/Release-v2.0.0-green.svg)](https://github.com/DuckyMaster546/phantom-jams/releases/tag/v2.0.0)

A US-101-calibrated traffic simulator that tests whether a small share of cloud-connected self-driving cars can smooth phantom traffic jams.

[7-Page Paper (PDF)](paper/phantom_jams.pdf) · [Live Visualizer](https://duckymaster546.github.io/phantom-jams/) · [Full Results](RESULTS.md)

---

## The Question and the Short Answer

**Can a small share of connected self-driving cars smooth out phantom traffic jams, and does that still hold up when you make the road and drivers realistic?**

I'm a CS&E student at UCLA. I started this project because of stop-and-go traffic on the 405 and 101, where cars slow to a crawl and then speed up again with no crash or exit in sight. Those are phantom jams. The idea I wanted to test is simple: if a few self-driving cars can see slow traffic ahead and ease off early, maybe they can stop those waves from forming for everyone behind them.

**Short answer, in simulation:** on my most realistic road, a 2-lane bottleneck whose queue grows at the same rate as real US-101 (though traffic there is much lighter than real US-101, about 87 vs 31 km/h average), putting **10% Cloud Look-Ahead AVs** into traffic adds **`+74.5 ± 48.5 veh/h`** of throughput and halves the worst upstream slowdown, from **`32.2 → 15.2 km/h`**. The gain still holds with a **10 s cloud delay** and with **30% of updates dropped**, and there were **0 collisions** across all runs.

> **What this does and doesn't prove**
> - This is **simulation only**. There are no real AVs and no field test.
> - **The 2-lane headline is mild congestion, not large sustained waves:** without AVs, mean speed is `87.4 km/h` over 3 km (`79.5 km/h` on the 560 m merge window), median time below `20 km/h` is `0.0%` (mean `1.2%` / `5.1%` vs. `18.2%` on US-101 and `19.1%` on I-24), and clean backward waves (`R² ≥ 0.5`) appear on only `1/30` seeds over 3 km (`7/30` over 560 m). The `+74.5 ± 48.5 veh/h` result shows a throughput gain in mild congestion, not proof of removing large stop-and-go waves.
> - All calibration and validation come from **one corridor and one dataset** (NGSIM US-101).
> - **2% and 5% AVs do not move throughput** on the realistic road. It takes at least 10%.
> - My cut-in-defended controller, **Resilient Cloud, fails in multi-lane traffic**, because normal lane changes look like cut-ins.
> - The roads are simplified (1–2 lanes and one on-ramp), the controllers are hand-designed, and cloud communication is modeled as a delay plus dropped updates.

---

## The Journey: How the Project Evolved, and What Broke Along the Way

### Step 1: The real freeway sensors were mostly filled-in data

**What I tried:** I started with public Caltrans PeMS data, which reports speed from loop detectors in the road every 5 minutes. I wanted to find real backward-moving jam waves on I-405 Sepulveda Pass and LA US-101.

**What I realized:** Most of that data wasn't measured. On I-405 Sepulveda Pass, **95.2%–100%** of detector readings were offline and filled in by Caltrans from historical averages, and on LA US-101 it was **90.8%–93.3%**. Those averages are smooth, so they erase short stop-and-go waves. Across 50 corridor-days on five freeways, only **1** candidate backward wave showed up. That forced me to switch to real car-by-car trajectories from **NGSIM US-101**, recorded at 10 Hz.

*Figure: [observed-share heatmap across corridors](results/phase1_multicorridor/pct_observed_heatmap.png) · Reproduce: `python phase1_pems/analyze_multicorridor.py`*

### Step 2: Early ring-road demos looked great, then I calibrated to real drivers

**What I tried:** I built 1-lane and 3-lane simulators where human drivers follow the Intelligent Driver Model (IDM) and change lanes with MOBIL. I added three AV controllers behind a shared safety shield that keeps cars from colliding:
- **FollowerStopper**, which only reacts to the car directly in front.
- **Cloud Look-Ahead**, which reads the average speed of traffic 250–550 m ahead, with a delay.
- **Resilient Cloud**, which is Cloud Look-Ahead plus a defense against cars cutting in front of it.

On clean ring roads with hand-set drivers, the AVs looked very effective.

**What I realized:** Hand-set drivers aren't real drivers. So I smoothed **6,895 clean car-only US-101 pairs** (`T = 1.0 s`) and fitted zero-delay IDM parameters for each driver, giving a bank of **2,928** drivers. On held-out drivers, the fitted model cut spacing error by **−20.7%** compared with the old defaults. I'm honest about the limits: `v0`, `s0`, and `b` are weakly identified, because congested US-101 traffic rarely reaches free flow.

*Figures: [smoothing before/after](phase5_trajectories/figures/ngsim_smoothing_before_after.png) · [IDM calibration fit](phase5_trajectories/figures/idm_calibration_fit.png) · Reproduce: `python phase5_trajectories/loader.py && python phase5_trajectories/calibrate_idm.py`*

### Step 3: My first wave-speed check looked great, then I caught a bias in my own estimator

**What I tried:** I checked whether the calibrated drivers reproduce real US-101 jams on a 2 km ring road. At first, `measure_waves()` reported a match within 4% (**`−15.96 ± 0.42`** vs. **`−15.40 ± 1.47 km/h`**).

**What I realized:** When I tested `measure_waves()` on synthetic traffic with a known `−20.0 km/h` wave, fixed slow zones and noise pulled it toward grid-aligned speeds like `−12.75`, `−15.25`, and `−16.0 km/h` (**9/30** cases within `1 km/h`, max error **`11.25 km/h`**). I rebuilt the estimator in [`phase6_i24/wave_estimator.py`](phase6_i24/wave_estimator.py) (per-location demeaning, integer cell separations, zero spatial interpolation, block bootstrap CI; **30/30** within `1 km/h`, max error **`0.33 km/h`**). **With the unbiased estimator, the 4% match went away:** real US-101 Period 3 travels backward at **`−19.92 ± 1.35 km/h`**, while my calibrated ring is **`−16.61 ± 0.42 km/h`** (**16.65% slower**; default drivers are **`−10.93 ± 0.04 km/h`**, 45.15% slower). The speed drops on the ring are also about **2.13×** too big (**65.2** vs. **30.6 km/h**); replaying 20 simulated followers behind real US-101 leaders on an open road cut that overshoot to **1.13×**, and showed no AV damping on short platoons. See [`docs/WAVE_SPEED_CORRECTION.md`](docs/WAVE_SPEED_CORRECTION.md).

*Figures: [real vs. simulated waves](phase5_trajectories/figures/wave_validation_spacetime.png) · [open-road replay](phase5_trajectories/figures/open_road_replay.png) · Reproduce: `python phase5_trajectories/wave_validation.py && python phase5_trajectories/open_road_replay.py`*

### Step 4: The 1-lane bottleneck stress test was about 3.5× too generous

**What I tried:** I built a 5 km, 1-lane road with an on-ramp so there would be a real growing jam for the AVs to smooth. At 10% AV, Cloud Look-Ahead gained **`+265.5 ± 43.9 veh/h`**.

**What I realized:** When I compared the all-human queue against real US-101 data near the Ventura Blvd on-ramp, the simulated queue grew much faster: **`+2.94 ± 0.43 km/h`** on the matched 560 m window and **`+10.44 ± 0.40 km/h`** over the full 3 km, versus **`+0.52` to `+1.21 km/h`** on real US-101. Forcing all that traffic into one lane with no way around is a harsh stress test. I now report the `+265.5` result only as a stress test, not as the headline. Earlier, `measure_waves()` also made the 1-lane wave speed look like a match (**`−12.43 ± 0.62`** vs. **`−12.28 ± 2.70 km/h`**); with the unbiased estimator on the congested 560 m window, the 1-lane wave is **`−16.93 ± 1.76 km/h`** vs. real US-101 all-15-lane-periods **`−20.56 ± 0.94 km/h`** (still ~18% slower).

*Figures: [1-lane bottleneck](phase5_trajectories/figures/open_road_bottleneck.png) · [US-101 sanity check](results/phase5/bottleneck_us101_sanity.png) · Reproduce: `python phase5_trajectories/open_road_bottleneck.py && python phase5_trajectories/bottleneck_robustness.py && python phase5_trajectories/bottleneck_us101_sanity.py`*

### Step 5: The realistic 2-lane US-101 bottleneck, which is the real test

**What I tried:** I upgraded to a 2-lane road where drivers can change lanes (MOBIL), with 1,650 veh/h per lane and a 480 veh/h on-ramp, over 30 paired seeds.

**What I realized:** This road matches real US-101 upstream queue growth (**`+0.80 ± 0.42`** vs. **`+0.52` to `+1.21 km/h`**). On it, the headline shrank:
- **10% Cloud Look-Ahead** adds **`+74.5 ± 48.5 veh/h`** (**`+37.2 ± 24.2`** per lane) and halves the worst slowdown (**`32.2 → 15.2 km/h`**).
- **2% and 5% AVs did nothing significant** (**`+25.8 ± 47.6`** and **`−24.8 ± 59.5 veh/h`**).
- Past 10%, throughput flattens (**`+74.8 ± 48.9`** at 15%, **`+84.5 ± 52.6 veh/h`** at 20%), but hard braking keeps falling: **−42%** at 20% AV (181.5 → 105.6 events per run).
- **10 s delay** (**`+91.0 ± 56.6`**) and **30% dropped updates** (**`+74.0 ± 50.1 veh/h`**) still held.

![Realistic 2-lane bottleneck AV-share sweep and robustness](results/phase5f/bottleneck_2lane_robustness.png)

*Reproduce: `python phase5_trajectories/phase5f_2lane_robustness.py`*

### Step 6: What broke in multi-lane traffic (Resilient Cloud)

**What I tried:** Resilient Cloud watches for a sudden drop in the gap in front of an AV, which can mean a cut-in. On one lane, I made it ignore normal on-ramp merges near the ramp, and it worked as long as the merge location is mapped within about **±100 m**. With a **±200 m** map error, or no merge map, flow fell from **1,724.2** to **1,473.2 veh/h**.

**What I realized:** In multi-lane traffic, ordinary lane changes look just like cut-ins, so the alert keeps re-arming. On the 30-seed 3-lane ring, this caused weaving churn on **4/30 seeds** at 10% AV, and Resilient Cloud lost **`−120.9 ± 118.4 veh/h`** compared with plain Cloud Look-Ahead. On the 2-lane bottleneck it also hurt flow (**`−52.8 ± 51.9 veh/h`** at 10% AV). Plain Cloud Look-Ahead had **0/30** churn seeds and added **`+276.7 ± 10.3 veh/h`** at 10% AV on the 3-lane ring. I left Resilient Cloud unfixed on purpose and documented this as open future work.

![Phase 4 3-lane ring, 30-seed rerun](results/phase5f/phase4_30seed.png)

*Reproduce: `python phase5_trajectories/phase5f_phase4_30seed.py`*

### Step 7: Refitting the drivers on a short open section (inconclusive)

**What I tried:** I refit the driver model (`calibrated_v3`) using only US-101 Periods 1 and 2, real individual car lengths, sensible parameter bounds, and shrinkage toward the typical driver. Then I scored it once on Period 3 using a single-lane open-section replay.

**What happened:** It passed **2 of 4** rules: **0 collisions**, and spacing error improved to **`6.35 m`** (`−22.2%` vs old defaults `8.17 m`; random-draw spacing error fell from `11.86 m` to **`6.45 m`**). It failed wave speed (mean `−5.32 km/h`, median run `−15.87 km/h`) and slowdown size (`43.9` vs real `31.2 km/h`). On the 2 km loop at 50 veh/km, **no real wave formed** (`drop = 6.2 km/h`, `<20 km/h = 0.06%`).

**Why honestly:** For crash safety, the test road skipped about half of the cars that merge in mid-section (47–55% in Period 3) while still removing nearly all cars that left. Traffic thinned out in the middle (`51.3` vs real `30.3 km/h`), so even real jams faded — the same flaw hit old defaults and current drivers too. **So the test can't tell us whether the new drivers are good or bad.** Existing defaults stay unchanged. See [`reports/phase6_refit_report.md`](reports/phase6_refit_report.md).

---

## Summary Results

All values are mean ± 95% CI over 30 paired seeds, with 0 collisions. Throughput is in veh/h.

| Setting | Baseline (All-Human) | 10% Cloud Look-Ahead | Key Takeaway |
| --- | --- | --- | --- |
| **1-lane on-ramp stress test** (5 km, 1 lane) | 1,458.8 ± 22.9 | 1,724.2 ± 55.3 (**+265.5 ± 43.9**) | Stress test only. The queue grows much faster than real US-101, which inflates the gain about 3.5×. |
| **Realistic 2-lane US-101 bottleneck** (headline) | 3,612.8 ± 60.5 | 3,687.2 ± 28.7 (**+74.5 ± 48.5**) | Real gain, but needs at least 10% AVs. Worst slowdown halved (32.2 → 15.2 km/h). |
| 2-lane bottleneck, 10 s cloud delay | 3,612.8 ± 60.5 | 3,703.8 ± 23.5 (**+91.0 ± 56.6**) | Still significant with slow cloud updates. |
| 2-lane bottleneck, 30% dropped updates | 3,612.8 ± 60.5 | 3,686.8 ± 33.7 (**+74.0 ± 50.1**) | Still significant with dropped updates. |
| **3-lane MOBIL ring** (30 seeds) | 7,281.0 ± 15.7 | 7,557.8 ± 19.1 (**+276.7 ± 10.3**) | Cloud Look-Ahead works here too, with 0/30 churn seeds. |
| 3-lane ring, **Resilient Cloud** at 10% AV (not Cloud Look-Ahead) | 7,281.0 ± 15.7 | Resilient Cloud: 7,436.8 ± 120.7 (**−120.9 ± 118.4** vs. Cloud) | Fails: churn on 4/30 seeds, because normal lane changes look like cut-ins. |

---

## What's Next: I-24 MOTION

Access to Vanderbilt's **I-24 MOTION** multi-lane trajectory dataset has been approved. Milestone 1 of Phase 6 ([`phase6_i24/`](phase6_i24/), [`reports/i24_data_audit.md`](reports/i24_data_audit.md)) streams westbound trajectories from Tuesday **Nov 29, 2022** (06:00–10:00 `America/Chicago`) directly out of the 5.5 GB zip archive into a local Parquet cache, audits track quality and camera gaps, and builds Edie space-time speed fields (excluding the Pole 25 outage near mile 61.22). **The final wave speeds reported below come from the new unbiased integer-lag estimator** ([`phase6_i24/wave_estimator.py`](phase6_i24/wave_estimator.py)), which replaced `measure_waves()` after we found bias in the old method.

On one real morning (**Nov 29, 2022**, 06:38–09:03 CST, 145 min), clear backward-moving waves appear across all four lanes (`results/phase6_i24/timespace_2022-11-29.png`). Using the unbiased integer-lag estimator (`phase6_i24/wave_estimator.py`, `d in [300, 1200] m`), wave speeds are **`−18.96` to `−21.22 km/h`** across all 4 lanes, both stretches, and all 3 grids (`1s/10m`, `5s/20m`, and `5s/50m` agree within `0.04–0.28 km/h`). That matches real US-101 Period 3 (**`−19.92 ± 1.35 km/h`**), while the calibrated US-101 simulator is **`−16.61 ± 0.42 km/h`** (16.65% slower). Track quality limits are also clear: **49.3%** of WB tracks are shorter than 10 s, **3.4%** of rows fall outside lanes 1–4, and **24.4%** (`142,137`) of tracks overlap another same-lane track at least once (corrected rear-bumper overlap formula). This is one morning only — not yet generalized across the other 9 days.

Note: the CIRCLES 100-CAV field test ran **Nov 14–18, 2022**, before the released Nov 21–Dec 2, 2022 window, so these released days do **not** include the CIRCLES experiment.

Still unknown (later milestones): multi-day wave ranking across all 10 released days, whether enough clean leader-follower pairs survive the track overlaps for IDM recalibration, and how much stop-and-go a realistic 10% connected-AV system can remove on real I-24 mornings. See [`docs/DATA_SOURCES.md`](docs/DATA_SOURCES.md) for terms and the required Gloudemans et al. (2023) citation.

Other open work: telling a dangerous cut-in apart from a normal lane change in multi-lane traffic, for example by combining headway and closing speed with per-vehicle cooldowns.

---

## Final Step (Phase 7): Does Traffic Data Go Bad Before You Reach the Jam?

Real jams move backward at about `20 km/h`, so a traffic report that is a few minutes old points to the wrong spot on the road. I tested whether shifting delayed reports backward at a fixed `20 km/h` (using only data already finished by `t - age`, after fixing a bin-rounding bug) helps predict the speed a car will actually meet ahead.

- **On a fine single-lane I-24 map** (`500 m` ahead, `5 s × 20 m`), raw reports go bad after **`60 seconds`**. The causal `20 km/h` shift helps at `0–120 s` (`−0.68` to `−1.14 km/h`), **but fails at `3 minutes`** (`19.11` vs `19.43 km/h`, CI crosses zero) **and `5 minutes`** (`20.06` vs `21.09`, CI barely crosses zero). At `3 minutes`, the past 15-minute usual speed (`17.61 km/h`) beats both.
- **On commercial-style smoothed reports** (all 4 lanes, `60 s`, `800 m`), the exact same `20 km/h` shift clearly **wins at every age from `0` to `300 s`** (`16.23` vs `18.33 km/h` at 3 min; `17.24` vs `19.49 km/h` at 5 min). Averaging out lane-level noise is what makes the shift work.
- **What did not work:** fine-grid shifting hurts in Lane 4 (`+1.33 km/h`), flips sign if you drop Lane 1 (`+0.39`), breaks if missing shifted cells are scored worst-case (`+10.03 km/h`), and did not beat `as_is` on MAE on the short California camera sections (US-101 and I-80 — `I-80` was run blind once, then rerun after the timing fix). Those `500–560 m` sections also cannot test reports older than about `30 s`.
- **Altamont Pass (I-205 → I-580, Dec 7–11, 2026):** `67.0%` of 5-minute sensor data is actually measured (`WB 69.0%`, `EB 65.1%`), far more than LA/OC freeways (`0.0–43.3%`).

See [`reports/phase7_report.md`](reports/phase7_report.md), [`reports/phase7_extra_checks.md`](reports/phase7_extra_checks.md), and [`docs/PAPER_OUTLINE.md`](docs/PAPER_OUTLINE.md).

---

## Quickstart and Reproducibility

```bash
git clone https://github.com/DuckyMaster546/phantom-jams.git
cd phantom-jams
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

# Full test suite (233 tests, including the paper number check)
pytest -q

# Check every number in the paper against results/
python scripts/check_paper_numbers.py

# Headline figures
python phase5_trajectories/phase5f_2lane_robustness.py
python phase5_trajectories/phase5f_phase4_30seed.py

# Earlier steps
python phase1_pems/analyze_multicorridor.py
python phase5_trajectories/loader.py && python phase5_trajectories/calibrate_idm.py
python phase5_trajectories/wave_validation.py
python phase5_trajectories/open_road_replay.py
python phase5_trajectories/open_road_bottleneck.py
python phase5_trajectories/bottleneck_robustness.py
python phase5_trajectories/phase5e_merge_ablation.py
python phase5_trajectories/phase5e_realistic_bottleneck.py

# Compile the paper (needs pdflatex)
cd paper && pdflatex phantom_jams.tex && pdflatex phantom_jams.tex
```

Docker: `docker pull ghcr.io/duckymaster546/phantom-jams:latest`

The NGSIM US-101 and PeMS raw data are not committed. See [`phase5_trajectories/README.md`](phase5_trajectories/README.md) and [`phase1_pems/README.md`](phase1_pems/README.md) for how to get them.

---

## Repository Map

```text
phantom-jams/
├── .github/workflows/        # CI tests, GitHub Pages, GHCR Docker image on release
├── CITATION.cff              # citation metadata
├── CONTRIBUTING.md
├── LICENSE                   # Apache License 2.0
├── RESULTS.md                # milestone-by-milestone results
├── demo/                     # 30-car ring-road demo
├── paper/                    # 7-page workshop paper (LaTeX + PDF); archive/ has the old write-up
├── scripts/                  # check_paper_numbers.py, i24_loader.py (stub)
├── phase1_pems/              # Caltrans PeMS audit
├── phase2_sim/               # 1-lane loop and baseline AV controllers
├── phase3_resilient/         # forced cut-ins and Resilient Cloud
├── phase3_adversarial/       # fake alerts and brake-checks
├── phase4_multilane/         # 3-lane MOBIL ring
├── phase5_trajectories/      # NGSIM US-101 calibration, validation, bottlenecks
├── results/                  # CSVs, JSONs, and figures
├── tests/                    # 233 tests
└── web/                      # live visualizer
```

## AI Assistance

I used AI coding assistants to help write code, run experiments, and draft documentation. I set the research questions, made the design choices, and reviewed the results myself, including rerunning benchmarks with 30 paired seeds and 95% confidence intervals and keeping every negative result in the repo and the paper.

## References

1. Y. Sugiyama et al., "Traffic jams without bottlenecks—experimental evidence for the physical mechanism of the formation of a jam," *New Journal of Physics* 10, 033001, 2008.
2. M. Treiber, A. Hennecke, and D. Helbing, "Congested traffic states in empirical observations and microscopic simulations," *Physical Review E* 62(2), 1805–1824, 2000.
3. A. Kesting, M. Treiber, and D. Helbing, "General lane-changing model MOBIL for car-following models," *Transportation Research Record* 1999(1), 86–94, 2007.
4. C. Thiemann, M. Treiber, and A. Kesting, "Estimating acceleration and lane-changing dynamics from next generation simulation trajectory data," *Transportation Research Record* 2088(1), 90–101, 2008.
5. FHWA, "Next Generation Simulation (NGSIM) Vehicle Trajectories and Supporting Data (US-101)," 2007. DOI: `10.21949/1504477`.
6. B. K. P. Horn, "Suppressing Traffic Flow Instabilities," *16th IEEE ITSC*, 2013.
7. R. E. Stern et al., "Dissipation of stop-and-go waves via control of autonomous vehicles: Field experiments," *Transportation Research Part C* 89, 205–221, 2018.
8. J. W. Lee et al. (CIRCLES Consortium), "Traffic Control via Connected and Automated Vehicles: An Open-Road Field Experiment with 100 CAVs," *IEEE Control Systems*, 2024.

## License

Apache License 2.0. See [LICENSE](LICENSE). Copyright 2026 Daksh Jain.
