# Phantom Jams on the 405

[![CI](https://github.com/DuckyMaster546/phantom-jams-405/actions/workflows/ci.yml/badge.svg)](https://github.com/DuckyMaster546/phantom-jams-405/actions/workflows/ci.yml)
[![License: Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)

> **Research question:** *Can a small share of self-driving cars still smooth stop-and-go highway traffic when impatient human drivers cut into the gaps they leave, and when the traffic alerts they rely on are delayed or fake?*

**Quick links:**
- **Live Interactive Visualizer:** [duckymaster546.github.io/phantom-jams-405](https://duckymaster546.github.io/phantom-jams-405/) *(100-car loop, live space-time diagram, controller/cut-in/spoofing toggles)*
- **Full Results Summary (one paragraph per milestone):** [`RESULTS.md`](RESULTS.md)
- **Technical Write-Up (4-page PDF):** [`paper/phantom_jams_405.pdf`](paper/phantom_jams_405.pdf)
- **Container Package:** `docker pull ghcr.io/duckymaster546/phantom-jams-405:latest`

> **Phase 5E–5F realistic multi-lane caveats (weakening earlier single-lane claims):** On our US-101-matched **2-lane MOBIL bottleneck** (1,650 veh/h/lane + 480 veh/h right-lane ramp, 30 paired seeds, 0 collisions; queue growth **+0.80 ± 0.42 km/h** vs. real US-101 **+0.52 to +1.21 km/h**), **Cloud Look-Ahead requires at least 10% AV for a statistically significant throughput gain**: 2% (**+25.8 ± 47.6**) and 5% (**−24.8 ± 59.5 veh/h**) are flat, while **10% AV** yields **+74.5 ± 48.5 veh/h** total (**+37.2 ± 24.2 veh/h/lane**—about one-quarter of the steep 1-lane +265.5 veh/h stress test), cuts peak upstream speed drop in half (**32.2 → 15.2 km/h**), and holds under **10 s** cloud delay (**+91.0 ± 56.6**) and **30%** dropped updates (**+74.0 ± 50.1**; scaling to **+84.5 ± 52.6** at 20% AV). **Fixed Resilient Cloud fails in multi-lane traffic:** across 30 paired seeds on the Phase 4 3-lane ring it still triggers weaving churn on **2/30 seeds** at 5% AV and **4/30 seeds** at 10% AV (**−120.9 ± 118.4 veh/h** vs. plain Cloud Look-Ahead, which has **0/30** churn and **7,557.8 ± 19.1 veh/h**), and on the 2-lane bottleneck it lowers flow by **−118.0 ± 54.5** (5% AV) and **−52.8 ± 51.9 veh/h** (10% AV) because natural lane changes keep re-arming the 10 s alert; we leave multi-lane cut-in discrimination as future work. On the 1-lane High bottleneck, merge-awareness tolerates **±100 m** map errors (0 false alerts), but **±200 m** errors or removing the merge map drop flow from **1,724.2** to **1,473.2 veh/h** (**+14.5 ± 21.7**, not significant). Full details in [`RESULTS.md`](RESULTS.md#final-headline).

---

## Headline Findings

Every simulation benchmark uses paired random seeds, 95% Student-*t* confidence intervals, and verified **0 collisions** across all runs.

| Study | Setup | Key Verified Finding | Honest Caveat |
| --- | --- | --- | --- |
| **Phase 1: PeMS Multi-Corridor Audit** | 5 clean weekdays (Nov–Dec 2026) across D7 I-405, D12 I-405, I-10, I-210, US-101 | **95.2%–100%** of Sepulveda Pass I-405 cells were offline (`0% observed`) and silently filled with smooth historical day-of-week templates; across 50 corridor-days, only **1** candidate upstream wave appeared (I-10 WB, −10.51 km/h). | 5-minute loop spacing (2–9 mi live gaps) blurs short-lived stop-and-go waves. |
| **Phases 2–3: 1D Cut-In Tradeoff** | 100 cars, 2 km loop, 30 paired seeds, τ_cloud = 2 s | Without cut-ins, Cloud Look-Ahead boosts flow from **1,362.8** to **1,866.2 veh/hr** (0 hard brakes). With forced cut-ins ON, Cloud Look-Ahead collapses to **1,243.8** (5% AV) and **1,025.3** (10% AV). **Resilient Cloud** recovers **+150.2** (5%) and **+369.1 veh/hr** (10%) and cuts hard brakes by **83%** vs. human. | Resilient Cloud does **not** statistically beat all-human throughput under cut-ins (+31.2 veh/hr, 95% CI [−34.2, +96.7]). |
| **Phase 4: 3-Lane MOBIL Flip** | 3 lanes, 210 cars, 2 km loop, 5 paired seeds, natural lane changes | **The winner flipped.** Plain **Cloud Look-Ahead** beat all-human traffic (**7,414.3** at 5% AV, **7,547.0** at 10% AV vs. **7,282.2** human) and wiped out hard braking (**0.0** at 10% AV). Resilient Cloud matched it on 7/10 runs but triggered lane-change churn on 3/10 runs (up to **73.8** hard brakes, **165.2** cut-ins at 10% AV). | Periodic ring near free flow (69–72 km/h), on-ramp off, 5 seeds (wide CIs on Resilient Cloud). |
| **Adversarial Stress Test** | 100 cars, 7,020 runs, 30 paired seeds, 0–5 attackers | 5 fake-alert cars drop undefended Cloud Look-Ahead from **1,866.2** to **1,502.7 veh/hr**; a **k = 3 consensus filter** blocks them completely (**1,876.9 veh/hr**). Even **1** physical brake-checker drops flow below all-human (**1,144.5 veh/hr**, >100 hard brakes) regardless of filter. | Attackers are spaced evenly around the loop; bunched attackers could outvote *k* = 3. |
| **Phase 5: Calibrated US-101 & Open-Road Bottleneck** | NGSIM US-101 calibrated drivers; 2 km ring, 20-car replay, and 5 km on-ramp bottleneck (30 paired seeds) | Calibrated drivers match real US-101 backward wave speed within 4% (**−16.0** vs **−15.4 km/h**); the 2× ring amplitude overshoot shrinks to **1.13×** on open road. AVs do **not** damp short 20-car replays, but on the 5 km bottleneck **Cloud Look-Ahead** and **Fixed Resilient Cloud** (merge-aware + 10 s expiry) boost High-merge flow by **+265.5 ± 43.9 veh/h** at 10% AV (smallest sig. share: **5%**, **+27.0 ± 18.2**), staying strong up to **10 s** delay and **30%** dropped updates. | **Low-merge trade-off:** in free flow (120 veh/h merge), 10% Cloud Look-Ahead trims detector throughput by **−17.0 ± 5.4 veh/h** because AVs leave larger front gaps (**56.8** vs **44.7 m**, **2.46** vs **1.86 s** headway) and cruise ~2.6 km/h slower, storing ~1.9 extra cars on the 0–3.5 km segment with identical inflow. Also, the single-lane High bottleneck builds a queue much faster than real 5-lane US-101. |

---

## Overview

Stop-and-go traffic waves ("phantom jams") can form on busy freeways with no crash or bottleneck, purely from human reaction delays amplifying small braking events [1]. Classic ring-road experiments [4] and bilateral-control papers [2, 3] show that a small fraction of automated vehicles (AVs) can smooth these waves by holding a steady buffer gap. On a real freeway like Los Angeles's Interstate 405, however, three practical failure modes break single-lane assumptions:

1. **Roadside sensor feeds can be silently broken.** Raw Caltrans PeMS 5-minute files fill offline loop detectors with smooth historical templates that erase real waves.
2. **Large smoothing gaps invite cut-ins.** Impatient human drivers merge into buffer gaps, and defensive heuristics tuned for 1D cut-ins can trigger weaving churn on 3-lane roads.
3. **Shared traffic alerts can be delayed or spoofed.** Real cloud feeds have latency [5], and malicious or faulty vehicles can broadcast fake slowdowns or physically brake-check traffic.

---

## Phase 1: Real Caltrans PeMS Multi-Corridor Audit (Nov–Dec 2026)

> **In plain English:** Before trusting highway sensor data, we checked whether the road sensors on Southern California freeways were actually working. On the I-405 Sepulveda Pass and LA County US-101, almost every sensor was offline, and Caltrans quietly filled the blanks with recycled average speeds that wipe out real traffic waves.

Five clean, non-holiday weekdays (`2026-11-17`, `2026-11-18`, `2026-12-01`, `2026-12-02`, `2026-12-09`) were audited across five corridors using the wave detector in `phase1_pems/` (speed threshold < 45 km/h, upstream band −25 to −10 km/h, *R*² ≥ 0.6). Full CSVs live in [`results/phase1_i405/`](results/phase1_i405/) and [`results/phase1_multicorridor/`](results/phase1_multicorridor/).

| Corridor (5 weekdays, Nov–Dec 2026) | Total Stations | Live ≥50% Obs | Imputed 0%-Obs Cells | Max Live Gap (mi) | Upstream Waves | Key Audit Finding |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| **D7 I-405 Sepulveda Pass** (NB / SB) | 21 / 23 | 0 / 0 | 95.2% / 100.0% | — | 0 / 0 | Offline all 5 days; only 1 NB station (Ventura PM 62.512) at 25% obs; Tuesdays/Wednesdays identical on imputed stations |
| **D12 I-405 Orange County** (NB / SB) | 68 / 70 | 14–28 / 11–19 | 55.9–77.2% | 1.78–2.80 | 0 / 0 | Live; real peak congestion, 1 stationary SB queue (Dec 2, −6.37 km/h, *R*² = 0.81) |
| **D7 I-10** (EB / WB) | 121 / 118 | 25–31 / 31–40 | 66.1–77.7% | 4.33–8.15 | 0 / 1 | Live; 1 candidate upstream wave on WB (−10.51 km/h), 11 stationary queues |
| **D7 I-210** (EB / WB) | 82 / 90 | 34–36 / 31–37 | 53.7–64.4% | 2.85–9.02 | 0 / 0 | Live; highest overall live share (32–43% obs), 4 stationary queues on WB |
| **D7 US-101** (NB / SB) | 89 / 98 | 6–7 / 7–9 | 90.8–93.3% | 21.89–33.60 | 0 / 0 | LA County 0/65 NB & 0/71 SB live; all working loops are in Ventura County |

![Caltrans PeMS District 7 audit of I-405 Sepulveda Pass on 2026-12-02 showing 95-100% imputed templates](results/phase1_i405/sepulveda_pass_2026_12_02_nb_sb.png)

*District 7 I-405 Sepulveda Pass on Wednesday, 2026-12-02. Smooth blocks are 0%-observed PeMS cluster-imputed templates; only NB station 717814 shows live variation.*

---

## Phases 2 & 3: 1D Corridor Benchmarks, Latency, and Cut-In-Resilient Control

> **In plain English:** On a busy 1-lane loop, self-driving cars that look ahead at downstream traffic speed dramatically smooth jams and boost flow—even when the traffic feed lags by 10 seconds. The catch is that impatient humans jump into the big gaps those cars leave, crashing throughput below all-human driving. Our Resilient Cloud controller spots cut-ins and recovers the lost flow while cutting hard braking by 83%, though it does not clearly beat all-human throughput.

Setup: 100 vehicles on a 2,000 m closed loop (50 veh/km), 600 s runs (final 400 s scored), **30 paired seeds**, zero-delay heterogeneous IDM human drivers, 0 collisions across all runs. Full data in [`results/phase2_sim/`](results/phase2_sim/) and [`phase3_resilient/results/`](phase3_resilient/results/).

- **Phase 2 latency & penetration sweep (5% AV, cut-ins OFF):** Bilateral control fails to damp mixed traffic (1,374.3 veh/hr, 597.3 hard brakes vs. all-human 1,362.8 veh/hr, 460.0 hard brakes). FollowerStopper cuts hard brakes (30.8) without raising flow (1,359.9 veh/hr). Cloud Look-Ahead reaches **1,890.1 veh/hr** at τ = 0 s and degrades gracefully under delay: **1,866.2** (τ = 2 s), **1,825.5** (τ = 5 s), **1,743.5** (τ = 10 s), and **1,512.1 veh/hr** (τ = 20 s).
- **Phase 3 cut-in resilience (τ_cloud = 2 s, 30 paired seeds, mean ± 95% CI):**

| Controller | AV Share | Cut-Ins | Throughput (veh/hr) | Δ vs Human (95% CI) | Speed Std (km/h) | Hard Brakes | Cut-Ins / Run |
| --- | ---: | :---: | ---: | ---: | ---: | ---: | ---: |
| Human baseline | 0% | Off / On | 1,362.8 ± 29.9 | — | 29.9 ± 0.9 | 460.0 | 0.0 |
| Cloud Look-Ahead / Resilient | 5% | Off | **1,866.2 ± 31.6** | +503.4 [+473.4, +533.4] | 4.5 ± 0.6 | 0.0 | 0.0 |
| Gap-Ceiling Cloud (hard cap) | 5% | Off | 1,308.3 ± 36.2 | −54.5 | 28.5 ± 0.8 | 542.4 | 0.0 |
| Cloud Look-Ahead | 5% | On | 1,243.8 ± 110.6 | −119.0 [−217.3, −20.7] | 12.5 ± 1.1 | 150.9 | 58.9 |
| **Resilient Cloud (ours)** | 5% | On | **1,394.0 ± 76.1** | +31.2 [−34.2, +96.7] | 15.4 ± 1.9 | **77.9** | 51.8 |
| Cloud Look-Ahead | 10% | On | 1,025.3 ± 145.2 | −337.5 [−469.7, −205.4] | 11.2 ± 1.2 | 115.6 | 99.7 |
| **Resilient Cloud (ours)** | 10% | On | **1,394.3 ± 100.8** | +31.6 [−51.2, +114.3] | 12.4 ± 2.3 | **94.0** | 72.7 |

With cut-ins ON, Resilient Cloud beats plain Cloud Look-Ahead by **+150.2 veh/hr** (95% CI [+80.5, +220.0]) at 5% AV and **+369.1 veh/hr** ([+256.8, +481.4]) at 10% AV, and cuts hard brakes by 80–83% vs. human traffic—while behaving identically to Cloud Look-Ahead when cut-ins are off.

![Phase 3 sensitivity to cut-in threshold and cloud latency, plus throughput vs hard-brake tradeoff](phase3_resilient/figures/phase3_sensitivity_and_tradeoff.png)

---

## Phase 4: Multi-Lane Highway with Natural MOBIL Lane Changes

> **In plain English:** When we switched from fake 1-lane teleports to a real 3-lane highway where human drivers change lanes naturally, the winner flipped. Plain Cloud Look-Ahead beat human drivers and wiped out hard braking at 10% AV, while Resilient Cloud's cut-in detector accidentally set off lane-change chaos on 3 of its 10 runs.

Setup: 3 lanes, 2,000 m periodic highway, 210 vehicles (70 per lane), IDM + MOBIL human lane changes, AVs stay in lane, **5 paired seeds** (25 runs total, 0 collisions, τ_cloud = 2 s). Full data in [`phase4_multilane/results/`](phase4_multilane/results/).

| Controller (3-lane MOBIL, 5 seeds) | Throughput (veh/hr) | Δ vs Human (95% CI) | Mean Speed (km/h) | Speed Std | Hard Brakes | Natural Cut-Ins |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| All-Human (0% AV) | 7,282.2 ± 62.8 | — | 69.36 | 1.58 | 8.0 | 10.4 |
| **Cloud Look-Ahead (5% AV)** | **7,414.3 ± 50.9** | +132.0 [+116.2, +147.9] | 70.61 | 1.18 | 4.0 | 5.8 |
| **Cloud Look-Ahead (10% AV)** | **7,547.0 ± 103.9** | +264.7 [+214.8, +314.7] | 71.88 | 0.78 | **0.0** | **0.2** |
| Resilient Cloud (5% AV) | 7,294.2 ± 296.4 | +12.0 [−336.2, +360.2] | 69.47 | 2.62 | 10.8 | 18.0 |
| Resilient Cloud (10% AV) | 7,201.0 ± 590.1 | −81.2 [−685.7, +523.2] | 68.58 | 2.35 | 73.8 | 165.2 |

![Phase 4 multi-lane MOBIL benchmark comparison](phase4_multilane/figures/phase4_multilane_comparison.png)

---

## Adversarial Stress Test: Fake Slowdown Alerts vs. Physical Brake-Checks

> **In plain English:** If a few cars lie to the traffic cloud and report a fake jam ahead, undefended self-driving cars slow down and lose capacity. A simple consensus check (requiring 3 cars to agree before slowing down) blocks up to 5 liars completely—but if even 1 car physically slams on its brakes, the jam is real and no software filter can stop it.

Setup: 100-car loop, **7,020 runs** across **30 paired seeds**, 0 collisions, τ_cloud = 2 s, 0–5 evenly spaced attackers. Full data in [`phase3_adversarial/results/`](phase3_adversarial/results/).

| Attack Scenario (5% AV, Cloud Look-Ahead) | Attackers | Undefended (Mean) | Median | Consensus (*k* = 3) | Hard Brakes (Cons.) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Clean baseline | 0 | 1,866.2 ± 31.6 | 1,889.1 ± 28.2 | 1,856.3 ± 34.6 | 0.0 |
| Fake slowdown alerts (0 m/s spoof) | 1 | 1,817.2 ± 23.0 | 1,892.2 ± 27.8 | 1,866.6 ± 32.0 | 0.0 |
| Fake slowdown alerts (0 m/s spoof) | 5 | **1,502.7 ± 10.1** | **1,898.4 ± 23.7** | **1,876.9 ± 28.3** | 0.0 |
| Fake alerts + physical brake-checks | 1 | 1,162.9 ± 73.6 | 1,160.8 ± 84.1 | **1,144.5 ± 60.5** | 117.8 |
| Fake alerts + physical brake-checks | 5 | 1,012.6 ± 22.7 | 1,037.5 ± 21.8 | 1,004.6 ± 15.7 | 164.3 |

![Adversarial fake slowdown alerts vs consensus defense](phase3_adversarial/figures/adversarial_attack_defense.png)

---

## Limitations

* **PeMS empirical limits (Phase 1).** District 7 I-405 Sepulveda Pass and LA County US-101 were offline during Nov–Dec 2026 (95–100% imputed). Five-minute averages and 2–9 mile live station gaps hide fine-grained stop-and-go waves.
* **1D closed-loop limits (Phases 2–3).** Phases 2–3 use a single-lane periodic ring with no ramps, grades, or exits, and model cut-ins as instant gap teleports. Cloud speed advisories have delay τ_cloud but no sensor noise or packet loss.
* **Multi-lane benchmark limits (Phase 4).** The 3-lane road is still a periodic ring with the optional on-ramp disabled and runs near free flow (69–72 km/h) rather than deep stop-and-go congestion. AVs never change lanes, and only 5 paired seeds were run (wide CIs on Resilient Cloud). Diagnosing the exact trigger for Resilient Cloud's 3-lane churn remains open work.
* **Adversarial geometry limits.** Attackers were spaced evenly around the loop; coordinated attackers bunched together in one platoon could still outvote the *k* = 3 consensus filter. Physical brake-checks beat every software filter tested.

---

## Quickstart

### Option A: Docker (GitHub Packages)

```bash
docker pull ghcr.io/duckymaster546/phantom-jams-405:latest
docker run --rm ghcr.io/duckymaster546/phantom-jams-405:latest
```

### Option B: Local Python environment

```bash
git clone https://github.com/DuckyMaster546/phantom-jams-405.git
cd phantom-jams-405
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

# Run the full automated test suite (146 tests)
pytest -q

# Run the quick 30-car ring-road demo
python demo/ring_road_demo.py

# Reproduce Phase 2, Phase 3, Phase 4, and Adversarial benchmarks
python phase2_sim/run_phase2.py
python phase3_resilient/run_benchmarks.py
python phase4_multilane/run_benchmarks.py
python phase3_adversarial/run_adversarial.py

# Rebuild the 4-page technical PDF (requires Chrome/Chromium)
python paper/build_paper.py
```

---

## Repository Layout

```text
phantom-jams-405/
├── .github/workflows/
│   ├── ci.yml                       # pytest suite on push & PR
│   ├── pages.yml                    # GitHub Pages deploy for web/
│   └── packages.yml                 # GHCR Docker image build on release
├── Dockerfile                       # python:3.11-slim container image
├── requirements.txt
├── bench_stats.py                   # 95% Student-t CI and paired-difference helpers
├── demo/
│   └── ring_road_demo.py            # 30-car Sugiyama ring-road demo
├── paper/
│   ├── build_paper.py               # reproducible HTML -> PDF builder
│   └── phantom_jams_405.pdf         # 4-page technical write-up
├── phase1_pems/
│   ├── pems_loader.py               # Caltrans PeMS 5-min loader & station health checks
│   ├── wave_detector.py             # connected-component wave front detector
│   ├── analyze_real_i405.py         # D7 Sepulveda Pass & D12 OC I-405 audit
│   ├── analyze_multicorridor.py     # I-10, I-210, US-101 multi-corridor audit
│   └── corridor_audit.py
├── phase2_sim/
│   ├── highway_env.py               # 100-car IDM loop with latency & cut-ins
│   ├── controllers.py               # Bilateral, FollowerStopper, Cloud Look-Ahead
│   └── run_phase2.py
├── phase3_resilient/
│   ├── corridor.py                  # 1D corridor runner & cut-in logging
│   ├── controllers.py               # Gap-Ceiling Cloud & Resilient Cloud
│   ├── run_benchmarks.py
│   ├── plots.py
│   ├── results/                     # phase3_benchmarks.csv, phase3_summary.json
│   └── figures/                     # phase3_resilience_comparison.png, phase3_sensitivity_and_tradeoff.png
├── phase3_adversarial/
│   ├── corridor.py                  # spoofed alerts, brake-checks, consensus defense
│   ├── run_adversarial.py
│   ├── plots.py
│   ├── results/                     # adversarial_benchmarks.csv, adversarial_summary.json
│   └── figures/                     # adversarial_attack_defense.png, adversarial_spacetime.png
├── phase4_multilane/
│   ├── mobil.py                     # MOBIL natural lane-change incentive & safety checks
│   ├── corridor.py                  # 3-lane 210-car highway simulator
│   ├── controllers.py               # multi-lane Cloud Look-Ahead & Resilient Cloud
│   ├── run_benchmarks.py
│   ├── plots.py
│   ├── results/                     # phase4_benchmarks.csv, phase4_summary.json
│   └── figures/                     # phase4_multilane_comparison.png, phase4_lane_spacetime*.png
├── results/
│   ├── phase1_i405/                 # verified I-405 PeMS CSVs & heatmaps
│   ├── phase1_multicorridor/        # verified multi-corridor CSVs & heatmaps
│   └── phase2_sim/                  # verified Phase 2 CSVs & plots
├── tests/
│   ├── conftest.py
│   ├── test_multicorridor.py
│   ├── test_rigor.py
│   ├── test_phase3.py
│   ├── test_phase3_adversarial.py
│   ├── test_phase4_multilane.py
│   └── test_phase4_benchmarks.py
└── web/
    ├── index.html                   # live GitHub Pages interactive visualizer
    ├── sim.js
    ├── app.js
    └── style.css
```

---

## How This Was Built

I used AI coding assistants during development to help write code, run experiments, and draft documentation. I drove the research questions, design choices, validation checks, and scientific review myself, including the decision to rerun the benchmarks with 30 paired seeds and 95% confidence intervals and to report where the results do not beat all-human traffic.

## References

1. Y. Sugiyama et al., "Traffic jams without bottlenecks—experimental evidence for the physical mechanism of the formation of a jam," *New Journal of Physics* 10, 033001, 2008. [iopscience.iop.org](https://iopscience.iop.org/article/10.1088/1367-2630/10/3/033001)
2. B. K. P. Horn, "Suppressing Traffic Flow Instabilities," *16th IEEE International Conference on Intelligent Transportation Systems (ITSC)*, 2013. [Author PDF](https://people.csail.mit.edu/bkph/articles/Suppressing_Traffic_Flow%20Instabilities_IEEE_ITS_2013.pdf)
3. B. K. P. Horn and L. Wang, "Wave Equation of Suppressed Traffic Flow Instabilities," *IEEE Transactions on Intelligent Transportation Systems* 19(9), 2955–2964, 2018.
4. R. E. Stern et al., "Dissipation of stop-and-go waves via control of autonomous vehicles: Field experiments," *Transportation Research Part C: Emerging Technologies* 89, 205–221, 2018. [arXiv:1705.01693](https://arxiv.org/abs/1705.01693)
5. J. W. Lee et al. (CIRCLES Consortium), "Traffic Control via Connected and Automated Vehicles: An Open-Road Field Experiment with 100 CAVs," *IEEE Control Systems*, 2024. [arXiv:2402.17043](https://arxiv.org/abs/2402.17043)
6. M. Ameli, S. McQuade, J. W. Lee, et al., "Designing, simulating, and performing the 100-AV field test for the CIRCLES consortium," 2024. [arXiv:2404.15533](https://arxiv.org/abs/2404.15533)

## License

Licensed under the Apache License, Version 2.0 (see [LICENSE](LICENSE)). Copyright 2026 Daksh Jain.
