# Phantom Jams

[![CI](https://github.com/DuckyMaster546/phantom-jams/actions/workflows/ci.yml/badge.svg)](https://github.com/DuckyMaster546/phantom-jams/actions/workflows/ci.yml)
[![License: Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)

I'm a CS&E student at UCLA, and I started this project out of a pretty ordinary LA frustration: sitting in stop-and-go waves on the 405 and 101 where traffic crawls to a halt and then opens up with no crash anywhere in sight. I wanted to test a concrete question in simulation—can a small share of connected self-driving cars actually smooth out those phantom jams and raise highway throughput, and what breaks when you stop using clean toy rings and add real human driving data, lane changes, on-ramp merges, and delayed or dropped updates?

Along the way, the project forced me to walk back several early claims. Public Caltrans loop sensors on the 405 Sepulveda Pass and LA County US-101 turned out to be 90–100% filled in with historical averages, so I switched to real 10 Hz vehicle trajectories from NGSIM US-101 to calibrate the human drivers. Then I found that closed-loop ring roads exaggerate wave amplitude by about 2×, that a steep single-lane bottleneck inflates AV throughput gains by roughly 3.5×, and that my own cut-in-defended controller fails in multi-lane traffic because normal lane changes look like cut-ins. Everything below—both what worked and what broke—is reported with paired random seeds, 95% confidence intervals, zero collisions across all runs, and automated verification checks.

**Quick links:**
- **Workshop Paper (7-page PDF):** [`paper/phantom_jams.pdf`](paper/phantom_jams.pdf) · [LaTeX source](paper/phantom_jams.tex)
- **Full Results Summary (one section per milestone):** [`RESULTS.md`](RESULTS.md)
- **Live Interactive Visualizer:** [duckymaster546.github.io/phantom-jams](https://duckymaster546.github.io/phantom-jams/) *(100-car loop, live space-time diagram, controller/cut-in/spoofing toggles)*
- **Container Package:** `docker pull ghcr.io/duckymaster546/phantom-jams:latest`

> **Phase 5E–5F realistic multi-lane caveats (weakening earlier single-lane claims):** On our US-101-matched **2-lane MOBIL bottleneck** (1,650 veh/h/lane + 480 veh/h right-lane ramp, 30 paired seeds, 0 collisions; queue growth **+0.80 ± 0.42 km/h** vs. real US-101 **+0.52 to +1.21 km/h**), **Cloud Look-Ahead requires at least 10% AV for a statistically significant throughput gain**: 2% (**+25.8 ± 47.6**) and 5% (**−24.8 ± 59.5 veh/h**) are flat, while **10% AV** yields **+74.5 ± 48.5 veh/h** total (**+37.2 ± 24.2 veh/h/lane**—about one-quarter of the steep 1-lane +265.5 veh/h stress test), cuts peak upstream speed drop in half (**32.2 → 15.2 km/h**), and holds under **10 s** cloud delay (**+91.0 ± 56.6**) and **30%** dropped updates (**+74.0 ± 50.1**; scaling to **+84.5 ± 52.6** at 20% AV). **Fixed Resilient Cloud fails in multi-lane traffic:** across 30 paired seeds on the Phase 4 3-lane ring it still triggers weaving churn on **2/30 seeds** at 5% AV and **4/30 seeds** at 10% AV (**−120.9 ± 118.4 veh/h** vs. plain Cloud Look-Ahead, which has **0/30** churn and **7,557.8 ± 19.1 veh/h**), and on the 2-lane bottleneck it lowers flow by **−118.0 ± 54.5** (5% AV) and **−52.8 ± 51.9 veh/h** (10% AV) because natural lane changes keep re-arming the 10 s alert; multi-lane cut-in discrimination remains open future work. On the 1-lane High bottleneck, merge-awareness tolerates **±100 m** map errors (0 false alerts), but **±200 m** errors or removing the merge map drop flow from **1,724.2** to **1,473.2 veh/h** (**+14.5 ± 21.7**, not significant). Full details in [`RESULTS.md`](RESULTS.md#final-headline).

---

## Headline Findings

Every simulation benchmark uses paired random seeds, 95% Student-*t* confidence intervals, and verified **0 collisions** across all runs.

| Study | Setup | Key Verified Finding | Honest Caveat |
| --- | --- | --- | --- |
| **Phase 1: PeMS Multi-Corridor Audit** | 5 weekdays (Nov–Dec 2026) across D7 I-405, D12 I-405, I-10, I-210, US-101 | **95.2%–100%** of Sepulveda Pass I-405 cells and **90.8%–93.3%** of LA US-101 cells were offline and silently imputed; across 50 corridor-days, only **1** candidate upstream wave appeared (I-10 WB, −10.51 km/h). | 5-minute loop averages and 2–9 mi live gaps hide short-lived stop-and-go waves. |
| **Phase 5A–5C: US-101 Calibration & Ring Overshoot** | 2,928 calibrated IDM drivers from 6,895 clean NGSIM US-101 pairs; 2 km ring & 20-car open-road replays | Backward wave speed matches real US-101 within 4% (**−15.96 ± 0.42** vs. **−15.40 ± 1.47 km/h**). The ~2× ring amplitude overshoot shrinks from **2.13×** to **1.13×** on open-road replays. | AVs do **not** damp short 20-car open-road replays; `v0`, `s0`, and `b` are weakly identified in congested US-101 data. |
| **Phase 5C-EXT & 5D: 1-Lane Bottleneck Stress Test** | 5 km, 1-lane road (1,750 + 480 veh/h merge), 30 paired seeds | 10% Cloud Look-Ahead and Fixed Resilient Cloud boost flow by **+265.5 ± 43.9 veh/h** (smallest sig. share: **5%**, **+27.0 ± 18.2**), holding up to **10 s** delay and **30%** drops. | Steep stress test: upstream queue grows 3–4× faster than real US-101. Free-flow Low merge has a **−17.0 ± 5.4 veh/h** headway dip. |
| **Phase 5E–5F: Realistic 2-Lane US-101 Bottleneck (Headline)** | 5 km, 2-lane MOBIL road (1,650/lane + 480 veh/h ramp), 30 paired seeds | Matches real US-101 queue growth (**+0.80 ± 0.42** vs. **+0.52 to +1.21 km/h**). **10% Cloud Look-Ahead** raises flow by **+74.5 ± 48.5 veh/h** (**+37.2 ± 24.2/lane**), halves peak slowdown (**32.2 → 15.2 km/h**), and holds at **10 s** delay (**+91.0 ± 56.6**) and **30%** drops (**+74.0 ± 50.1**). | Requires **≥10% AV** (2% and 5% are not significant). Fixed Resilient Cloud hurts flow (**−52.8** to **−118.0 veh/h**). |
| **Phase 4 / 5F: 3-Lane MOBIL Ring (30 Seeds)** | 3 lanes, 210 cars, 2 km loop, 30 paired seeds (`42..71`) | Plain **Cloud Look-Ahead** beats all-human at 5% (**+131.1 ± 6.5**) and 10% AV (**+276.7 ± 10.3 veh/h**, **0.1** hard brakes, **0/30** churn). | **Fixed Resilient Cloud fails**: triggers weaving churn on **2/30** seeds (5% AV) and **4/30** seeds (10% AV, **−120.9 ± 118.4 veh/h** vs. Cloud). |
| **Phases 2–3: 1D Forced Cut-Ins & Adversarial Alerts** | 100-car loop, 30 paired seeds (7,020 adversarial runs) | A **k = 3 consensus filter** and median defense block up to 5 fake-alert spoofers (**1,876.9** and **1,898.4** vs. **1,502.7 veh/h** undefended). Fixed Resilient Cloud recovers **+139.9** (5%) and **+353.2 veh/h** (10%) under forced 1D cut-ins. | Physical brake-checks break all software filters (**1,144.5 veh/h**). |

![Realistic 2-lane US-101-matched bottleneck AV-share sweep and delay/drop robustness](results/phase5f/bottleneck_2lane_robustness.png)

*Phase 5F realistic 2-lane US-101-matched bottleneck (30 paired seeds, 0 collisions): 10% Cloud Look-Ahead is the smallest statistically significant AV share (+74.5 ± 48.5 veh/h) and holds under 10 s cloud delay and 30% dropped updates.*

![Phase 4 3-lane MOBIL ring 30-seed rerun](results/phase5f/phase4_30seed.png)

*Phase 5F 30-seed rerun of the Phase 4 3-lane MOBIL ring: plain Cloud Look-Ahead achieves 0/30 churn and +276.7 ± 10.3 veh/h at 10% AV, while Fixed Resilient Cloud still triggers weaving churn on 4/30 seeds.*

---

## Limitations & Next Step

- **Simulation only:** There are no real AV hardware tests or field deployments here, and all calibration and validation currently come from one corridor and dataset (NGSIM US-101, 45 minutes).
- **Simplified road geometry:** The bottlenecks model 1–2 mainline lanes with a single on-ramp, with no off-ramps, grades, or full 5-lane weaving.
- **Unsolved multi-lane cut-in detection:** Telling a hostile cut-in apart from a normal MOBIL lane change without triggering weaving churn is still open future work.
- **Controller & V2X abstractions:** The AV controllers are hand-designed rather than learned, and V2X connectivity is approximated as a fixed latency plus i.i.d. dropped updates.

**Next step:** I've requested access to Vanderbilt's **I-24 MOTION** multi-lane trajectory dataset (Nashville, TN) to test whether the US-101 driver calibration generalizes to a second corridor and to measure real multi-lane lane-change and cut-in behavior for the multi-lane cut-in problem. A loader interface stub is ready in [`scripts/i24_loader.py`](scripts/i24_loader.py) (pending dataset approval).

---

## Quickstart & Reproduction

### Option A: Docker (GitHub Packages)

```bash
docker pull ghcr.io/duckymaster546/phantom-jams:latest
docker run --rm ghcr.io/duckymaster546/phantom-jams:latest
```

### Option B: Local Python Environment

```bash
git clone https://github.com/DuckyMaster546/phantom-jams.git
cd phantom-jams
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

# Run the full automated test suite (233 tests, including paper number verification)
pytest -q

# Verify every number and 95% CI in paper/phantom_jams.tex against results/ JSON & CSVs
python scripts/check_paper_numbers.py

# Quick 30-car Sugiyama ring-road demo
python demo/ring_road_demo.py

# Reproduce the Phase 5F headline figures & tables
python phase5_trajectories/phase5f_2lane_robustness.py
python phase5_trajectories/phase5f_phase4_30seed.py

# Reproduce earlier milestones (Phases 1–5E)
python phase1_pems/run_multicorridor.py
python phase2_sim/run_phase2.py
python phase3_resilient/run_benchmarks.py
python phase3_adversarial/run_adversarial.py
python phase4_multilane/run_benchmarks.py
python phase5_trajectories/wave_validation.py
python phase5_trajectories/open_road_replay.py
python phase5_trajectories/open_road_bottleneck.py
python phase5_trajectories/bottleneck_robustness.py
python phase5_trajectories/phase5e_merge_ablation.py
python phase5_trajectories/phase5e_realistic_bottleneck.py

# Recompile the 7-page workshop LaTeX paper (requires pdflatex)
cd paper && pdflatex phantom_jams.tex && pdflatex phantom_jams.tex
```

---

## Repository Layout

```text
phantom-jams/
├── .github/workflows/
│   ├── ci.yml                       # pytest suite on push & PR
│   ├── pages.yml                    # GitHub Pages deploy for web/
│   └── packages.yml                 # GHCR Docker image build on release
├── CITATION.cff                     # citation metadata (ORCID, Apache-2.0)
├── CONTRIBUTING.md                  # PR, testing, and reproducibility rules
├── LICENSE                          # Apache License 2.0
├── RESULTS.md                       # plain-English milestone-by-milestone summary
├── Dockerfile                       # python:3.11-slim container image
├── requirements.txt
├── bench_stats.py                   # 95% Student-t CI and paired-difference helpers
├── demo/
│   └── ring_road_demo.py            # 30-car Sugiyama ring-road demo
├── paper/
│   ├── phantom_jams.tex             # 7-page workshop-style LaTeX manuscript
│   ├── phantom_jams.pdf             # compiled workshop paper PDF
│   └── archive/                     # archived earlier 4-page write-up
├── scripts/
│   ├── check_paper_numbers.py       # verifies .tex numbers & CIs against results/
│   └── i24_loader.py                # interface stub for pending I-24 MOTION data
├── phase1_pems/                     # Caltrans PeMS 5-min loader & multi-corridor audit
├── phase2_sim/                      # 100-car IDM loop & baseline AV controllers
├── phase3_resilient/                # 1D forced cut-in benchmarks & Resilient Cloud
├── phase3_adversarial/              # fake alerts, brake-checks, consensus/median defense
├── phase4_multilane/                # 3-lane MOBIL ring simulator & benchmarks
├── phase5_trajectories/             # NGSIM US-101 calibration, validation, 1- & 2-lane bottlenecks
├── results/
│   ├── phase1_i405/                 # I-405 PeMS audit CSVs & heatmaps
│   ├── phase1_multicorridor/        # multi-corridor PeMS audit CSVs & heatmaps
│   ├── phase2_sim/                  # Phase 2 CSVs & plots
│   ├── phase5/                      # Phase 5A–5D JSONs, CSVs, and figures
│   ├── phase5e/                     # Phase 5E stress-test JSONs, CSVs, and figures
│   └── phase5f/                     # Phase 5F 2-lane sweep & 30-seed 3-lane rerun
├── tests/                           # 233 automated unit, rigor, and paper tests
└── web/                             # live GitHub Pages interactive visualizer
```

---

## How This Was Built

I used AI coding assistants during development to help write code, run experiments, and draft documentation. I drove the research questions, design choices, validation checks, and scientific review myself—including rerunning the benchmarks with 30 paired seeds and 95% confidence intervals and keeping every negative result in the repo and paper.

## References

1. Y. Sugiyama et al., "Traffic jams without bottlenecks—experimental evidence for the physical mechanism of the formation of a jam," *New Journal of Physics* 10, 033001, 2008. [iopscience.iop.org](https://iopscience.iop.org/article/10.1088/1367-2630/10/3/033001)
2. M. Treiber, A. Hennecke, and D. Helbing, "Congested traffic states in empirical observations and microscopic simulations," *Physical Review E* 62(2), 1805–1824, 2000.
3. A. Kesting, M. Treiber, and D. Helbing, "General lane-changing model MOBIL for car-following models," *Transportation Research Record* 1999(1), 86–94, 2007.
4. C. Thiemann, M. Treiber, and A. Kesting, "Estimating acceleration and lane-changing dynamics from next generation simulation trajectory data," *Transportation Research Record* 2088(1), 90–101, 2008.
5. FHWA, "Next Generation Simulation (NGSIM) Vehicle Trajectories and Supporting Data (US-101)," 2007. DOI: `10.21949/1504477`.
6. B. K. P. Horn, "Suppressing Traffic Flow Instabilities," *16th IEEE ITSC*, 2013.
7. B. K. P. Horn and L. Wang, "Wave Equation of Suppressed Traffic Flow Instabilities," *IEEE T-ITS* 19(9), 2955–2964, 2018.
8. R. E. Stern et al., "Dissipation of stop-and-go waves via control of autonomous vehicles: Field experiments," *Transportation Research Part C* 89, 205–221, 2018. [arXiv:1705.01693](https://arxiv.org/abs/1705.01693)
9. J. W. Lee et al. (CIRCLES Consortium), "Traffic Control via Connected and Automated Vehicles: An Open-Road Field Experiment with 100 CAVs," *IEEE Control Systems*, 2024. [arXiv:2402.17043](https://arxiv.org/abs/2402.17043)

## License

Licensed under the Apache License, Version 2.0 (see [LICENSE](LICENSE)). Copyright 2026 Daksh Jain.
