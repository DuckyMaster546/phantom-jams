# Phantom Jams on the 405

Research project by Daksh Jain (UCLA Computer Science & Engineering, Class of 2030) on stop-and-go waves on I-405 through the Sepulveda Pass: where backward-moving waves appear in Caltrans PeMS loop-detector data, and what damps them.

**Results so far (ring-road demo, 30 cars on a 400 m ring):**

| Result | Value |
| --- | --- |
| Jam wave speed, human (IDM) drivers, after one car starts 0.8 m/s slower | −13.69 km/h (upstream) |
| Speed std. dev., human drivers → after switching to bilateral control at t = 240 s | 16.66 → 0.01 km/h |
| Time for speed std. dev. to fall below 1 km/h after the switch | 33.25 s |
| Hard-braking events (a < −2.0 m/s²), human drivers → after the switch | 166 → 1 |
| Phase 1 synthetic self-test | injected −16.0 km/h wave recovered as −15.81 km/h (NB and SB) |

The table above lists simulation and synthetic-test metrics. Real Nov–Dec 2026 Caltrans PeMS runs on I-405 are reported below; **CHP incident logs are unavailable during the PeMS upgrade**, so real-data components are not yet screened against crash records.

## Overview

A **phantom jam** is a stop-and-go wave with no crash, construction, or other bottleneck behind it. One driver brakes a little, the next brakes a bit harder, and the slowdown grows as it travels **backward** (upstream) through traffic. Sugiyama et al. (2008) showed this on a circular test track: 22 cars trying to hold a steady speed spontaneously formed a jam that moved backward around the ring.

This project asks two questions about the I-405 through the Sepulveda Pass:

1. **Where and when do backward-moving waves appear**, and which of them line up with a recorded incident versus look like candidate phantom jams?
2. **What would damp them out**, and how few equipped vehicles would it take, including when some drivers don't cooperate?

> **In plain English:** A phantom jam is a chain reaction of braking on the 405 with no crash and no construction behind it. One driver brakes a little, the car behind brakes harder, and that slowdown rolls backward through traffic until everyone is stop-and-go. The core question here: can a small share of self-driving cars, about 5–10%, stop those jams in real LA traffic?

## Highlights

* **Real detector-data pipeline.** The Phase 1 loader reads both classic PeMS Clearinghouse daily files and the live public District 7 5-minute snapshots plus `vds_config.xml`, covering **21 northbound and 23 southbound** mainline stations across the Sepulveda Pass (Abs PM 53.0–63.5).
* **Direction-aware wave detection.** Backward waves are reported as negative in both directions, and stationary bottlenecks and downstream-moving slowdowns are rejected.
* **Tested.** 74 unit tests pass across Phase 1 (16 synthetic PeMS/wave-detector tests), Phase 2 (17 corridor simulator, controller, latency, cut-in, and safety-shield tests), and Phase 3 (41 cut-in resilience, parity, detection, and reproducibility tests).

## Roadmap

| Phase | Folder | Goal | Status |
| --- | --- | --- | --- |
| Demo | [`demo/`](demo/) | 30-car ring road: a jam forms with human drivers and melts under bilateral control | ✅ Built & verified |
| Phase 1 | [`phase1_pems/`](phase1_pems/) | Find backward-moving waves in Caltrans PeMS data on I-405 Sepulveda Pass; separate incident-linked waves from candidate phantom jams | ✅ Pipeline built & audited on 5 real Nov–Dec 2026 I-405 weekdays · ⏳ CHP incident screening pending |
| Phase 2 | [`phase2_sim/`](phase2_sim/) | 100-car heterogeneous IDM highway corridor comparing FollowerStopper, Bilateral, and delayed Cloud Look-Ahead AVs under penetration sweeps, latency, and lane cut-ins | ✅ Built & verified (145 runs, 0 collisions) |
| Phase 3 | [`phase3_resilient/`](phase3_resilient/) | Cut-in-resilient Cloud Look-Ahead: keep jam damping when there are no cut-ins, and recover throughput and cut hard braking when impatient drivers cut into AV gaps | ✅ Built & verified (160 runs, 0 collisions) |
| Later | [`phase3_adversarial/`](phase3_adversarial/) | Stress-test the fixes against adversarial / non-cooperative drivers | 🗓️ Planned |

## Architecture

```mermaid
flowchart LR
    subgraph P1["Phase 1 · PeMS wave detection (built)"]
        META["Station metadata<br/>d07_text_meta_*.txt<br/>or vds_config.xml"]
        STA["5-min station data<br/>classic daily files<br/>or live 5minagg snapshots"]
        CHP["CHP incident logs<br/>(pending)"]
        LOAD["pems_loader.py<br/>I-405 ML stations, Abs PM 53.0-63.5<br/>time x station speed grid"]
        MASK["Incident mask<br/>±1.0 mi, ±30 min"]
        DET["wave_detector.py<br/>cells &lt; 45 km/h → slowdown components<br/>line fit → propagation speed"]
        CLS{"Upstream?<br/>-25 to -10 km/h"}
        CAND["Candidate phantom jam"]
        LINK["Incident-linked wave"]
        REJ["Stationary / downstream<br/>(rejected)"]
        OUT["waves.csv · summary.txt<br/>time-space heatmap"]
        META --> LOAD
        STA --> LOAD
        CHP -.-> MASK
        LOAD --> DET --> CLS
        MASK -.-> CLS
        CLS -- yes, no incident --> CAND --> OUT
        CLS -- yes, overlaps incident --> LINK --> OUT
        CLS -- no --> REJ --> OUT
    end

    subgraph DEMO["Ring-road demo (built)"]
        IDM["IDM human drivers"]
        BIL["Horn-style bilateral control"]
        PLOTS["Time-space + speed metrics"]
        IDM --> BIL --> PLOTS
    end

    subgraph NEXT["Planned"]
        P2["Phase 2 · SUMO I-405 Sepulveda Pass<br/>partial-penetration AVs + app advisories"]
        P3["Later · adversarial /<br/>non-cooperative drivers"]
        P2 --> P3
    end

    OUT -. "calibrate" .-> P2
    PLOTS -. "preview of bilateral control" .-> P2
```

## Ring-road demo

![Time-space comparison of human drivers and bilateral control on the ring road](demo/outputs/time_space_comparison.png)

*Time-space diagrams from `demo/ring_road_demo.py`. Each line is one car, coloured by speed (red = stopped, green = flowing). Cars move upward, so the backward-sloping red bands are jam waves moving upstream.*

![Minimum, mean and maximum speed and speed spread over time](demo/outputs/speed_metrics.png)

*Speed envelope and speed spread across the 30 cars. The dashed line marks t = 240 s, when Scenario B switches to bilateral control.*

### Setup

30 cars (5 m each) drive on a 400 m circular road, evenly spaced, at the equilibrium speed of 32.89 km/h. Car 0 starts 0.8 m/s slower. That is the only disturbance. Each run lasts 600 s with a 0.05 s time step.

- **Scenario A, human drivers (Intelligent Driver Model):** each driver only reacts to the car in front. The tiny nudge grows into stop-and-go waves that travel backward around the ring, with cars coming to a full stop.
- **Scenario B, switch to bilateral control at t = 240 s:** once the jam is fully formed, every car switches to Horn-style bilateral control, which looks at the gap ahead *and* the gap behind. The jam melts back into smooth, even flow.
- **Scenario C, bilateral control from t = 0:** the same nudge never grows.

### Control laws

**Human drivers: Intelligent Driver Model (IDM).**

$$
a = a_{\max}\left[1 - \left(\frac{v}{v_0}\right)^{\delta} - \left(\frac{s^{*}}{s}\right)^{2}\right],
\qquad
s^{*} = s_0 + v\,T + \frac{v\,(v - v_{\text{lead}})}{2\sqrt{a_{\max}\,b}}
$$

with $v_0 = 120$ km/h, $T = 0.8$ s, $s_0 = 1.0$ m, $a_{\max} = 0.6$ m/s², $b = 1.5$ m/s² and $\delta = 4$.

**Horn-style bilateral control, as implemented in the demo.**

$$
a_i = k_{\text{gap}}\,(g_i^{\text{ahead}} - g_i^{\text{behind}})
+ k_{\text{speed}}\,(v_{i+1} - 2v_i + v_{i-1})
+ k_{\text{eq}}\,(v_{\text{eq}} - v_i)
$$

| Term | Gain | Role |
| --- | --- | --- |
| Gap difference ahead vs. behind | $k_{\text{gap}} = 0.3\ \text{s}^{-2}$ | Centre the car between its neighbours |
| Speed difference to both neighbours | $k_{\text{speed}} = 0.8\ \text{s}^{-1}$ | Damp speed differences (a discrete second derivative) |
| Pull toward the equilibrium speed | $k_{\text{eq}} = 0.2\ \text{s}^{-1}$ | Keep the ring from drifting to a different uniform speed |

Accelerations are clipped to $[-4.0,\ 2.5]$ m/s².

### Verified results

Numbers below are copied from [`demo/outputs/metrics.txt`](demo/outputs/metrics.txt), which the script writes on every run.

| Metric | A. Human drivers (IDM) | B. Switch to bilateral at t = 240 s | C. Bilateral from t = 0 |
| --- | --- | --- | --- |
| Measurement window | t = 350–600 s (steady jam) | t = 303–600 s (settled) | Whole run |
| Min / max / mean speed (km/h) | 0.00 / 48.29 / 17.67 | 32.78 / 33.01 / 32.89 | 30.01 / 32.98 / 32.89 |
| Speed std. dev. (km/h) | 16.66 | 0.01 | 0.52 (largest) |
| Minimum bumper gap (m) | 0.82 | 1.92 | 8.09 |
| Hard-braking events (a < −2.0 m/s²) | 166 | 1 (after switch) | — |
| Jam wave speed (km/h) | −13.69 (upstream) | — | — |
| Time to damp std. dev. below 1 km/h | — | 33.25 s after switch | — |

<details>
<summary>Full <code>metrics.txt</code> output</summary>

```
Ring-road phantom jam demo: summary
============================================================
Ring circumference            : 400.0 m
Number of cars                : 30 (length 5.0 m each)
Equilibrium centre spacing    : 13.33 m
Equilibrium bumper gap        : 8.33 m
Equilibrium speed             : 32.89 km/h
Initial disturbance           : car 0 starts 0.8 m/s slower
Minimum gap, human run        : 0.82 m
Minimum gap, switch run       : 1.92 m
Minimum gap, bilateral from 0 : 8.09 m
Minimum speed, any run        : 0.00 km/h

Human run, steady jam window t = 350-600 s
  min / max / mean speed      : 0.00 / 48.29 / 17.67 km/h
  speed std. dev.             : 16.66 km/h
  jam wave speed              : -13.69 km/h  (negative = upstream)
  hard-braking events (a < -2.0) : 166

Switch run (bilateral ON at t = 240 s), settled window t = 303-600 s
  min / max / mean speed      : 32.78 / 33.01 / 32.89 km/h
  speed std. dev.             : 0.01 km/h
  time to damp std below 1 km/h: 33.25 s after switch
  hard-braking events after switch: 1

Bilateral from t = 0, whole run
  min / max / mean speed      : 30.01 / 32.98 / 32.89 km/h
  largest speed std. dev.     : 0.52 km/h
```

</details>

## Phase 1: PeMS wave-detection pipeline

Goal: find stop-and-go waves on I-405 through the Sepulveda Pass in Caltrans PeMS loop-detector data, measure how fast they move, and separate waves that line up with a recorded CHP incident from **candidate phantom jams** (backward-moving waves with no recorded incident).

> **Real Nov–Dec 2026 PeMS runs added below.** Unit tests and `--synthetic-test` use synthetic fixtures; all real-data tables and heatmaps under [`results/phase1_i405/`](results/phase1_i405/) come directly from public Caltrans PeMS Clearinghouse 5-minute files (`d07` and `d12`) plus `vds_config.xml`.

> **In plain English:** Phase 1 checked real Nov–Dec 2026 California freeway sensor data on the 405. On the Sepulveda Pass, the road sensors were offline, so the state filled in estimated speeds instead of measuring real cars. Noticing that is an honest data-quality catch. Farther south, on the Orange County 405, the sensors were live, and they recorded real rush-hour slowdowns. One of them, on Dec 2 southbound, drifted backward at about 4 mph (−6.37 km/h); the detector labeled it a stationary queue rather than a stop-and-go wave.

| File | What it does |
| --- | --- |
| [`phase1_pems/pems_loader.py`](phase1_pems/pems_loader.py) | Reads station metadata (`d07_text_meta_*.txt` or `vds_config.xml`), 5-minute station data (classic Clearinghouse daily files and live public snapshots), and CHP incident files. Builds the time × station speed/flow/occupancy grids and the incident mask. |
| [`phase1_pems/wave_detector.py`](phase1_pems/wave_detector.py) | Finds congested cells, groups them into slowdown components, fits each one's propagation speed, applies the northbound/southbound upstream convention, flags incident overlap, and draws the time-space heatmap. |
| [`phase1_pems/run_phase1.py`](phase1_pems/run_phase1.py) | Command-line runner for real files, plus `--synthetic-test`. |
| [`phase1_pems/analyze_real_i405.py`](phase1_pems/analyze_real_i405.py) | Reproducible 5-weekday Nov–Dec 2026 I-405 audit and live-loop verification script. |
| [`phase1_pems/test_phase1.py`](phase1_pems/test_phase1.py) | 16 unit tests on synthetic fixtures. |

**Data sources.** During the PeMS site upgrade, District 7 5-minute aggregates, `vds_config.xml`, and classic daily District 7 files (`d07_text_station_5min_YYYY_MM_DD.txt.gz`) for November and December 2026 are publicly linked from `pems.dot.ca.gov` without a login. CHP incident logs are not posted there, so incident filtering waits on those logs.

**Corridor.** Default window **Abs PM 53.0–63.5** (just south of I-10 to just north of US-101), mainline stations only. In `vds_config.xml` from 2026-12-26 that window holds **21 northbound and 23 southbound** mainline stations.

### How detection works

1. **Congested cells:** speed below 45 km/h.
2. **Components:** congested cells that touch (including diagonally) form one slowdown.
3. **Propagation speed:** median postmile at each time step, then a straight-line fit of postmile versus time.
4. **Upstream convention:** northbound traffic drives toward increasing postmile, southbound toward decreasing postmile. `upstream_speed` is the slope for NB and the negated slope for SB, so backward waves are negative in both directions. The upstream band is −25 to −10 km/h; a slope near 0 is a stationary bottleneck, and a slowdown moving with traffic is downstream.
5. **Incidents:** a cell is masked if it is within ±1.0 mi and within [start − 30 min, end + 30 min] of a CHP incident in the same direction. An upstream wave touching the mask is `incident_linked`; otherwise it is a `candidate_phantom`.

### Verification

| Check | Result |
| --- | --- |
| Unit tests (`python -m pytest phase1_pems/test_phase1.py -v`) | 16 passed |
| Synthetic self-test, northbound | Injected −16.0 km/h upstream wave recovered as −15.81 km/h · PASS |
| Synthetic self-test, southbound | Injected −16.0 km/h upstream wave recovered as −15.81 km/h · PASS |

### Real I-405 Phase 1 results (Nov–Dec 2026)

Five clean, non-holiday weekdays were downloaded from the public Caltrans PeMS Clearinghouse (`2026-11-17`, `2026-11-18`, `2026-12-01`, `2026-12-02`, `2026-12-09`; Tuesdays and Wednesdays outside Thanksgiving and Christmas weeks) and run through the Phase 1 detector in both directions (default congestion threshold 45 km/h, upstream band −25 to −10 km/h). Full per-day metrics are saved in [`results/phase1_i405/summary.csv`](results/phase1_i405/summary.csv) and [`results/phase1_i405/waves.csv`](results/phase1_i405/waves.csv).

| Corridor (5 weekdays: Nov 17–18, Dec 1–2, Dec 9, 2026) | Stations (NB / SB) | Live stations ≥50% obs (NB / SB) | Imputed 0%-obs cells (NB / SB) | Congested <45 km/h (NB / SB) | Candidate upstream waves (−25 to −10 km/h) | Stationary waves (R² ≥ 0.6) |
| --- | --- | --- | --- | --- | --- | --- |
| **I-405 Sepulveda Pass — District 7** (Abs PM 53.272–63.272) | 21 / 23 | 0 / 0 *(only 1 NB station >0%: Ventura PM 62.512 at 25%)* | 95.2% / 100.0% | 5.8–8.5% / 11.1–11.4% *(imputed)* | **0** | 0 NB / 3 SB *(imputed Wed template)* |
| **I-405 Orange County — District 12** (Abs PM 0.54–12.62, live-only) | 68 / 70 total *(16–28 / 13–20 live used)* | 14–28 / 11–19 | 0.0% / 0.0% *(filtered to ≥50% obs)* | 0.02–2.81% / 0.05–1.70% | **0** | 0 NB / 1 SB *(Dec 2, 07:50–08:15, PM 10.97–12.27, −6.37 km/h, R² = 0.81)* |

**Key findings:**

1. **District 7 I-405 Sepulveda Pass loop-detector outage.** Across all five weekdays, 20 of 21 NB mainline stations and all 23 SB mainline stations reported `0.0% observed`; only station `717814` (Ventura Blvd, Abs PM 62.512, NB) reported live data (`25% observed`, 1 of 4 lanes). Across all 219 District 7 I-405 mainline stations on `2026-12-02`, only 8 (3.7%) reported `>0% observed`. PeMS fills `0% observed` stations with smooth historical day-of-week cluster templates (e.g., Tuesdays Nov 17 and Dec 1 are identical on every imputed station, and Wednesdays Nov 18, Dec 2, and Dec 9 are identical). Because imputed templates are spatially synchronized, they suppress real propagating shockwaves and yield zero upstream waves.
2. **District 12 I-405 live-loop verification.** On the same five weekdays in Orange County (where 13–28 mainline stations per direction reported ≥50% live observations, mean 79–95% observed), the pipeline ran end-to-end on real observations and picked up recurrent peak-hour congestion (SB morning peak 07:35–09:10 at PM 10.97–12.27, including a stationary queue on `2026-12-02` at −6.37 km/h, R² = 0.81; SB afternoon peak 16:25–18:30 at PM 6.57–7.46; NB afternoon peak 15:30–21:00 at PM 10.67–10.97), with **0** isolated −25 to −10 km/h stop-and-go waves. Even on live District 12 stations, 0.7–1.9 mi gaps between working loops and stationary bottleneck queues limit single-component diagonal tracking at 5-minute resolution.

![Caltrans PeMS District 7 audit of I-405 Sepulveda Pass on 2026-12-02 showing 95-100% imputed templates](results/phase1_i405/sepulveda_pass_2026_12_02_nb_sb.png)

*District 7 I-405 Sepulveda Pass on Wednesday, 2026-12-02. Smooth, noise-free speed blocks correspond to 0%-observed PeMS cluster-imputed templates; only NB station 717814 (Ventura Blvd, PM 62.512) shows live 5-minute variation at 25% observed.*

![Caltrans PeMS District 12 live-loop I-405 Orange County speed heatmap on 2026-12-02](results/phase1_i405/i405_d12_live_2026_12_02_nb_sb.png)

*District 12 I-405 Orange County live-only stations (≥50% observed) on Wednesday, 2026-12-02. Real peak-hour congestion appears at PM 10.67–12.27 and PM 6.57–7.46, with the SB morning peak (07:50–08:15) classified as stationary (−6.37 km/h, R² = 0.81).*

Full details, file formats, and download notes: [`phase1_pems/README.md`](phase1_pems/README.md).

## Phase 2: Multi-Controller & Cut-In Benchmark

Goal: move beyond the idealized 30-car ring-road demo (where 100% of cars switched to bilateral control at once) to test **partial-penetration autonomous vehicles (2%–20%)** in a **heterogeneous 100-car highway corridor** (2.0 km, IDM human drivers with per-driver parameter variation and acceleration noise, backward jam wave speed **−14.40 km/h** on seed 42).

AV controllers engage at **t = 120 s** *after* real stop-and-go waves are already rolling; steady-state metrics are measured over **t = 200–420 s** across **5 random seeds** (`42–46`). Every controller passes through a hard physical safety shield (**0 collisions** across all 145 runs).

> **In plain English:** Phase 2 built a 100-car virtual freeway. When nobody cuts in, self-driving cars that get an early heads-up about slowdowns ahead wipe out the jams completely: 0 hard brakes, and 31% more cars get through per hour. But those cars leave a big cushion in front of them, typically about 10–15 car lengths, and impatient LA drivers cut into that gap about 55 times per run. That forces hard brakes (169 per run) and makes traffic worse than if every car were driven by a human.

| File | What it does |
| --- | --- |
| [`phase2_sim/highway_env.py`](phase2_sim/highway_env.py) | 100-car heterogeneous IDM corridor, stochastic lane cut-ins into enlarged AV buffer gaps (> 28 m), delayed downstream telemetry ring buffer, and collision-prevention safety shield. |
| [`phase2_sim/controllers.py`](phase2_sim/controllers.py) | Local-only **FollowerStopper** (Stern et al. 2018), local-only **Bilateral Control** (Horn & Wang 2018) with speed-dependent front safety, and **Cloud Look-Ahead** (250–550 m downstream speed advisory delayed by `τ_cloud`). |
| [`phase2_sim/run_phase2.py`](phase2_sim/run_phase2.py) | Runs Experiments A (penetration sweep), B (cloud latency sweep), and C (cut-in stress test), writing CSV summaries and plots to [`results/phase2_sim/`](results/phase2_sim/). |
| [`phase2_sim/test_phase2.py`](phase2_sim/test_phase2.py) | 17 pytest unit and integration tests covering wave formation, zero collisions, controller zones, latency sensitivity, cut-ins, and seed reproducibility. |

### Verified results (5 seeds, mean ± std)

**Experiment A — Head-to-head controller comparison (no cut-ins):**

| Controller | AV Share | Mean Speed (km/h) | Speed Std. Dev. (km/h) | Throughput (veh/hr) | Hard Brakes (a < −2 m/s²) | Energy Proxy max(0, v·a) (W/kg) |
| --- | --- | --- | --- | --- | --- | --- |
| Human baseline (IDM) | 0% | 28.4 ± 2.3 | 29.0 ± 2.6 | 1,419 ± 115 | 371.6 ± 81.4 | 1.98 ± 0.24 |
| Bilateral (local) | 5% | 28.7 ± 2.1 | 29.2 ± 2.4 | 1,434 ± 104 | 523.4 ± 97.1 | 1.93 ± 0.25 |
| FollowerStopper (local) | 5% | 28.5 ± 3.1 | 23.6 ± 1.8 | 1,424 ± 154 | 4.4 ± 4.4 | 0.95 ± 0.02 |
| **Cloud Look-Ahead (τ = 2 s)** | **5%** | **37.1 ± 2.2** | **4.5 ± 2.1** | **1,857 ± 110** | **0.0 ± 0.0** | **0.62 ± 0.13** |
| Bilateral (local) | 10% | 28.9 ± 1.7 | 29.3 ± 2.6 | 1,446 ± 84 | 674.6 ± 104.7 | 1.90 ± 0.28 |
| FollowerStopper (local) | 10% | 28.4 ± 3.6 | 21.4 ± 2.5 | 1,420 ± 179 | 42.4 ± 39.2 | 0.77 ± 0.01 |
| **Cloud Look-Ahead (τ = 2 s)** | **10%** | **38.0 ± 1.8** | **2.8 ± 1.9** | **1,900 ± 92** | **0.0 ± 0.0** | **0.44 ± 0.07** |

**Experiment B — Cloud latency sensitivity (5% AV, no cut-ins):**

| Latency τ_cloud | Mean Speed (km/h) | Speed Std. Dev. (km/h) | Throughput (veh/hr) | Hard Brakes | Energy Proxy (W/kg) |
| --- | --- | --- | --- | --- | --- |
| 0 s | 37.6 ± 2.0 | 4.1 ± 2.1 | 1,881 ± 98 | 0.0 ± 0.0 | 0.58 ± 0.12 |
| 2 s | 37.1 ± 2.2 | 4.5 ± 2.1 | 1,857 ± 110 | 0.0 ± 0.0 | 0.62 ± 0.13 |
| 5 s | 36.4 ± 2.6 | 5.1 ± 2.2 | 1,821 ± 129 | 0.0 ± 0.0 | 0.68 ± 0.16 |
| 10 s | 35.0 ± 3.6 | 6.2 ± 2.4 | 1,748 ± 178 | 0.2 ± 0.4 | 0.80 ± 0.18 |
| 20 s | 30.8 ± 6.7 | 10.4 ± 5.3 | 1,539 ± 336 | 0.8 ± 1.8 | 0.87 ± 0.22 |

**Experiment C — Lane cut-in stress test (5% AV, impatient drivers merging into AV gaps > 28 m):**

| Controller (5% AV) | Cut-Ins / Run | Speed Std. Dev. (no cut-ins → with cut-ins) | Throughput (no cut-ins → with cut-ins) | Hard Brakes (no cut-ins → with cut-ins) |
| --- | --- | --- | --- | --- |
| FollowerStopper (local) | 32.8 ± 3.2 | 23.6 → 22.8 km/h | 1,424 → 1,403 veh/hr | 4.4 → 232.4 |
| Bilateral (local) | 22.8 ± 3.8 | 29.2 → 27.5 km/h | 1,434 → 1,425 veh/hr | 523.4 → 608.0 |
| Cloud Look-Ahead (τ = 2 s) | 55.0 ± 9.3 | **4.5 → 12.5 km/h** | **1,857 → 1,247 veh/hr** | **0.0 → 169.4** |

![Phase 2 time-space comparison of human baseline, bilateral, FollowerStopper, and Cloud Look-Ahead at 5% AV](results/phase2_sim/spacetime_comparison.png)

*Time-space diagrams at 5% AV penetration (seed 42, no cut-ins). Dashed line marks t = 120 s when AV controllers engage; dark trajectories are the 5 AVs.*

![Phase 2 cloud latency sensitivity and lane cut-in stress test](results/phase2_sim/latency_and_cutins.png)

*Left: Cloud Look-Ahead degrades monotonically as telemetry latency grows from 0 s to 20 s, though it remains smoother than local-only radar up to 20 s. Right: impatient lane cut-ins into AV buffer gaps (> 28 m) severely erode Cloud Look-Ahead's smoothing and throughput gains.*

**Key findings:**

1. **Bilateral control breaks down at low penetration in heterogeneous human traffic.** While 100% bilateral adoption melted jams cleanly in the 30-car ring demo, isolated bilateral AVs at 5%–20% penetration fail to damp waves (`std ≈ 29 km/h`) and actually increase hard-braking events because uncooperative human neighbors break the bilateral coupling chain.
2. **Local FollowerStopper eliminates hard braking without a cloud, while Cloud Look-Ahead delivers the biggest throughput jump.** At 5% penetration (no cut-ins), FollowerStopper cuts hard braking from `371.6` to `4.4` and halves acceleration energy (`1.98 → 0.95 W/kg`), whereas Cloud Look-Ahead (`τ = 2 s`) cuts speed std. dev. from `29.0` to `4.5 km/h` and lifts throughput by **+31%** (`1,419 → 1,857 veh/hr`).
3. **Latency hurts gradually, but lane cut-ins are the real Achilles' heel.** Cloud Look-Ahead tolerates `2–10 s` of delay reasonably well, losing most of its throughput edge by `20 s`. However, when impatient drivers cut into enlarged AV gaps (> 28 m), Cloud Look-Ahead provokes `55` cut-ins per run—nearly tripling speed std. dev. (`4.5 → 12.5 km/h`), triggering `169` hard brakes, and collapsing throughput below the human baseline (`1,247` vs. `1,419 veh/hr`).

Full CSV tables (`penetration_sweep.csv`, `latency_sweep.csv`, `cutin_stress.csv`) and `controller_comparison.png` are saved under [`results/phase2_sim/`](results/phase2_sim/).

## Phase 3: Cut-In-Resilient Cloud Control

Phase 2 found that Cloud Look-Ahead damps phantom jams by opening a large front buffer gap, but that same gap invites impatient drivers to cut in. Phase 3 asks whether an AV can keep the buffer when nobody cuts in and still cope once cut-ins start.

> **In plain English:** Simply capping the gap fails, because it removes the cushion that absorbs the jam and brings back hard braking (513 hard brakes per run). Resilient Cloud stays in jam-killing mode until a car cuts in, then alerts the other self-driving cars to tighten their following distance. When nobody cuts in, it keeps 100% of the jam-killing benefit. When drivers do cut in, it gets 35% more cars through per hour at 10% self-driving cars and 11% more at 5%, with far fewer hard brakes and zero collisions.

**The tradeoff.** The buffer is what damps the waves, so capping it all the time breaks the fix. The ablation `gap_ceiling_cloud` adds a static 24 m ceiling on top of Cloud Look-Ahead: with cut-ins **off** at 5% AV, throughput falls from `1,857` to `1,360 veh/hr` and hard brakes rise from `0.0` to `513.0`.

**Adaptive Cut-In-Aware Cloud Controller (`resilient_cloud`).** Every AV starts in plain Cloud Look-Ahead mode. Each AV watches its own front gap; a one-step drop larger than `4.0 m` means a vehicle appeared in front. That check is local and causal: it uses no simulator threshold and no future information. The AV that sees it raises a fleet-wide cloud alert, and from then on every AV drives a cut-in-resilient IDM regime (`T = 1.4 s`, `s0 = 2.5 m`, `a = 0.8 m/s²`, `b = 1.6 m/s²`, desired speed = local reference speed). With cut-ins off the alert never fires, so the controller matches Cloud Look-Ahead exactly.

| File | What it does |
| --- | --- |
| [`phase3_resilient/corridor.py`](phase3_resilient/corridor.py) | Phase 2 corridor loop with pluggable AV controllers and persistent vehicle IDs; bit-for-bit identical to `run_simulation` for Phase 2 controllers. |
| [`phase3_resilient/controllers.py`](phase3_resilient/controllers.py) | `ResilientCloudController` and the `GapCeilingCloudController` ablation. |
| [`phase3_resilient/run_benchmarks.py`](phase3_resilient/run_benchmarks.py) | Main matrix plus cut-in threshold and cloud latency sweeps over seeds 42–46; writes CSV and JSON to [`phase3_resilient/results/`](phase3_resilient/results/). |
| [`phase3_resilient/plots.py`](phase3_resilient/plots.py) | Writes the two figures below to [`phase3_resilient/figures/`](phase3_resilient/figures/). |
| [`tests/test_phase3.py`](tests/test_phase3.py) | 41 pytest tests: Phase 2 parity, zero collisions, detection and switching, cut-in-off parity, reproducibility, and output files. |

### Verified results (5 seeds, mean ± std, τ_cloud = 2 s)

| Cut-ins | AV share | Controller | Mean speed (km/h) | Speed std. dev. (km/h) | Throughput (veh/hr) | Hard brakes | Cut-ins / run |
| --- | --- | --- | --- | --- | --- | --- | --- |
| OFF | 0% | Human baseline | 28.4 ± 2.3 | 29.0 ± 2.6 | 1,419.2 ± 115.0 | 371.6 ± 81.4 | 0.0 |
| OFF | 5% | FollowerStopper | 28.5 ± 3.1 | 23.6 ± 1.8 | 1,424.2 ± 154.2 | 4.4 ± 4.4 | 0.0 |
| OFF | 5% | Cloud Look-Ahead | 37.1 ± 2.2 | 4.5 ± 2.1 | 1,857.0 ± 110.4 | 0.0 ± 0.0 | 0.0 |
| OFF | 5% | Gap-Ceiling Cloud (24 m) | 27.2 ± 2.7 | 27.6 ± 2.8 | 1,359.7 ± 133.0 | 513.0 ± 175.3 | 0.0 |
| OFF | 5% | **Resilient Cloud** | **37.1 ± 2.2** | **4.5 ± 2.1** | **1,857.0 ± 110.4** | **0.0 ± 0.0** | 0.0 |
| OFF | 10% | FollowerStopper | 28.4 ± 3.6 | 21.4 ± 2.5 | 1,420.2 ± 179.1 | 42.4 ± 39.2 | 0.0 |
| OFF | 10% | Cloud Look-Ahead | 38.0 ± 1.8 | 2.8 ± 1.9 | 1,899.9 ± 91.8 | 0.0 ± 0.0 | 0.0 |
| OFF | 10% | Gap-Ceiling Cloud (24 m) | 27.0 ± 3.5 | 25.8 ± 2.8 | 1,352.3 ± 173.5 | 460.0 ± 33.8 | 0.0 |
| OFF | 10% | **Resilient Cloud** | **38.0 ± 1.8** | **2.8 ± 1.9** | **1,899.9 ± 91.8** | **0.0 ± 0.0** | 0.0 |
| ON | 0% | Human baseline | 28.4 ± 2.3 | 29.0 ± 2.6 | 1,419.2 ± 115.0 | 371.6 ± 81.4 | 0.0 |
| ON | 5% | FollowerStopper | 28.1 ± 4.1 | 22.8 ± 3.2 | 1,402.8 ± 206.3 | 232.4 ± 118.8 | 32.8 ± 3.2 |
| ON | 5% | Cloud Look-Ahead | 24.9 ± 8.0 | 12.5 ± 4.4 | 1,247.3 ± 400.4 | 169.4 ± 86.0 | 55.0 ± 9.3 |
| ON | 5% | Gap-Ceiling Cloud (24 m) | 27.0 ± 3.5 | 25.5 ± 1.9 | 1,350.8 ± 174.1 | 238.2 ± 77.9 | 30.4 ± 6.9 |
| ON | 5% | **Resilient Cloud** | **27.8 ± 4.3** | **14.9 ± 5.8** | **1,390.7 ± 216.6** | **90.8 ± 58.8** | 49.0 ± 4.2 |
| ON | 10% | FollowerStopper | 28.0 ± 7.7 | 19.0 ± 7.8 | 1,399.6 ± 387.1 | 198.0 ± 105.8 | 46.4 ± 8.1 |
| ON | 10% | Cloud Look-Ahead | 22.7 ± 9.6 | 10.4 ± 4.4 | 1,133.1 ± 478.7 | 111.0 ± 54.0 | 93.8 ± 23.4 |
| ON | 10% | Gap-Ceiling Cloud (24 m) | 25.1 ± 3.6 | 22.4 ± 2.3 | 1,253.4 ± 179.4 | 286.0 ± 45.2 | 49.0 ± 10.3 |
| ON | 10% | **Resilient Cloud** | **30.6 ± 5.3** | **9.8 ± 6.5** | **1,531.4 ± 264.7** | **75.6 ± 14.1** | 66.0 ± 10.6 |

**Sensitivity at 5% AV, cut-ins ON (throughput in veh/hr, hard brakes per run):**

| Sweep | Value | Cloud Look-Ahead throughput | Resilient Cloud throughput | Cloud Look-Ahead hard brakes | Resilient Cloud hard brakes |
| --- | --- | --- | --- | --- | --- |
| Cut-in gap threshold | 20 m | 1,266.4 ± 337.2 | 1,415.6 ± 170.8 | 132.2 ± 100.6 | 83.8 ± 14.4 |
| Cut-in gap threshold | 28 m | 1,247.3 ± 400.4 | 1,390.7 ± 216.6 | 169.4 ± 86.0 | 90.8 ± 58.8 |
| Cut-in gap threshold | 36 m | 1,301.9 ± 470.9 | 1,489.5 ± 307.1 | 155.0 ± 97.1 | 61.4 ± 16.9 |
| Cloud latency τ | 0 s | 1,252.2 ± 321.4 | 1,463.1 ± 232.7 | 202.6 ± 112.8 | 63.2 ± 10.5 |
| Cloud latency τ | 2 s | 1,247.3 ± 400.4 | 1,390.7 ± 216.6 | 169.4 ± 86.0 | 90.8 ± 58.8 |
| Cloud latency τ | 5 s | 1,240.5 ± 391.4 | 1,443.8 ± 262.6 | 143.0 ± 96.8 | 61.4 ± 14.2 |
| Cloud latency τ | 10 s | 1,225.6 ± 391.8 | 1,427.5 ± 234.1 | 89.2 ± 53.4 | 75.4 ± 26.1 |

![Phase 3 comparison of throughput, speed std. dev., hard brakes, and cut-ins with cut-ins off and on](phase3_resilient/figures/phase3_resilience_comparison.png)

*Main matrix at 5% and 10% AV. With cut-ins off, Resilient Cloud is identical to Cloud Look-Ahead; with cut-ins on, it recovers throughput and cuts hard braking. The static gap ceiling loses the jam-damping benefit even with cut-ins off.*

![Phase 3 cut-in threshold sensitivity, cloud latency sensitivity, and throughput vs hard-brake scatter](phase3_resilient/figures/phase3_sensitivity_and_tradeoff.png)

*Left and middle: Resilient Cloud keeps higher throughput than Cloud Look-Ahead at every cut-in threshold (20–36 m) and every latency (0–10 s). Right: throughput vs hard brakes with cut-ins on.*

**Key findings:**

1. **No cost when nobody cuts in.** With cut-ins off, Resilient Cloud never raises an alert and matches Cloud Look-Ahead bit-for-bit: `1,857.0 veh/hr` at 5% AV and `1,899.9 veh/hr` at 10% AV, with `0.0` hard brakes.
2. **Recovery once cut-ins start.** At 10% AV with cut-ins on, throughput rises from `1,133.1` to `1,531.4 veh/hr` (+35%) and hard brakes fall from `111.0` to `75.6`. At 5% AV, throughput rises from `1,247.3` to `1,390.7 veh/hr` (+11%) and hard brakes fall from `169.4` to `90.8`. All 160 runs had 0 collisions.
3. **Switching beats capping.** The static 24 m ceiling does reduce cut-ins, but it gives up the buffer that damps waves: with cut-ins off its speed std. dev. is `27.6 km/h` at 5% AV, close to the human baseline (`29.0`), and its hard-brake counts (`513.0` at 5% AV, `460.0` at 10% AV) are the highest of any cut-ins-off case.
4. **Honest caveat.** At 5% AV with cut-ins on, Resilient Cloud's speed std. dev. is `14.9 km/h`, higher than Cloud Look-Ahead's `12.5 km/h`, even though throughput and hard braking improve. Cut-ins per run also stay high (`49.0` vs `55.0`). At 10% AV the std. dev. is slightly lower (`9.8` vs `10.4 km/h`).

```bash
python phase3_resilient/run_benchmarks.py   # ~13 s on 8 cores; writes results CSV + JSON
python phase3_resilient/plots.py            # writes the two figures
```

## Planned work

### Later: Adversarial / non-cooperative drivers (planned)

- Add one or a few cars that send false slowdown alerts (for the look-ahead and app setups) or behave erratically (for bilateral control).
- Ask whether one bad car can create a jam on purpose, how many honest equipped cars cancel it out, and which method is most robust.

See [`phase3_adversarial/README.md`](phase3_adversarial/README.md). No results yet.

## Limitations and current status

**Real-world data (Phase 1)**

* **Sepulveda Pass sensors were offline (Nov–Dec 2026).** On the I-405 Sepulveda Pass stretch, 95.2% (northbound) to 100% (southbound) of sensor cells reported `0% observed` across all five sampled weekdays. Caltrans filled those cells with estimates instead of live measurements, so the detector could not see real shockwaves there. Real-data testing therefore used live District 12 (Orange County) I-405 sensors instead. Detecting real waves on the Sepulveda Pass itself still needs historical pre-outage PeMS archives, repaired District 7 loops, or probe-vehicle speed data.
* **No CHP crash logs yet.** Public PeMS feeds during Caltrans's site upgrade do not include CHP incident files. So when the detector flags a real-data slowdown, we cannot yet tell whether it was a phantom jam or was caused by a crash, a stalled car, or a lane closure.
* **Unit tests use synthetic data.** The 16 Phase 1 unit tests and `--synthetic-test` check the detector on generated test waves, not on live I-405 measurements.

**Simulator (Phases 2 & 3)**

* **Single-lane loop, not a full 5-lane freeway.** Phases 2 and 3 simulate a 1D periodic loop (a single lane that wraps around, so the vehicle count stays the same). There are no on-ramps, off-ramps, hills or grades, and no multi-lane lane-change physics. A lane cut-in is modeled as a random gap-invasion event, where a car appears in a gap in front of another car. Energy use is approximated by mean positive acceleration (`max(0, v·a)`) rather than a full vehicle fuel model.
* **Instant fleet alert with no reset (Phase 3).** Once one self-driving car (AV) detects a cut-in, every other AV in the fleet gets the alert immediately and stays in the tighter-following mode for the rest of the run. Delays in sending the alert, and switching back to normal following after traffic calms down, are not modeled yet.
* **5% AV speed variation caveat under cut-ins (Phase 3).** At 5% AV with cut-ins on, Resilient Cloud improves throughput (`1,247.3 → 1,390.7 veh/hr`, +11%) and cuts hard brakes (`169.4 → 90.8`). Overall speed variation is slightly bumpier than naive Cloud Look-Ahead, though (`14.9` vs `12.5 km/h`), and cut-ins remain high (`49.0` vs `55.0`). At 10% AV, it improves throughput, hard brakes, and speed variation together.
* **Adversarial drivers are still planned.** Stress-testing bad actors who send fake slowdown alerts or drive erratically (`phase3_adversarial/`) has not been implemented yet, so there are no results for it.

## Quickstart

```bash
git clone https://github.com/DuckyMaster546/phantom-jams-405.git
cd phantom-jams-405
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

**Ring-road demo** (a few seconds; needs numpy and matplotlib):

```bash
python demo/ring_road_demo.py
```

It prints the metrics table and writes `demo/outputs/time_space_comparison.png`, `demo/outputs/speed_metrics.png`, and `demo/outputs/metrics.txt`.

**Phase 1–3 checks** (no downloads needed):

```bash
python phase1_pems/run_phase1.py --synthetic-test
python phase2_sim/run_phase2.py --fast --out /tmp/phase2_smoke
python -m pytest -v
```

**Phase 3 benchmark** (~13 s on 8 cores; reproduces the CSV, JSON, and PNGs under `phase3_resilient/`):

```bash
python phase3_resilient/run_benchmarks.py
python phase3_resilient/plots.py
```

**Full Phase 2 benchmark** (~22 s on 4 CPU cores; reproduces all CSVs and PNGs in `results/phase2_sim/`):

```bash
python phase2_sim/run_phase2.py
```

**Phase 1 on real files:**

```bash
# Classic daily files, northbound
python phase1_pems/run_phase1.py \
    --meta data/vds_config.xml \
    --station "data/station_5min/d07_text_station_5min_*.txt.gz" \
    --incidents "data/chp/all_text_chp_incidents_month_*.txt.gz" \
    --dir N --out phase1_pems/outputs/nb

# Live snapshots (each file is one 5-minute interval)
python phase1_pems/run_phase1.py --meta data/vds_config.xml \
    --station "data/live/5minagg_*.txt" --dir N --out phase1_pems/outputs/live_nb
```

`--incidents` is optional; without it the run warns that upstream waves were not checked against incidents. Raw downloads go under `data/`, which is git-ignored.

## Repository layout

```
phantom-jams-405/
├── README.md
├── LICENSE                          # MIT
├── requirements.txt                 # numpy, matplotlib, pandas, pytest
├── demo/
│   ├── ring_road_demo.py            # 30-car ring road: IDM vs. bilateral switch
│   └── outputs/
│       ├── time_space_comparison.png
│       ├── speed_metrics.png
│       └── metrics.txt
├── phase1_pems/
│   ├── README.md
│   ├── pems_loader.py               # PeMS metadata, 5-min data, CHP incidents
│   ├── wave_detector.py             # slowdown components + propagation speed
│   ├── run_phase1.py                # CLI runner + --synthetic-test
│   ├── analyze_real_i405.py         # 5-weekday Nov–Dec 2026 I-405 audit
│   └── test_phase1.py               # 16 unit tests
├── phase2_sim/
│   ├── highway_env.py               # 100-car heterogeneous IDM corridor + cut-ins + safety shield
│   ├── controllers.py               # FollowerStopper, Bilateral, Cloud Look-Ahead
│   ├── run_phase2.py                # penetration, latency, and cut-in benchmarks + plots
│   └── test_phase2.py               # 17 unit & integration tests
├── results/
│   ├── phase1_i405/                 # versioned real PeMS CSVs & heatmaps
│   └── phase2_sim/                  # versioned Phase 2 CSV summaries & PNG plots
├── phase3_resilient/
│   ├── corridor.py                  # Phase 2 corridor with pluggable AV controllers
│   ├── controllers.py               # Resilient Cloud + Gap-Ceiling Cloud ablation
│   ├── run_benchmarks.py            # main matrix, threshold and latency sweeps
│   ├── plots.py                     # comparison and sensitivity figures
│   ├── results/                     # phase3_benchmarks.csv, phase3_summary.json
│   └── figures/                     # phase3_resilience_comparison.png, phase3_sensitivity_and_tradeoff.png
├── tests/
│   └── test_phase3.py               # 41 Phase 3 tests
└── phase3_adversarial/
    └── README.md                    # planned: adversarial driver stress tests
```

## References

1. Y. Sugiyama et al., "Traffic jams without bottlenecks—experimental evidence for the physical mechanism of the formation of a jam," *New Journal of Physics* 10, 033001, 2008. [iopscience.iop.org](https://iopscience.iop.org/article/10.1088/1367-2630/10/3/033001)
2. B. K. P. Horn and L. Wang, "Wave Equation of Suppressed Traffic Flow Instabilities," *IEEE Transactions on Intelligent Transportation Systems* 19(9), 2955–2964, 2018. [Author PDF](https://people.csail.mit.edu/bkph/papers/Bilateral_Control)
3. R. E. Stern et al., "Dissipation of stop-and-go waves via control of autonomous vehicles: Field experiments," *Transportation Research Part C: Emerging Technologies* 89, 205–221, 2018. [arXiv:1705.01693](https://arxiv.org/abs/1705.01693)

## License

Released under the [MIT License](LICENSE). Copyright (c) 2026 Daksh Jain.
