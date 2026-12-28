# Phantom Jams on the 405

**[Live Interactive Visualizer](https://duckymaster546.github.io/phantom-jams-405/)** — open the 100-car highway loop in your browser. No install.

Research project by Daksh Jain (UCLA Computer Science & Engineering, Class of 2030) on stop-and-go waves on I-405 through the Sepulveda Pass: where backward-moving waves appear in Caltrans PeMS loop-detector data, and what damps them.

**Results so far (ring-road demo, 30 cars on a 400 m ring):**

| Result | Value |
| --- | --- |
| Jam wave speed, human (IDM) drivers, after one car starts 0.8 m/s slower | −13.69 km/h (upstream) |
| Speed std. dev., human drivers → after switching to modified bilateral control (k_eq = 0.2) at t = 240 s | 16.66 → 0.01 km/h |
| Same switch with pure Horn bilateral control (k_eq = 0, no equilibrium-speed pull) | 16.66 → 0.19 km/h, settling at 25.17 km/h instead of 32.89 km/h |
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
* **Tested.** 146 unit tests pass across Phase 1 (16 synthetic PeMS/wave-detector tests and 10 multi-corridor audit tests), Phase 2 (17 corridor simulator, controller, latency, cut-in, and safety-shield tests), Phase 3 (41 cut-in resilience, parity, detection, and reproducibility tests), the rigor checks (9 tests for 95% confidence intervals, paired seeds, the closed-loop throughput identity, and the pure Horn ring-road comparison), the Phase 4 multi-lane tests (20 tests), and the adversarial stress-test checks (33 tests).

## Roadmap

| Phase | Folder | Goal | Status |
| --- | --- | --- | --- |
| Demo | [`demo/`](demo/) | 30-car ring road: a jam forms with human drivers and melts under bilateral control | ✅ Built & verified |
| Phase 1 | [`phase1_pems/`](phase1_pems/) | Find backward-moving waves in Caltrans PeMS data on I-405 Sepulveda Pass; separate incident-linked waves from candidate phantom jams | ✅ Pipeline built & audited on 5 real Nov–Dec 2026 I-405 weekdays · ⏳ CHP incident screening pending |
| Phase 2 | [`phase2_sim/`](phase2_sim/) | 100-car heterogeneous IDM highway corridor comparing FollowerStopper, Bilateral, and delayed Cloud Look-Ahead AVs under penetration sweeps, latency, and lane cut-ins | ✅ Built & verified (870 runs over 30 paired seeds, 0 collisions) |
| Phase 3 | [`phase3_resilient/`](phase3_resilient/) | Cut-in-resilient Cloud Look-Ahead: keep jam damping when there are no cut-ins, and recover throughput and cut hard braking when impatient drivers cut into AV gaps | ✅ Built & verified (960 runs over 30 paired seeds, 0 collisions) |
| Phase 4 | [`phase4_multilane/`](phase4_multilane/) | 3-lane ring road where human drivers change lanes with MOBIL; benchmark human, Cloud Look-Ahead, and Resilient Cloud with natural cut-ins | ✅ Core built · ✅ Benchmark built & verified (25 runs over 5 paired seeds, 0 collisions) |
| Later | [`phase3_adversarial/`](phase3_adversarial/) | Stress-test the fixes against adversarial / non-cooperative drivers | ✅ Built & verified (7,020 runs over 30 paired seeds, 0 collisions) |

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

    subgraph SIM["Phases 2 & 3 · custom Python corridor simulator (built)"]
        P2["Phase 2 · phase2_sim<br/>100-car heterogeneous IDM loop<br/>FollowerStopper, Bilateral, Cloud Look-Ahead<br/>penetration, latency, cut-in benchmarks"]
        P3R["Phase 3 · phase3_resilient<br/>Resilient Cloud + Gap-Ceiling ablation<br/>30 paired seeds, 95% CIs"]
        P2 --> P3R
    end

    subgraph NEXT["Adversarial stress test (built)"]
        P3["phase3_adversarial<br/>fake slowdown alerts + consensus defense<br/>30 paired seeds, 95% CIs"]
    end

    OUT -. "motivates" .-> P2
    PLOTS -. "preview of bilateral control" .-> P2
    P3R -.-> P3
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

This is a **modified** bilateral controller. The $k_{\text{eq}}\,(v_{\text{eq}} - v_i)$ term pulls every car toward the known equilibrium speed $v_{\text{eq}} = 32.89$ km/h, which pure Horn bilateral control does not use. All 30 cars are also identical and noise-free: same IDM parameters, same gains, and no acceleration noise, unlike the heterogeneous, noisy drivers in Phases 2 and 3. Both facts help the speed spread collapse to 0.01 km/h. The comparison below reruns Scenarios B and C with $k_{\text{eq}} = 0$.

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

#### Pure Horn bilateral control (k_eq = 0)

The same script reruns the switch and the from-t = 0 scenarios with the equilibrium-speed pull removed. Numbers are from the same [`metrics.txt`](demo/outputs/metrics.txt).

| Metric | Switch at t = 240 s, modified (k_eq = 0.2) | Switch at t = 240 s, pure Horn (k_eq = 0) | From t = 0, modified (k_eq = 0.2) | From t = 0, pure Horn (k_eq = 0) |
| --- | --- | --- | --- | --- |
| Measurement window | t = 303–600 s (settled) | t = 410–600 s (settled) | Whole run | Whole run |
| Min / max / mean speed (km/h) | 32.78 / 33.01 / 32.89 | 24.40 / 25.94 / 25.17 | 30.01 / 32.98 / 32.89 | 30.01 / 32.89 / 32.80 |
| Speed std. dev. (km/h) | 0.01 | 0.19 | 0.52 (largest) | 0.52 (largest) |
| Time to damp std. dev. below 1 km/h | 33.25 s after switch | 139.50 s after switch | — | — |
| Hard-braking events after switch | 1 | 0 | — | — |
| Minimum bumper gap (m) | 1.92 | 0.39 | 8.09 | 8.07 |

Pure Horn bilateral control still evens out the speeds: the spread falls to 0.19 km/h, far below the human 16.66 km/h. But it takes about four times as long (139.50 s vs 33.25 s), and the ring settles at a lower common speed, 25.17 km/h instead of the 32.89 km/h equilibrium. So the 0.01 km/h result, and the return to exactly the equilibrium speed, come from identical noise-free cars plus the extra $k_{\text{eq}}$ pull toward the known equilibrium speed. When bilateral control starts at t = 0, the nudge is small and both versions behave almost the same (largest spread 0.52 km/h).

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
| [`phase1_pems/analyze_multicorridor.py`](phase1_pems/analyze_multicorridor.py) | Same 5-weekday audit extended to District 7 I-10, I-210 and US-101, compared with I-405. |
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

### Multi-corridor audit: I-10, I-210 and US-101 (Nov–Dec 2026)

The same five weekdays and the same live-sensor rule were applied to District 7 I-10, I-210 and US-101, next to the two I-405 corridors, with [`phase1_pems/analyze_multicorridor.py`](phase1_pems/analyze_multicorridor.py). Corridor definitions and comparison helpers are in [`phase1_pems/corridor_audit.py`](phase1_pems/corridor_audit.py). Each freeway is audited in both directions over its full District 7 mainline extent (I-10 and I-210 run east–west; US-101 runs north–south and continues into Ventura County).

**Live-sensor rule** (the rule already used for District 12 I-405): a 5-minute cell is kept only if its % observed is at least 50, and a station is kept only if at least 80% of its cells remain. The wave detector runs only when at least one station is kept. If no station is kept, the corridor/direction/day is marked offline: health metrics are saved and no wave counts are reported, because the remaining speeds are PeMS estimates.

**East–west directions.** Absolute postmile increases toward the east on I-10 and I-210 (checked against station longitude in `vds_config.xml`). Eastbound traffic therefore drives toward increasing postmile, like northbound, and westbound traffic drives toward decreasing postmile, like southbound. The detector is called with `N` for EB and `S` for WB, so backward-moving waves are negative in all four directions.

Per-day metrics: [`results/phase1_multicorridor/summary.csv`](results/phase1_multicorridor/summary.csv). Totals over the five days: [`results/phase1_multicorridor/comparison.csv`](results/phase1_multicorridor/comparison.csv). Components touching at least 3 stations: [`results/phase1_multicorridor/waves.csv`](results/phase1_multicorridor/waves.csv). US-101 split by county: [`results/phase1_multicorridor/us101_by_county.csv`](results/phase1_multicorridor/us101_by_county.csv).

| Corridor and direction (5 weekdays) | Mainline stations | Live stations used | Mean % observed, all stations | Imputed 0%-observed cells, all stations | Candidate upstream waves (−25 to −10 km/h) | Stationary | Downstream |
| --- | --- | --- | --- | --- | --- | --- | --- |
| I-405 Sepulveda Pass (D7) NB | 21 | 0 | 1.19 | 95.24 | offline, detector not run | – | – |
| I-405 Sepulveda Pass (D7) SB | 23 | 0 | 0.00 | 100.00 | offline, detector not run | – | – |
| I-405 Orange County (D12) NB | 68 | 16–28 | 19.66–38.14 | 55.88–73.53 | 0 | 0 | 0 |
| I-405 Orange County (D12) SB | 70 | 13–20 | 14.75–24.44 | 65.71–77.21 | 0 | 1 | 0 |
| I-10 (D7) EB | 121 | 25–31 | 20.45–25.21 | 73.55–77.69 | 0 | 2 | 0 |
| I-10 (D7) WB | 118 | 31–40 | 24.68–32.08 | 66.10–73.73 | 1 | 9 | 1 |
| I-210 (D7) EB | 82 | 34–36 | 38.11–43.29 | 53.66–57.32 | 0 | 0 | 0 |
| I-210 (D7) WB | 90 | 31–37 | 32.56–38.76 | 57.78–64.44 | 0 | 4 | 0 |
| US-101 (D7) NB | 89 | 6–7 | 6.09–7.47 | 92.13–93.26 | 0 | 1 | 0 |
| US-101 (D7) SB | 98 | 7–9 | 6.68–9.16 | 90.82–92.86 | 0 | 0 | 0 |

Ranges are the lowest and highest daily values across the five weekdays. "Mean % observed, all stations" and "imputed" describe every mainline station, including offline ones; the kept live stations themselves averaged 79.42–100.00% observed.

**Findings:**

1. **I-10 and I-210 have live sensors, but only on part of each freeway.** On I-10 the live stations lie between Abs PM 20.04 and 46.10; no I-10 station west of Abs PM 20 was live on any of the five days. On I-210 the live stations lie between Abs PM 7.73 and 52.23. The largest gap between neighbouring live stations was 4.33–8.15 mi on I-10 and 2.85–9.02 mi on I-210.
2. **One candidate upstream wave, on I-10 westbound.** On `2026-11-18`, 05:10–05:40, a slowdown touching 7 stations between Abs PM 20.53 and 23.39 moved backward at −10.51 km/h (R² = 0.96). It is a candidate only: CHP incident logs are unavailable, so it has not been checked against crash records. No other corridor or direction had a candidate upstream wave.
3. **Most classified slowdowns were stationary.** I-10 WB had 9 stationary components and 1 downstream component (+10.97 km/h, `2026-12-01` 17:00–17:35); I-10 EB had 2 stationary; I-210 WB had 4 stationary; I-210 EB had none.
4. **US-101 is mostly imputed.** Across District 7, 92.13–93.26% (NB) and 90.82–92.86% (SB) of US-101 cells were 0% observed, and only 6–7 NB and 7–9 SB stations were kept as live. In Los Angeles County, US-101 NB had 1 live station out of 72 (98.61% imputed cells), which is too few to track a wave across stations. US-101 SB in Los Angeles County had 3–4 live stations out of 80 (95.00–96.25% imputed), with gaps up to 9.78 mi. The detector found no candidate upstream waves on US-101 and 1 stationary component (NB, `2026-11-17` 13:55–15:30, Abs PM 43.78–47.61, −4.93 km/h, in Ventura County). Live US-101 stations were up to 33.60 mi (NB) and 21.89 mi (SB) apart, so a wave moving between them cannot be tracked.
5. **I-405 Sepulveda Pass stays offline** under the same rule (0 live stations in both directions on all five days), matching the earlier I-405 audit. District 12 I-405 reproduces the earlier result: 0 candidate upstream waves and 1 stationary component (SB, `2026-12-02`, −6.37 km/h).

> **In plain English:** I checked three more LA freeways with the same sensor test used on the 405. The 10 and the 210 have working sensors on their eastern parts, but not on their western ends. The 101 is mostly filled-in estimates, and in LA County the northbound 101 had only one working sensor. Across all of these freeways and five weekdays, the detector found one slowdown that moved backward at stop-and-go speed: on the westbound 10 on Nov 18, at about −10.5 km/h. It still needs crash records to rule out an incident. The other clear slowdowns stayed in one place.

![Mean % observed by corridor, direction and day](results/phase1_multicorridor/pct_observed_heatmap.png)

*Mean % observed across all mainline stations. Low values mean most speeds are PeMS estimates.*

![Share of stations kept as live by corridor, direction and day](results/phase1_multicorridor/live_station_share_heatmap.png)

*Share of mainline stations kept by the live-sensor rule.*

![Live-only speed heatmaps for I-405 D12, I-10, I-210 and US-101 on 2026-12-02](results/phase1_multicorridor/live_speed_heatmaps_2026_12_02.png)

*Live-only speeds on Wednesday, 2026-12-02. Grey cells are missing or below 50% observed. Dashed lines mark classified stationary slowdowns. US-101 panels show wide gaps between the few live stations.*

Full details, file formats, and download notes: [`phase1_pems/README.md`](phase1_pems/README.md).

## Phase 2: Multi-Controller & Cut-In Benchmark

Goal: move beyond the idealized 30-car ring-road demo (where 100% of cars switched to bilateral control at once) to test **partial-penetration autonomous vehicles (2%–20%)** in a **heterogeneous 100-car highway corridor** (2.0 km, IDM human drivers with per-driver parameter variation and acceleration noise, backward jam wave speed **−14.40 km/h** on seed 42).

AV controllers engage at **t = 120 s** *after* real stop-and-go waves are already rolling; steady-state metrics are measured over **t = 200–420 s** across **30 paired random seeds** (`42–71`). Every controller runs on the same 30 seeds, so controller comparisons are paired by seed. Results are reported as mean ± 95% confidence interval (two-sided Student-t interval). Every controller passes through a hard physical safety shield (**0 collisions** across all 870 runs).

> **In plain English:** Phase 2 built a 100-car virtual freeway. When nobody cuts in, self-driving cars that get an early heads-up about slowdowns ahead wipe out the jams: 0 hard brakes at 5% self-driving cars, and about 37% more throughput. On this closed loop, throughput is just 50 cars/km times the average speed, so that is the same as a 37% higher average speed, and it is a result for this idealized loop, not a prediction for the real 405. But those cars leave a big cushion in front of them, and impatient drivers cut into that gap about 59 times per run. That forces hard brakes (151 per run) and drops throughput to 1,243.8 veh/hr, below the all-human 1,362.8 veh/hr.

| File | What it does |
| --- | --- |
| [`phase2_sim/highway_env.py`](phase2_sim/highway_env.py) | 100-car heterogeneous IDM corridor, stochastic lane cut-ins into enlarged AV buffer gaps (> 28 m) modeled by relocating (teleporting) the human car with the largest gap elsewhere on the loop, delayed downstream telemetry ring buffer, and collision-prevention safety shield. |
| [`phase2_sim/controllers.py`](phase2_sim/controllers.py) | Local-only **FollowerStopper** (Stern et al. 2018), local-only **Bilateral Control** (Horn & Wang 2018) with speed-dependent front safety, and **Cloud Look-Ahead** (250–550 m downstream speed advisory delayed by `τ_cloud`). |
| [`phase2_sim/run_phase2.py`](phase2_sim/run_phase2.py) | Runs Experiments A (penetration sweep), B (cloud latency sweep), and C (cut-in stress test) over 30 paired seeds, writing CSV summaries with 95% CIs, paired differences vs. the human baseline (`paired_vs_human.csv`), and plots to [`results/phase2_sim/`](results/phase2_sim/). |
| [`phase2_sim/test_phase2.py`](phase2_sim/test_phase2.py) | 17 pytest unit and integration tests covering wave formation, zero collisions, controller zones, latency sensitivity, cut-ins, and seed reproducibility. |

### Verified results (30 paired seeds, mean ± 95% CI)

**How to read "throughput" here.** The corridor is a 2.0 km closed loop with a fixed 100 vehicles (density = 50 veh/km), and throughput is computed as density × mean speed. So `throughput (veh/hr)` is strictly proportional to mean speed (`50 × mean_speed_kmh`): a "+37% throughput" change is exactly a +37% change in average speed. These gains are a property of this idealized 1D closed loop, **not a prediction for the real I-405**. Real-world field tests such as CIRCLES focused primarily on wave smoothing and fuel savings.

**Cut-in model.** A simulated 1D cut-in relocates (teleports) the human vehicle with the largest gap anywhere on the loop into the AV's gap, which keeps the car count fixed at 100. It is a tractable 1D shortcut, not real multi-lane merging.

**Experiment A — Head-to-head controller comparison (no cut-ins):**

| Controller | AV Share | Mean Speed (km/h) | Speed Std. Dev. (km/h) | Throughput (veh/hr) | Hard Brakes (a < −2 m/s²) | Energy Proxy max(0, v·a) (W/kg) |
| --- | --- | --- | --- | --- | --- | --- |
| Human baseline (IDM) | 0% | 27.25 ± 0.60 | 29.95 ± 0.95 | 1,362.8 ± 29.9 | 460.0 ± 56.9 | 1.91 ± 0.09 |
| Bilateral (local) | 5% | 27.49 ± 0.54 | 30.02 ± 0.95 | 1,374.3 ± 27.1 | 597.3 ± 61.0 | 1.89 ± 0.09 |
| FollowerStopper (local) | 5% | 27.20 ± 0.73 | 24.37 ± 0.42 | 1,359.9 ± 36.5 | 30.8 ± 17.8 | 0.97 ± 0.01 |
| **Cloud Look-Ahead (τ = 2 s)** | 5% | **37.32 ± 0.63** | **4.48 ± 0.55** | **1,866.2 ± 31.6** | **0.0 ± 0.0** | **0.64 ± 0.04** |
| Bilateral (local) | 10% | 27.89 ± 0.47 | 30.12 ± 0.96 | 1,394.3 ± 23.5 | 724.7 ± 61.1 | 1.85 ± 0.10 |
| FollowerStopper (local) | 10% | 26.91 ± 0.84 | 22.40 ± 0.55 | 1,345.3 ± 41.9 | 47.9 ± 15.8 | 0.78 ± 0.01 |
| **Cloud Look-Ahead (τ = 2 s)** | 10% | **37.38 ± 0.98** | **3.13 ± 0.78** | **1,868.9 ± 48.9** | **0.6 ± 1.1** | **0.46 ± 0.04** |

**Experiment B — Cloud latency sensitivity (5% AV, no cut-ins):**

| Latency τ_cloud | Mean Speed (km/h) | Speed Std. Dev. (km/h) | Throughput (veh/hr) | Hard Brakes | Energy Proxy (W/kg) |
| --- | --- | --- | --- | --- | --- |
| 0 s | 37.80 ± 0.55 | 4.02 ± 0.54 | 1,890.1 ± 27.7 | 0.0 ± 0.0 | 0.58 ± 0.03 |
| 2 s | 37.32 ± 0.63 | 4.48 ± 0.55 | 1,866.2 ± 31.6 | 0.0 ± 0.0 | 0.64 ± 0.04 |
| 5 s | 36.51 ± 0.75 | 5.20 ± 0.59 | 1,825.5 ± 37.7 | 0.0 ± 0.0 | 0.72 ± 0.04 |
| 10 s | 34.87 ± 1.17 | 6.52 ± 0.77 | 1,743.5 ± 58.7 | 0.4 ± 0.7 | 0.84 ± 0.05 |
| 20 s | 30.24 ± 2.00 | 10.90 ± 1.56 | 1,512.1 ± 100.0 | 0.9 ± 0.7 | 0.92 ± 0.05 |

**Experiment C — Lane cut-in stress test (5% AV, impatient drivers merging into AV gaps > 28 m):**

| Controller (5% AV) | Cut-Ins / Run | Speed Std. Dev. (no cut-ins → with cut-ins) | Throughput (no cut-ins → with cut-ins) | Hard Brakes (no cut-ins → with cut-ins) |
| --- | --- | --- | --- | --- |
| FollowerStopper (local) | 30.9 ± 0.9 | 24.37 → 23.88 km/h | 1,359.9 → 1,331.7 veh/hr | 30.8 → 293.3 |
| Bilateral (local) | 23.1 ± 0.9 | 30.02 → 28.09 km/h | 1,374.3 → 1,385.8 veh/hr | 597.3 → 653.3 |
| Cloud Look-Ahead (τ = 2 s) | 58.9 ± 2.6 | **4.48 → 12.52 km/h** | **1,866.2 → 1,243.8 veh/hr** | **0.0 → 150.9** |
| Human baseline (0% AV, no AVs to cut in front of) | 0.0 | 29.95 km/h | 1,362.8 veh/hr | 460.0 |

![Phase 2 time-space comparison of human baseline, bilateral, FollowerStopper, and Cloud Look-Ahead at 5% AV](results/phase2_sim/spacetime_comparison.png)

*Time-space diagrams at 5% AV penetration (seed 42, no cut-ins). Dashed line marks t = 120 s when AV controllers engage; dark trajectories are the 5 AVs.*

![Phase 2 cloud latency sensitivity and lane cut-in stress test](results/phase2_sim/latency_and_cutins.png)

*Left: Cloud Look-Ahead degrades as telemetry latency grows from 0 s to 20 s, though it remains smoother than the local-only controllers up to 20 s. Right: impatient lane cut-ins into AV buffer gaps (> 28 m) severely erode Cloud Look-Ahead's smoothing and throughput gains. Error bars are 95% CIs over 30 paired seeds.*

**Key findings:**

1. **Bilateral control breaks down at low penetration in heterogeneous human traffic.** While 100% bilateral adoption melted jams in the 30-car ring demo, bilateral AVs at 2%–20% penetration do not damp waves (speed std. dev. ≈ 30 km/h, about the same as the human 29.95 km/h) and increase hard-braking events (paired difference vs. humans at 5% AV, no cut-ins: +137.3 hard brakes, 95% CI [+110.0, +164.7]).
2. **Local FollowerStopper cuts hard braking without a cloud, while Cloud Look-Ahead delivers the biggest throughput jump.** At 5% penetration with no cut-ins, FollowerStopper cuts hard braking from `460.0` to `30.8` and lowers the acceleration energy proxy (`1.91 → 0.97 W/kg`), while its throughput is statistically indistinguishable from humans (paired difference −2.8 veh/hr, 95% CI [−20.7, +15.1]). Cloud Look-Ahead (`τ = 2 s`) cuts speed std. dev. from `29.95` to `4.48 km/h` and raises throughput by **+37%** (`1,362.8 → 1,866.2 veh/hr`; paired difference +503.4 veh/hr, 95% CI [+473.4, +533.4]). Because throughput on this closed loop is 50 veh/km × mean speed, that is the same +37% in average speed, and it describes this idealized loop only.
3. **Latency hurts gradually, but lane cut-ins are the real Achilles' heel.** Cloud Look-Ahead keeps most of its gain through `10 s` of delay and loses more by `20 s` (`1,512.1 veh/hr`). When impatient drivers cut into enlarged AV gaps (> 28 m), Cloud Look-Ahead at 5% AV sees `58.9` cut-ins per run, speed std. dev. rises from `4.48` to `12.52 km/h`, hard brakes rise from `0.0` to `150.9`, and throughput falls below the human baseline (`1,243.8` vs `1,362.8 veh/hr`; paired difference −119.0 veh/hr, 95% CI [−217.3, −20.7]).

Full CSV tables (`penetration_sweep.csv`, `latency_sweep.csv`, `cutin_stress.csv`, `paired_vs_human.csv`) and `controller_comparison.png` are saved under [`results/phase2_sim/`](results/phase2_sim/).

## Phase 3: Cut-In-Resilient Cloud Control

Phase 2 found that Cloud Look-Ahead damps phantom jams by opening a large front buffer gap, but that same gap invites impatient drivers to cut in. Phase 3 asks whether an AV can keep the buffer when nobody cuts in and still cope once cut-ins start.

> **In plain English:** Simply capping the gap fails, because it removes the cushion that absorbs the jam and brings back hard braking (542 hard brakes per run at 5% self-driving cars). Resilient Cloud stays in jam-killing mode until a car cuts in, then alerts the other self-driving cars to tighten their following distance. When nobody cuts in, it keeps the full jam-killing benefit. When drivers do cut in, it clearly beats the naive cloud controller: about 12% more throughput at 5% self-driving cars and about 36% more at 10%, with fewer hard brakes and zero collisions. **But compared with traffic where every car is driven by a human, it does not clearly win on throughput at either 5% or 10%.** Its average is about 2% higher than all-human traffic in both cases, but the 95% confidence intervals of the paired differences include zero, so with 30 runs the difference cannot be told apart from noise. It does clearly beat all-human traffic on smoothness and hard braking.

**The tradeoff.** The buffer is what damps the waves, so capping it all the time breaks the fix. The ablation `gap_ceiling_cloud` adds a static 24 m ceiling on top of Cloud Look-Ahead: with cut-ins **off** at 5% AV, throughput falls from `1,866.2` to `1,308.3 veh/hr` and hard brakes rise from `0.0` to `542.4`.

**Adaptive Cut-In-Aware Cloud Controller (`resilient_cloud`).** Every AV starts in plain Cloud Look-Ahead mode. Each AV watches its own front gap; a one-step drop larger than `4.0 m` means a vehicle appeared in front. That check is local and causal: it uses no simulator threshold and no future information. The AV that sees it raises a fleet-wide cloud alert, and from then on every AV drives a cut-in-resilient IDM regime (`T = 1.4 s`, `s0 = 2.5 m`, `a = 0.8 m/s²`, `b = 1.6 m/s²`, desired speed = local reference speed). With cut-ins off the alert never fires, so the controller matches Cloud Look-Ahead exactly.

| File | What it does |
| --- | --- |
| [`phase3_resilient/corridor.py`](phase3_resilient/corridor.py) | Phase 2 corridor loop with pluggable AV controllers and persistent vehicle IDs; bit-for-bit identical to `run_simulation` for Phase 2 controllers. |
| [`phase3_resilient/controllers.py`](phase3_resilient/controllers.py) | `ResilientCloudController` and the `GapCeilingCloudController` ablation. |
| [`phase3_resilient/run_benchmarks.py`](phase3_resilient/run_benchmarks.py) | Main matrix plus cut-in threshold and cloud latency sweeps over 30 paired seeds (42–71); writes per-run CSV and a JSON summary with 95% CIs and paired differences to [`phase3_resilient/results/`](phase3_resilient/results/). |
| [`phase3_resilient/plots.py`](phase3_resilient/plots.py) | Writes the two figures below to [`phase3_resilient/figures/`](phase3_resilient/figures/). |
| [`tests/test_phase3.py`](tests/test_phase3.py) | 41 pytest tests: Phase 2 parity, zero collisions, detection and switching, cut-in-off parity, reproducibility, and output files. |

### Verified results (30 paired seeds, mean ± 95% CI, τ_cloud = 2 s)

As in Phase 2, the loop holds a fixed 100 cars on 2.0 km, so throughput (veh/hr) = 50 × mean speed (km/h), and cut-ins are the same 1D teleport shortcut.

| Cut-ins | AV share | Controller | Mean speed (km/h) | Speed std. dev. (km/h) | Throughput (veh/hr) | Hard brakes | Cut-ins / run |
| --- | --- | --- | --- | --- | --- | --- | --- |
| OFF | 0% | Human baseline | 27.25 ± 0.60 | 29.95 ± 0.95 | 1,362.8 ± 29.9 | 460.0 ± 56.9 | 0.0 ± 0.0 |
| OFF | 5% | FollowerStopper | 27.20 ± 0.73 | 24.37 ± 0.42 | 1,359.9 ± 36.5 | 30.8 ± 17.8 | 0.0 ± 0.0 |
| OFF | 5% | Cloud Look-Ahead | 37.32 ± 0.63 | 4.48 ± 0.55 | 1,866.2 ± 31.6 | 0.0 ± 0.0 | 0.0 ± 0.0 |
| OFF | 5% | Gap-Ceiling Cloud (24 m) | 26.17 ± 0.72 | 28.50 ± 0.79 | 1,308.3 ± 36.2 | 542.4 ± 47.6 | 0.0 ± 0.0 |
| OFF | 5% | **Resilient Cloud** | **37.32 ± 0.63** | **4.48 ± 0.55** | **1,866.2 ± 31.6** | **0.0 ± 0.0** | **0.0 ± 0.0** |
| OFF | 10% | FollowerStopper | 26.91 ± 0.84 | 22.40 ± 0.55 | 1,345.3 ± 41.9 | 47.9 ± 15.8 | 0.0 ± 0.0 |
| OFF | 10% | Cloud Look-Ahead | 37.38 ± 0.98 | 3.13 ± 0.78 | 1,868.9 ± 48.9 | 0.6 ± 1.1 | 0.0 ± 0.0 |
| OFF | 10% | Gap-Ceiling Cloud (24 m) | 25.93 ± 1.37 | 26.62 ± 1.45 | 1,296.3 ± 68.4 | 498.8 ± 43.3 | 0.0 ± 0.0 |
| OFF | 10% | **Resilient Cloud** | **37.38 ± 0.98** | **3.13 ± 0.78** | **1,868.9 ± 48.9** | **0.6 ± 1.1** | **0.0 ± 0.0** |
| ON | 0% | Human baseline | 27.25 ± 0.60 | 29.95 ± 0.95 | 1,362.8 ± 29.9 | 460.0 ± 56.9 | 0.0 ± 0.0 |
| ON | 5% | FollowerStopper | 26.63 ± 1.05 | 23.88 ± 0.80 | 1,331.7 ± 52.7 | 293.3 ± 45.2 | 30.9 ± 0.9 |
| ON | 5% | Cloud Look-Ahead | 24.88 ± 2.21 | 12.52 ± 1.15 | 1,243.8 ± 110.6 | 150.9 ± 35.7 | 58.9 ± 2.6 |
| ON | 5% | Gap-Ceiling Cloud (24 m) | 25.64 ± 0.83 | 26.26 ± 0.62 | 1,281.8 ± 41.6 | 291.6 ± 37.1 | 32.9 ± 1.9 |
| ON | 5% | **Resilient Cloud** | **27.88 ± 1.52** | **15.40 ± 1.90** | **1,394.0 ± 76.1** | **77.9 ± 10.1** | **51.8 ± 2.1** |
| ON | 10% | FollowerStopper | 25.50 ± 1.77 | 21.45 ± 1.73 | 1,274.9 ± 88.3 | 245.4 ± 32.5 | 49.4 ± 2.3 |
| ON | 10% | Cloud Look-Ahead | 20.50 ± 2.90 | 11.15 ± 1.21 | 1,025.2 ± 145.2 | 115.6 ± 20.0 | 99.7 ± 7.2 |
| ON | 10% | Gap-Ceiling Cloud (24 m) | 24.00 ± 1.52 | 22.72 ± 1.24 | 1,199.9 ± 75.9 | 291.2 ± 29.9 | 52.4 ± 4.5 |
| ON | 10% | **Resilient Cloud** | **27.89 ± 2.02** | **12.41 ± 2.26** | **1,394.3 ± 100.8** | **94.0 ± 9.7** | **72.7 ± 4.5** |

**Paired comparisons with cut-ins ON (same seed for both controllers, 30 pairs, throughput in veh/hr):**

| AV share | Comparison | Mean paired difference | 95% CI | CI excludes 0? |
| --- | --- | --- | --- | --- |
| 5% | Resilient Cloud − Cloud Look-Ahead | +150.2 (+12.1%) | [+80.5, +219.9] | Yes |
| 5% | Resilient Cloud − Human baseline | +31.2 (+2.3%) | [−34.2, +96.7] | **No** |
| 5% | Cloud Look-Ahead − Human baseline | −119.0 (−8.7%) | [−217.3, −20.7] | Yes (worse than humans) |
| 10% | Resilient Cloud − Cloud Look-Ahead | +369.1 (+36.0%) | [+256.8, +481.4] | Yes |
| 10% | Resilient Cloud − Human baseline | +31.6 (+2.3%) | [−51.2, +114.3] | **No** |
| 10% | Cloud Look-Ahead − Human baseline | −337.5 (−24.8%) | [−469.7, −205.4] | Yes (worse than humans) |

**Headline:** with cut-ins on, Resilient Cloud clearly beats the broken Cloud Look-Ahead at both 5% and 10% AV. **Against all-human traffic, Resilient Cloud does not clearly beat it on throughput at either 5% or 10% AV**: the mean is slightly higher (`1,394.0` and `1,394.3` vs `1,362.8 veh/hr`), but both paired 95% CIs include zero. It is clearly better than all-human traffic on hard brakes (5%: −382.0, 95% CI [−442.3, −321.8]; 10%: −366.0, 95% CI [−425.3, −306.7]) and on speed std. dev. (5%: −14.5 km/h, 95% CI [−15.8, −13.3]; 10%: −17.5 km/h, 95% CI [−19.2, −15.9]).

**Sensitivity at 5% AV, cut-ins ON (30 paired seeds, mean ± 95% CI; throughput in veh/hr, hard brakes per run):**

| Sweep | Value | Cloud Look-Ahead throughput | Resilient Cloud throughput | Cloud Look-Ahead hard brakes | Resilient Cloud hard brakes | Paired throughput difference, Resilient − Cloud [95% CI] |
| --- | --- | --- | --- | --- | --- | --- |
| Cut-in gap threshold | 20 m | 1,341.2 ± 107.5 | 1,350.8 ± 60.5 | 127.8 ± 33.5 | 96.3 ± 8.1 | +9.6 [−81.6, +100.8] |
| Cut-in gap threshold | 28 m | 1,243.8 ± 110.6 | 1,394.0 ± 76.1 | 150.9 ± 35.7 | 77.9 ± 10.1 | +150.2 [+80.5, +219.9] |
| Cut-in gap threshold | 36 m | 1,163.3 ± 90.8 | 1,412.9 ± 84.1 | 171.9 ± 27.2 | 72.4 ± 9.1 | +249.5 [+183.6, +315.5] |
| Cloud latency τ | 0 s | 1,272.7 ± 117.2 | 1,416.2 ± 84.6 | 175.6 ± 40.3 | 81.0 ± 8.5 | +143.5 [+47.3, +239.8] |
| Cloud latency τ | 2 s | 1,243.8 ± 110.6 | 1,394.0 ± 76.1 | 150.9 ± 35.7 | 77.9 ± 10.1 | +150.2 [+80.5, +219.9] |
| Cloud latency τ | 5 s | 1,192.3 ± 110.7 | 1,391.5 ± 78.9 | 152.5 ± 30.9 | 79.8 ± 12.7 | +199.2 [+134.9, +263.4] |
| Cloud latency τ | 10 s | 1,140.8 ± 90.3 | 1,392.2 ± 76.8 | 105.0 ± 23.3 | 77.7 ± 7.3 | +251.4 [+188.1, +314.6] |

![Phase 3 comparison of throughput, speed std. dev., hard brakes, and cut-ins with cut-ins off and on](phase3_resilient/figures/phase3_resilience_comparison.png)

*Main matrix at 5% and 10% AV, 30 paired seeds, mean ± 95% CI. With cut-ins off, Resilient Cloud is identical to Cloud Look-Ahead; with cut-ins on, it recovers throughput relative to Cloud Look-Ahead and cuts hard braking, but its throughput is close to the human baseline. The static gap ceiling loses the jam-damping benefit even with cut-ins off.*

![Phase 3 cut-in threshold sensitivity, cloud latency sensitivity, and throughput vs hard-brake scatter](phase3_resilient/figures/phase3_sensitivity_and_tradeoff.png)

*Left and middle: Resilient Cloud has higher mean throughput than Cloud Look-Ahead at every cut-in threshold (20–36 m) and every latency (0–10 s); the paired difference is clear at 28 m and 36 m and at every latency, but not at the 20 m threshold (95% CI [−81.6, +100.8]). Right: throughput vs hard brakes with cut-ins on. Error bars are 95% CIs.*

**Key findings:**

1. **No cost when nobody cuts in.** With cut-ins off, Resilient Cloud never raises an alert and matches Cloud Look-Ahead bit-for-bit on every seed: `1,866.2 veh/hr` at 5% AV and `1,868.9 veh/hr` at 10% AV, with `0.0` and `0.6` hard brakes per run.
2. **Recovery relative to Cloud Look-Ahead once cut-ins start.** At 10% AV with cut-ins on, throughput rises from `1,025.2` to `1,394.3 veh/hr` (paired +369.1, 95% CI [+256.8, +481.4], about +36%) and hard brakes fall from `115.6` to `94.0`. At 5% AV, throughput rises from `1,243.8` to `1,394.0 veh/hr` (paired +150.2, 95% CI [+80.5, +219.9], about +12%) and hard brakes fall from `150.9` to `77.9`. All 960 runs had 0 collisions.
3. **Not a clear throughput win over all-human traffic.** With cut-ins on, Resilient Cloud's throughput is `1,394.0 veh/hr` at 5% AV and `1,394.3 veh/hr` at 10% AV, versus `1,362.8 veh/hr` for all-human traffic. The paired differences (+31.2 and +31.6 veh/hr) have 95% CIs that include zero ([−34.2, +96.7] and [−51.2, +114.3]). So at both 5% and 10% AV, Resilient Cloud fixes most of the damage that cut-ins do to Cloud Look-Ahead, but it does **not** clearly beat all-human traffic on throughput. Its clear gains over humans with cut-ins on are fewer hard brakes and smoother speeds.
4. **Switching beats capping.** The static 24 m ceiling does reduce cut-ins, but it gives up the buffer that damps waves: with cut-ins off its speed std. dev. is `28.50 km/h` at 5% AV, close to the human baseline (`29.95`), and its hard-brake counts (`542.4` at 5% AV, `498.8` at 10% AV) are the highest of any cut-ins-off case.
5. **Honest caveat.** At 5% AV with cut-ins on, Resilient Cloud's speed std. dev. is `15.40 km/h`, higher than Cloud Look-Ahead's `12.52 km/h` (paired +2.89, 95% CI [+1.56, +4.22]), even though throughput and hard braking improve. Cut-ins per run stay high (`51.8` vs `58.9`). At 10% AV the std. dev. difference is not clear (`12.41` vs `11.15 km/h`; paired +1.26, 95% CI [−0.68, +3.20]).

```bash
python phase3_resilient/run_benchmarks.py   # ~74 s on 8 cores for 960 runs; writes results CSV + JSON
python phase3_resilient/plots.py            # writes the two figures
```

## Phase 4: Multi-Lane Highway with Natural MOBIL Lane Changes

Phases 2 and 3 used a single-lane loop where a "cut-in" teleported a car into an AV's gap. Phase 4 replaces that shortcut with a 3-lane ring road where human drivers change lanes on their own using MOBIL, the standard lane-change rule: a driver moves over only when it is safe for the car that will end up behind them and worth it after counting the other drivers. A lane change only switches the car's lane; the car keeps its position along the road, and nothing is teleported.

The benchmark uses 210 cars on a 2.0 km, 3-lane ring (35 cars/km/lane), with the on-ramp off. Each run lasts 300 s, and the first 80 s are warm-up. It compares all-human traffic with Cloud Look-Ahead and Resilient Cloud at 5% and 10% self-driving cars, on **5 paired seeds (42–46)**, for 25 runs in total. Autonomous cars stay in their lane. Cloud data is delayed by 2 s, as in Phases 2 and 3.

Reproduce it:

```bash
.venv/bin/python phase4_multilane/run_benchmarks.py
.venv/bin/python phase4_multilane/plots.py
```

### Verified results (5 paired seeds, mean ± 95% CI, τ_cloud = 2 s)

Throughput counts all 3 lanes together. On this closed ring it is proportional to mean speed, so it is not comparable in size to the single-lane Phase 2/3 numbers. A "natural cut-in" is a MOBIL lane change that puts the moving car in front of an existing car on the target lane.

| AV share | Controller | Mean speed (km/h) | Throughput (veh/hr) | Hard brakes / run | Natural cut-ins / run | Natural cut-ins / hr | Collisions |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0% | Human baseline | 69.36 ± 0.60 | 7,282.2 ± 62.8 | 8.0 ± 9.8 | 10.4 ± 9.7 | 170.2 ± 159.1 | 0 |
| 5% | Cloud Look-Ahead | 70.61 ± 0.49 | 7,414.3 ± 50.9 | 4.0 ± 5.0 | 5.8 ± 7.8 | 94.9 ± 128.0 | 0 |
| 5% | Resilient Cloud | 69.47 ± 2.82 | 7,294.2 ± 296.4 | 10.8 ± 20.8 | 18.0 ± 38.1 | 294.5 ± 623.8 | 0 |
| 10% | Cloud Look-Ahead | 71.88 ± 0.99 | 7,547.0 ± 103.9 | 0.0 ± 0.0 | 0.2 ± 0.6 | 3.3 ± 9.1 | 0 |
| 10% | Resilient Cloud | 68.58 ± 5.62 | 7,201.0 ± 590.1 | 73.8 ± 127.2 | 165.2 ± 285.3 | 2,703.3 ± 4,668.5 | 0 |

**Paired comparisons (same seed for both controllers, 5 pairs):**

| AV share | Comparison | Metric | Mean paired difference | 95% CI | CI excludes 0? |
| --- | --- | --- | --- | --- | --- |
| 5% | Cloud Look-Ahead − Human | Throughput (veh/hr) | +132.0 (+1.8%) | [+116.2, +147.9] | Yes |
| 5% | Resilient Cloud − Human | Throughput (veh/hr) | +12.0 (+0.2%) | [−336.2, +360.2] | **No** |
| 5% | Resilient Cloud − Cloud Look-Ahead | Throughput (veh/hr) | −120.1 | [−453.4, +213.3] | **No** |
| 10% | Cloud Look-Ahead − Human | Throughput (veh/hr) | +264.7 (+3.6%) | [+214.8, +314.7] | Yes |
| 10% | Cloud Look-Ahead − Human | Natural cut-ins / run | −10.2 | [−20.1, −0.3] | Yes |
| 10% | Resilient Cloud − Human | Throughput (veh/hr) | −81.2 (−1.1%) | [−685.7, +523.2] | **No** |
| 10% | Resilient Cloud − Human | Hard brakes / run | +65.8 | [−54.2, +185.8] | **No** |
| 10% | Resilient Cloud − Cloud Look-Ahead | Throughput (veh/hr) | −345.9 | [−949.5, +257.6] | **No** |

**Why Resilient Cloud's averages are so spread out (per seed):**

| AV share | Seed | Throughput (veh/hr) | Hard brakes | Natural cut-ins | Cut-in detections |
| --- | --- | --- | --- | --- | --- |
| 5% | 42, 43, 44, 45 | same as Cloud Look-Ahead on each seed | same as Cloud Look-Ahead | same as Cloud Look-Ahead | 0 |
| 5% | 46 | 6,869.8 | 40 | 72 | 38 |
| 10% | 42, 44, 45 | same as Cloud Look-Ahead on each seed | 0 | 0 | 0 |
| 10% | 43 | 6,729.7 | 161 | 356 | 242 |
| 10% | 46 | 6,636.4 | 208 | 470 | 371 |

On the seeds where Resilient Cloud never detects a cut-in, it behaves exactly like Cloud Look-Ahead. On seeds 46 (5% and 10%) and 43 (10%), its detector fires, and those runs have far more lane changes, more hard brakes, and lower throughput. With only 5 seeds, those few bad runs make the Resilient Cloud confidence intervals very wide.

> **In plain English:** When human drivers can change lanes on their own, plain Cloud Look-Ahead did best. It moved about 1.8% more traffic than all-human driving at 5% self-driving cars and about 3.6% more at 10%, and at 10% it also had fewer natural cut-ins and zero hard brakes. Resilient Cloud, the Phase 3 fix, did **not** beat all-human traffic here. Most of the time it acted exactly like Cloud Look-Ahead, but in 3 of its 10 runs its cut-in detector switched on and traffic got much choppier, with hundreds of lane changes and many hard brakes. Its average throughput ended up about the same as all-human traffic at 5% and slightly lower at 10%, and neither difference can be told apart from noise with 5 seeds. No run had a collision.

**Compared with the 1D Phase 2/3 findings:** In Phase 3, with teleported cut-ins on a jammed single-lane loop (about 27 km/h), Resilient Cloud clearly beat Cloud Look-Ahead on throughput (+12.1% at 5%, +36.0% at 10%) but did not clearly beat all-human traffic. In this multi-lane test the ranking flips: Cloud Look-Ahead clearly beats all-human traffic, and Resilient Cloud does not. The two experiments are not the same, though. This ring runs near free flow (about 69–72 km/h) instead of in a jam, cut-ins come from real lane changes instead of teleports, and there are 5 seeds instead of 30. So this shows the Phase 3 fix does not automatically carry over to multi-lane traffic; it does not by itself prove the 1D result was wrong.

![Phase 4 multi-lane comparison: throughput, hard brakes, and natural cut-in rate](phase4_multilane/figures/phase4_multilane_comparison.png)

*Black dots are individual seeds. Error bars are 95% CIs, which are wide for Resilient Cloud because of the few runs where its detector fires.*

![Lane-by-lane spacetime for seed 42](phase4_multilane/figures/phase4_lane_spacetime.png)

*Seed 42: a typical run, where Resilient Cloud at 10% AV never detects a cut-in and matches Cloud Look-Ahead. Traffic stays near free flow, with only mild slow patches in the human panel.*

![Lane-by-lane spacetime for seed 46](phase4_multilane/figures/phase4_lane_spacetime_seed46.png)

*Seed 46: Resilient Cloud at 10% AV (right column) shows repeated diagonal streaks from heavy lane-change churn, while Cloud Look-Ahead stays smooth.*

Full per-run CSV and summary JSON: [phase4_multilane/results/](phase4_multilane/results/).

## Adversarial fake-alert stress test

This test asks whether a few cars can slow traffic on purpose by lying to the cloud. 1 to 5 connected cars send a fake "stopped" speed (0 m/s) instead of their real speed. It uses the Phase 3 single-lane loop (100 cars, 2.0 km, 2 s cloud delay), Cloud Look-Ahead and Resilient Cloud at 5% and 10% self-driving cars, and **30 paired seeds (42–71)**, for 7,020 runs in total.

The undefended cloud averages the speed reports from cars 250–550 m ahead. The defense is a k-of-n consensus check: a report more than 3 m/s slower than the middle report in that window is flagged, and flagged reports are dropped unless at least k = 3 reports agree. A median of the reports is also tested.

### Verified results (30 paired seeds, mean ± 95% CI, τ_cloud = 2 s)

Cloud Look-Ahead at 5% self-driving cars. With cut-ins off, Resilient Cloud gives exactly the same numbers.

| Attack | Attacking cars | Undefended throughput (veh/hr) | Consensus defense throughput (veh/hr) | Undefended hard brakes / run | Consensus hard brakes / run |
| --- | --- | --- | --- | --- | --- |
| None | 0 | 1,866.2 ± 31.6 | 1,856.3 ± 34.6 | 0.0 | 0.0 |
| Fake slowdown alerts | 1 | 1,817.2 ± 23.0 | 1,866.6 ± 32.0 | 0.0 | 0.0 |
| Fake slowdown alerts | 3 | 1,646.4 ± 13.6 | 1,866.6 ± 31.2 | 0.0 | 0.0 |
| Fake slowdown alerts | 5 | 1,502.7 ± 10.1 | 1,876.9 ± 28.3 | 0.0 | 0.0 |
| Fake alerts + brake-checks | 1 | 1,162.9 ± 73.6 | 1,144.5 ± 60.5 | 106.2 ± 16.2 | 117.8 ± 15.0 |
| Fake alerts + brake-checks | 5 | 1,012.6 ± 22.7 | 1,004.6 ± 15.7 | 142.5 ± 16.4 | 164.3 ± 17.7 |

All-human traffic on the same loop moves 1,362.8 veh/hr with 460.0 hard brakes per run. No run had a collision; the smallest gap anywhere was 1.20 m.

**Paired comparisons (same seed, 30 pairs):**

| Comparison | Mean paired throughput difference (veh/hr) | 95% CI | CI excludes 0? |
| --- | --- | --- | --- |
| Undefended, 1 fake-alert car − no attack | −48.9 | [−61.0, −36.8] | Yes |
| Undefended, 5 fake-alert cars − no attack | −363.5 | [−387.6, −339.3] | Yes |
| Consensus defense, 1 fake-alert car − undefended, no attack | +0.5 | [−2.1, +3.1] | **No** |
| Consensus defense, 5 fake-alert cars − undefended, no attack | +10.8 | [+6.3, +15.3] | Yes |
| Brake-check, 1 attacker: consensus − undefended | −18.4 | [−39.3, +2.5] | **No** |

> **In plain English:** Yes, a few lying cars can slow traffic, but in this test they could not cause a jam by lying alone. With no defense, one car sending a fake "stopped" alert cut throughput by about 49 veh/hr (2.6%), and five such cars cut it by about 363 veh/hr (19.5%), with no hard brakes. Even then, traffic still moved better than with all-human drivers. The consensus check fixed the lying: with it on, throughput stayed at the no-attack level for 1 to 5 fake-alert cars. The catch is brake-checks. When the lying cars also braked for real, throughput fell to about 1,000–1,160 veh/hr, below all-human traffic, and hard brakes jumped above 100 per run. The consensus check did not help there, because a brake-check is a real slowdown, not just a false report.

Other checks: fake alerts sent in bursts (10 s on, 20 s off) did less damage than constant ones (undefended 1,792.5 veh/hr with 5 attackers). With cut-ins on, fake alerts did not lower throughput. A plain median worked about as well as consensus against fake alerts and gave slightly higher throughput. Full tables, including 10% self-driving cars and the k = 2 and k = 4 checks, are in [`phase3_adversarial/README.md`](phase3_adversarial/README.md).

![Adversarial stress test: throughput and hard brakes vs number of fake-alert cars](phase3_adversarial/figures/adversarial_attack_defense.png)

![Spacetime for seed 42: no attack, 3 fake-alert cars undefended, and 3 fake-alert cars with the consensus defense](phase3_adversarial/figures/adversarial_spacetime.png)

## Limitations and current status

**Real-world data (Phase 1)**

* **Sepulveda Pass sensors were offline (Nov–Dec 2026).** On the I-405 Sepulveda Pass stretch, 95.2% (northbound) to 100% (southbound) of sensor cells reported `0% observed` across all five sampled weekdays. Caltrans filled those cells with estimates instead of live measurements, so the detector could not see real shockwaves there. Real-data testing therefore used live District 12 (Orange County) I-405 sensors instead. Detecting real waves on the Sepulveda Pass itself still needs historical pre-outage PeMS archives, repaired District 7 loops, or probe-vehicle speed data.
* **No CHP crash logs yet.** Public PeMS feeds during Caltrans's site upgrade do not include CHP incident files. So when the detector flags a real-data slowdown, we cannot yet tell whether it was a phantom jam or was caused by a crash, a stalled car, or a lane closure.
* **Unit tests use synthetic data.** The 16 Phase 1 unit tests and `--synthetic-test` check the detector on generated test waves, not on live I-405 measurements.

**Simulator (Phases 2 & 3)**

* **Single-lane loop, not a full 5-lane freeway.** Phases 2 and 3 simulate a 1D periodic loop (a single lane that wraps around, so the vehicle count stays the same). There are no on-ramps, off-ramps, hills or grades, and no multi-lane lane-change physics. Phase 4 adds a 3-lane ring with natural MOBIL lane changes, but it is still a closed ring, not an open freeway. Energy use is approximated by mean positive acceleration (`max(0, v·a)`) rather than a full vehicle fuel model.
* **Cut-ins teleport a car.** A simulated 1D cut-in relocates (teleports) the human vehicle with the largest gap anywhere on the loop into the AV's gap, so the car count stays fixed at 100. The code does this to conserve vehicles and density without pulling a car out of an existing jam elsewhere. It is a tractable 1D shortcut, not real multi-lane merging, where a car changes lanes from an adjacent lane. Phase 4 replaces this shortcut with natural MOBIL lane changes from an adjacent lane.
* **Throughput on a closed loop is just average speed.** With a fixed 100 vehicles on a 2.0 km loop (density = 50 veh/km), `throughput (veh/hr)` is strictly proportional to mean speed (`50 × mean_speed_kmh`). Throughput gains such as the +37% for Cloud Look-Ahead with no cut-ins are properties of this idealized 1D closed loop, not predictions for the real I-405. Real-world field tests such as CIRCLES focused primarily on wave smoothing and fuel savings.
* **Perfect downstream data for the cloud controllers.** Cloud Look-Ahead and Resilient Cloud read the exact, noise-free speeds of traffic 250–550 m ahead directly from the simulator (delayed only by `τ_cloud`). There is no sensor noise, packet loss, or partial observability.
* **Instant fleet alert with no reset (Phase 3).** Once one self-driving car (AV) detects a cut-in, every other AV in the fleet gets the alert immediately and stays in the tighter-following mode for the rest of the run. Delays in sending the alert, and switching back to normal following after traffic calms down, are not modeled yet.
* **With cut-ins on, Resilient Cloud does not clearly beat all-human throughput (Phase 3).** At 5% AV, Resilient Cloud improves throughput over Cloud Look-Ahead (`1,243.8 → 1,394.0 veh/hr`) and cuts hard brakes (`150.9 → 77.9`), but vs. all-human traffic (`1,362.8 veh/hr`) the paired difference is +31.2 veh/hr with 95% CI [−34.2, +96.7]. At 10% AV it is +31.6 veh/hr with 95% CI [−51.2, +114.3]. Neither is distinguishable from zero with 30 seeds. Speed variation at 5% AV is also bumpier than naive Cloud Look-Ahead (`15.40` vs `12.52 km/h`), and cut-ins remain high (`51.8` vs `58.9`).
* **Ring-road demo uses a modified bilateral controller.** The demo's bilateral law adds a pull toward the known equilibrium speed (`k_eq = 0.2`), and all 30 cars are identical and noise-free. With pure Horn bilateral control (`k_eq = 0`), the settled speed spread after the switch is `0.19 km/h` instead of `0.01 km/h`, and the ring settles at `25.17 km/h` instead of `32.89 km/h`.
* **Statistics.** Phase 2 and Phase 3 use 30 paired seeds with two-sided 95% Student-t confidence intervals. These intervals describe run-to-run variation within this simulator only, not uncertainty about real traffic.
* **Multi-lane benchmark limits (Phase 4).** The Phase 4 road is still a periodic ring with 3 lanes, and the benchmark leaves the optional on-ramp off, so there are no merges from ramps, exits, grades, or lane drops. Autonomous cars never change lanes. Cloud controllers still read exact downstream speeds, delayed only by `τ_cloud`, with no sensor noise or missing data. The benchmark uses only 5 paired seeds, so its 95% CIs are wide, especially for Resilient Cloud. Traffic in this setup runs near free flow (about 69–72 km/h), so it does not test stop-and-go jams the way the congested 1D loop in Phases 2 and 3 did. Why Resilient Cloud's detector leads to heavy lane-change churn on some seeds has not been diagnosed yet.
* **Adversarial stress-test limits.** The fake-alert test runs on the single-lane closed loop. Attackers are spaced evenly around the loop, so usually only one or two fake reports fall in the same look-ahead window; attackers bunched together could outvote the k = 3 check, and that case was not tested. Attackers only report a fake speed of 0 m/s or brake-check on a fixed schedule. The consensus defense filters false reports but does not stop a car that brakes for real: with brake-checks, throughput fell below all-human traffic with or without the defense. Erratic driving aimed at bilateral control was not tested.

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

**Phase 3 benchmark** (~74 s on 8 cores, 960 runs over 30 paired seeds; reproduces the CSV, JSON, and PNGs under `phase3_resilient/`):

```bash
python phase3_resilient/run_benchmarks.py
python phase3_resilient/plots.py
```

**Adversarial stress test** (7,020 runs over 30 paired seeds; reproduces the CSV, JSON, and PNGs under `phase3_adversarial/`):

```bash
python phase3_adversarial/run_adversarial.py
python phase3_adversarial/plots.py
```

**Full Phase 2 benchmark** (~60 s on 8 CPU cores, 870 runs over 30 paired seeds; reproduces all CSVs and PNGs in `results/phase2_sim/`):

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
├── LICENSE                          # Apache 2.0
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
│   ├── corridor_audit.py            # multi-corridor definitions, live rule, E/W mapping
│   ├── analyze_multicorridor.py     # I-10, I-210, US-101 audit next to I-405
│   └── test_phase1.py               # 16 unit tests
├── phase2_sim/
│   ├── highway_env.py               # 100-car heterogeneous IDM corridor + cut-ins + safety shield
│   ├── controllers.py               # FollowerStopper, Bilateral, Cloud Look-Ahead
│   ├── run_phase2.py                # penetration, latency, and cut-in benchmarks + plots
│   └── test_phase2.py               # 17 unit & integration tests
├── results/
│   ├── phase1_i405/                 # versioned real PeMS CSVs & heatmaps
│   ├── phase1_multicorridor/        # I-10, I-210, US-101 and I-405 comparison CSVs & heatmaps
│   └── phase2_sim/                  # versioned Phase 2 CSV summaries & PNG plots
├── phase3_resilient/
│   ├── corridor.py                  # Phase 2 corridor with pluggable AV controllers
│   ├── controllers.py               # Resilient Cloud + Gap-Ceiling Cloud ablation
│   ├── run_benchmarks.py            # main matrix, threshold and latency sweeps
│   ├── plots.py                     # comparison and sensitivity figures
│   ├── results/                     # phase3_benchmarks.csv, phase3_summary.json
│   └── figures/                     # phase3_resilience_comparison.png, phase3_sensitivity_and_tradeoff.png
├── tests/
│   ├── test_phase3.py               # 41 Phase 3 tests
│   ├── test_multicorridor.py        # 10 multi-corridor audit tests (synthetic fixtures)
│   └── test_rigor.py                # 9 rigor checks (CIs, paired seeds, throughput identity, pure Horn demo)
├── phase3_adversarial/
│   ├── corridor.py                  # Phase 3 corridor with spoofed reports, brake-checks, and consensus filter
│   ├── run_adversarial.py           # spoof, brake-check, glitch, cut-in, and k-sweep benchmarks
│   ├── plots.py                     # attack/defense and spacetime figures
│   ├── results/                     # adversarial_benchmarks.csv, adversarial_summary.json
│   ├── figures/                     # adversarial_attack_defense.png, adversarial_spacetime.png
│   └── README.md                    # adversarial fake-alert stress test
├── web/
│   ├── index.html                   # interactive browser visualizer
│   ├── sim.js                       # 100-car loop, controllers, cut-ins, spoofing
│   ├── app.js                       # canvas animation, controls, and live metrics
│   └── style.css
└── bench_stats.py                   # 95% Student-t CI and paired-difference helpers
```

## How this was built

I used AI coding assistants during development to help write code, run experiments, and draft documentation. I drove the research questions, design choices, validation checks, and scientific review myself, including the decision to rerun the benchmarks with 30 paired seeds and 95% confidence intervals and to report where the results do not beat all-human traffic.

## References

1. Y. Sugiyama et al., "Traffic jams without bottlenecks—experimental evidence for the physical mechanism of the formation of a jam," *New Journal of Physics* 10, 033001, 2008. [iopscience.iop.org](https://iopscience.iop.org/article/10.1088/1367-2630/10/3/033001)
2. B. K. P. Horn and L. Wang, "Wave Equation of Suppressed Traffic Flow Instabilities," *IEEE Transactions on Intelligent Transportation Systems* 19(9), 2955–2964, 2018. [Author PDF](https://people.csail.mit.edu/bkph/papers/Bilateral_Control)
3. R. E. Stern et al., "Dissipation of stop-and-go waves via control of autonomous vehicles: Field experiments," *Transportation Research Part C: Emerging Technologies* 89, 205–221, 2018. [arXiv:1705.01693](https://arxiv.org/abs/1705.01693)

## License

Licensed under the Apache License, Version 2.0 (see [LICENSE](LICENSE)). Copyright 2026 Daksh Jain.
