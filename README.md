<div align="center">

# Phantom Jams on the 405

**Where stop-and-go waves start on I-405 through the Sepulveda Pass, and what would stop them.**

A research project by **Daksh Jain** · UCLA Computer Science & Engineering, Class of 2030

![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![NumPy](https://img.shields.io/badge/NumPy-simulation-013243?logo=numpy&logoColor=white)
![pandas](https://img.shields.io/badge/pandas-PeMS%20data-150458?logo=pandas&logoColor=white)
![matplotlib](https://img.shields.io/badge/matplotlib-time--space%20plots-11557C)
![pytest](https://img.shields.io/badge/pytest-13%20passing-0A9EDC?logo=pytest&logoColor=white)
![Data](https://img.shields.io/badge/Data-Caltrans%20PeMS%20District%207-F2A900)
![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)

[Overview](#overview) · [Roadmap](#roadmap) · [Architecture](#architecture) · [Ring-road demo](#ring-road-demo) · [Phase 1 pipeline](#phase-1-pems-wave-detection-pipeline) · [Quickstart](#quickstart) · [References](#references)

</div>

---

## Overview

A **phantom jam** is a stop-and-go wave with no crash, construction, or other bottleneck behind it. One driver brakes a little, the next brakes a bit harder, and the slowdown grows as it travels **backward** (upstream) through traffic. Sugiyama et al. (2008) showed this on a circular test track: 22 cars trying to hold a steady speed spontaneously formed a jam that moved backward around the ring.

This project asks two questions about the I-405 through the Sepulveda Pass:

1. **Where and when do backward-moving waves appear**, and which of them line up with a recorded incident versus look like candidate phantom jams?
2. **What would damp them out**, and how few equipped vehicles would it take, including when some drivers don't cooperate?

> **Status in one line:** the ring-road demo and the Phase 1 PeMS wave-detection pipeline are built and verified. There are **no incident-filtered real-data findings yet**, because the CHP incident logs needed to separate incident-linked waves from candidate phantom jams are still pending. Phases 2 and 3 are planned.

## Highlights

* **Phantom jams from a single nudge.** In the 30-car ring-road demo, one car starting 0.8 m/s slower is enough for human-style (IDM) drivers to fall into stop-and-go waves that move upstream at **-13.69 km/h**.
* **Bilateral control melts the jam.** Switching every car to Horn-style bilateral control at t = 240 s brings the speed spread from **16.66 km/h** down to **0.01 km/h**, and the spread drops below 1 km/h **33.25 s** after the switch.
* **Real detector-data pipeline.** The Phase 1 loader reads both classic PeMS Clearinghouse daily files and the live public District 7 5-minute snapshots plus `vds_config.xml`, covering **21 northbound and 23 southbound** mainline stations across the Sepulveda Pass (Abs PM 53.0–63.5).
* **Direction-aware wave detection.** Backward waves are reported as negative in both directions, and stationary bottlenecks and downstream-moving slowdowns are rejected.
* **Tested.** 13 unit tests pass, and the synthetic self-test recovers an injected **-16.0 km/h** wave as **-15.81 km/h** in both directions.

## Roadmap

| Phase | Folder | Goal | Status |
| --- | --- | --- | --- |
| Demo | [`demo/`](demo/) | 30-car ring road: a jam forms with human drivers and melts under bilateral control | ✅ Built & verified |
| Phase 1 | [`phase1_pems/`](phase1_pems/) | Find backward-moving waves in Caltrans PeMS data on I-405 Sepulveda Pass; separate incident-linked waves from candidate phantom jams | ✅ Pipeline built & tested · ⏳ real-data, incident-filtered results pending CHP logs |
| Phase 2 | [`phase2_sumo/`](phase2_sumo/) | SUMO microsimulation of the I-405 Sepulveda Pass with partial-penetration AVs and phone-app speed advisories | 🗓️ Planned |
| Phase 3 | [`phase3_adversarial/`](phase3_adversarial/) | Stress-test the fixes against adversarial / non-cooperative drivers | 🗓️ Planned |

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
        P3["Phase 3 · adversarial /<br/>non-cooperative drivers"]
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

> **No real-data results yet.** The pipeline is built and tested, but there are no incident-filtered real-data findings, because the CHP incident logs are still pending. Everything produced by the tests and by `--synthetic-test` is **SYNTHETIC test data** and is not a real I-405 measurement.

| File | What it does |
| --- | --- |
| [`phase1_pems/pems_loader.py`](phase1_pems/pems_loader.py) | Reads station metadata (`d07_text_meta_*.txt` or `vds_config.xml`), 5-minute station data (classic Clearinghouse daily files and live public snapshots), and CHP incident files. Builds the time × station speed/flow/occupancy grids and the incident mask. |
| [`phase1_pems/wave_detector.py`](phase1_pems/wave_detector.py) | Finds congested cells, groups them into slowdown components, fits each one's propagation speed, applies the northbound/southbound upstream convention, flags incident overlap, and draws the time-space heatmap. |
| [`phase1_pems/run_phase1.py`](phase1_pems/run_phase1.py) | Command-line runner for real files, plus `--synthetic-test`. |
| [`phase1_pems/test_phase1.py`](phase1_pems/test_phase1.py) | Unit tests (all on synthetic fixtures). |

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
| Unit tests (`python -m pytest phase1_pems/test_phase1.py -v`) | 13 passed |
| Synthetic self-test, northbound | Injected −16.0 km/h upstream wave recovered as −15.81 km/h · PASS |
| Synthetic self-test, southbound | Injected −16.0 km/h upstream wave recovered as −15.81 km/h · PASS |

Full details, file formats, and download notes: [`phase1_pems/README.md`](phase1_pems/README.md).

## Planned work

### Phase 2: SUMO microsimulation (planned)

- Build the Sepulveda Pass stretch of I-405 in SUMO and calibrate it with Phase 1 data.
- Compare normal human drivers (e.g. IDM), Horn-style bilateral control, CIRCLES-style look-ahead control, and humans following phone-app speed advice with partial compliance.
- Sweep the share of equipped cars (for example 0%, 2%, 5%, 10%, 20%, 30%).
- Measure wave amplitude, travel time, throughput, hard-braking events, and estimated fuel use.

See [`phase2_sumo/README.md`](phase2_sumo/README.md). No results yet.

### Phase 3: Adversarial / non-cooperative drivers (planned)

- Add one or a few cars that send false slowdown alerts (for the look-ahead and app setups) or behave erratically (for bilateral control).
- Ask whether one bad car can create a jam on purpose, how many honest equipped cars cancel it out, and which method is most robust.

See [`phase3_adversarial/README.md`](phase3_adversarial/README.md). No results yet.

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

**Phase 1 checks** (no downloads needed):

```bash
python phase1_pems/run_phase1.py --synthetic-test
python -m pytest phase1_pems/test_phase1.py -v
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
│   └── test_phase1.py               # 13 unit tests
├── phase2_sumo/
│   └── README.md                    # planned: SUMO I-405 microsimulation
└── phase3_adversarial/
    └── README.md                    # planned: adversarial driver stress tests
```

## References

1. Y. Sugiyama et al., "Traffic jams without bottlenecks—experimental evidence for the physical mechanism of the formation of a jam," *New Journal of Physics* 10, 033001, 2008. [iopscience.iop.org](https://iopscience.iop.org/article/10.1088/1367-2630/10/3/033001)
2. B. K. P. Horn and L. Wang, "Wave Equation of Suppressed Traffic Flow Instabilities," *IEEE Transactions on Intelligent Transportation Systems* 19(9), 2955–2964, 2018. [Author PDF](https://people.csail.mit.edu/bkph/papers/Bilateral_Control)
3. R. E. Stern et al., "Dissipation of stop-and-go waves via control of autonomous vehicles: Field experiments," *Transportation Research Part C: Emerging Technologies* 89, 205–221, 2018. [arXiv:1705.01693](https://arxiv.org/abs/1705.01693)

## License

Released under the [MIT License](LICENSE). Copyright (c) 2026 Daksh Jain.
