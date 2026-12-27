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
