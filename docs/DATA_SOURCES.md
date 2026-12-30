# Data Sources and Terms of Use

Raw trajectory and sensor data are **never committed** to this repository. Every dataset lives outside git (or inside the git-ignored `data/` directory) and tests use synthetic trajectories generated in code.

## I-24 MOTION (Phase 6)

- **Source:** Vanderbilt University / Tennessee DOT I-24 MOTION portal, <https://i24motion.org>
- **Documentation & official tools:**
  - Format documentation and data use agreement: <https://github.com/I24-MOTION/I24M_documentation>
  - Official virtual-trajectory / speed-field toolkit (BSD 3-Clause): <https://github.com/I24-MOTION/VT_tools>
- **Format:** v1.x JSON array inside per-day zip archives (streamed directly via `zipfile` + `ijson`; never extracted to disk).
- **Access & terms:** Requires individual account registration and acceptance of the I-24 MOTION data use agreement. Academic and commercial use are permitted under the agreement. Do not attempt to identify individuals. Always cite the dataset paper below.
- **Required citation:**
  > Gloudemans, D., Wang, Y., Ji, J., Zachar, G., Barbour, W., Hall, E., Cebelak, M., Smith, L. and Work, D.B., 2023. I-24 MOTION: An instrument for freeway traffic science. *Transportation Research Part C: Emerging Technologies*, 155, p.104311.
- **Milestone 1 scope:** Westbound only (`direction == -1`), Tuesday Nov 29, 2022, 06:00–10:00 `America/Chicago` (`63858a2cfb3ff533c12df166__post9.zip`). Eastbound lane boundaries are not documented in v1.x. All cameras on pole 25 were offline during this release.
- **CIRCLES field experiment note:** The CIRCLES 100-CAV open-road experiment on I-24 ran **November 14–18, 2022** ([Vanderbilt news](https://news.vanderbilt.edu/)), *before* the released Nov 21–Dec 2, 2022 window. These 10 released days do **not** contain the CIRCLES field test.
- **Cache location:** Local Parquet caches are written strictly to `$I24_DATA_DIR` outside the repository.

## NGSIM US-101 (Phase 5)

- **Source:** U.S. DOT / FHWA, "Next Generation Simulation (NGSIM) Vehicle Trajectories and Supporting Data", data.transportation.gov dataset `8ect-6jqj` (`location = 'us-101'`).
- **License:** Creative Commons Attribution-ShareAlike 3.0 Unported (CC BY-SA 3.0).
- **Citation:** U.S. Department of Transportation Federal Highway Administration (2016). DOI: `10.21949/1504477`.
- **Details:** See [`phase5_trajectories/README.md`](../phase5_trajectories/README.md).

## Caltrans PeMS (Phase 1)

- **Source:** Caltrans Performance Measurement System (PeMS) 5-minute loop-detector aggregates.
- **Details:** See [`phase1_pems/README.md`](../phase1_pems/README.md).

## Future Reference Dataset (Context Only, Not Used in Milestone 1)

- **WaveX (Zenodo):** `https://zenodo.org/records/17122740` (speed grids and radar data from May 17–July 17, 2024; referenced for comparison with Ji et al., arXiv `2603.21476`, in later milestones).
