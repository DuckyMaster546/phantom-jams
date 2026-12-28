# Phase 5 — real trajectory data (Milestone 1: data loader)

This folder loads the public NGSIM US-101 vehicle trajectories so later
milestones can calibrate the human-driver model on real car-following.

## Data source and license

- Dataset: U.S. DOT / FHWA, "Next Generation Simulation (NGSIM) Vehicle
  Trajectories and Supporting Data", data.transportation.gov dataset
  `8ect-6jqj`.
- Filter: `location = 'us-101'` only (southbound US-101, Los Angeles,
  June 15, 2005, mainline lanes 1-5, three recording periods).
- License listed on the dataset page: Creative Commons
  Attribution-ShareAlike 3.0 Unported (CC BY-SA 3.0).
- Recommended citation from the dataset metadata: "U.S. Department of
  Transportation Federal Highway Administration. (2016). Next Generation
  Simulation (NGSIM) Vehicle Trajectories and Supporting Data. [Dataset].
  Provided by ITS DataHub through Data.transportation.gov."
  DOI: 10.21949/1504477.
- Raw trajectories are **not** committed. `data/` is git-ignored. Only the
  download script, checksums, a small summary JSON, and one figure are in git.

## Download

```bash
python phase5_trajectories/download_ngsim.py
python phase5_trajectories/download_ngsim.py --verify
```

The script writes `data/raw/ngsim_us101.csv` and checks its SHA-256 and row
count against `checksums.json`. A mismatch exits with status 1.

The export contains exact duplicate rows. The loader drops them and records
both counts in `results/ngsim_us101_summary.json`.

Vehicle IDs restart in each recording period, and the dataset metadata says
repeats are not the same vehicle. Trajectories are therefore keyed by
`(period, vehicle_id)`. The period is recovered from
`global_time - 100 * frame_id`, which is constant within a period.

## Loader, units, smoothing

```bash
python phase5_trajectories/loader.py
```

- Units: feet to metres (× 0.3048), ft/s to m/s, ft/s² to m/s², milliseconds
  to seconds.
- Smoothing: symmetric exponential moving average (sEMA) of Thiemann,
  Treiber and Kesting (2008), "Estimating Acceleration and Lane-Changing
  Dynamics from Next Generation Simulation Trajectory Data",
  Transportation Research Record 2088, doi:10.3141/2088-10
  (arXiv:0804.0108). Applied to longitudinal position `Local_Y`, with
  smoothing width T = 1.0 s.
- Boundary handling: Thiemann et al. shrink the window near trajectory ends,
  which leaves endpoints unsmoothed. This loader pads both ends by odd
  reflection so the window stays full and symmetric. Constant-speed motion is
  unchanged; constant acceleration is slightly bent within about 3 s of each
  end.
- Speed and acceleration are central differences of the smoothed position, so
  position, speed and acceleration stay consistent. The published `v_Acc`
  column is bounded and is not used as the raw acceleration.
- Leader-follower pairs: same mainline lane (1-5), same leader from the NGSIM
  `preceding` field, consecutive 0.1 s frames, no lane change, positive
  bumper-to-bumper gap, both vehicles passenger cars (`v_Class` = 2), at least
  150 frames. 150 frames at 10 Hz span 14.9 s from the first sample to the
  last.

Outputs:

- `results/ngsim_us101_summary.json`
- `figures/ngsim_smoothing_before_after.png`

## I-24 MOTION access

I-24 MOTION is the planned out-of-sample dataset. Its official documentation
(`I24-MOTION/I24M_documentation`) says the data are free to download from
https://i24motion.org and includes a data use agreement that applies "by
acquiring and using" the data. The official tutorial
(`I24-MOTION/data_tutorial`) says: "You will need to download the data file
from i24motion.org/data using your account credentials." The GitHub
organization page says to use the project website for data download.

From this environment, `https://i24motion.org/` and
`https://i24motion.org/data` returned an HTTP 200 page titled
"Request Rejected", so the download page itself could not be inspected.
No anonymous trajectory download was found on the I-24 MOTION GitHub
organization. No account was created and no agreement was accepted.

## Tests

```bash
python -m pytest -q tests/test_phase5_loader.py
```
