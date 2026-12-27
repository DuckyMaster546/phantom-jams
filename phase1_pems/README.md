# Phase 1: Find the jams

Goal: find stop-and-go waves on I-405 through the Sepulveda Pass in Caltrans PeMS
loop-detector data, measure how fast they move, and separate waves that line up
with a recorded CHP incident from **candidate phantom jams** (backward-moving
waves with no recorded incident).

> **No real-data results yet.** Everything produced by the tests and by
> `--synthetic-test` is **SYNTHETIC test data**, labelled as such, and is not a
> real I-405 measurement. Real results come only after running the pipeline on
> downloaded PeMS files.

## Files

| File | What it does |
| --- | --- |
| `pems_loader.py` | Reads PeMS station metadata (`d07_text_meta_*.txt` or `vds_config.xml`), 5-minute station data (classic Clearinghouse files and the live public snapshots), and CHP incident files. Builds the (time x station) speed/flow/occupancy grids and the incident mask. |
| `wave_detector.py` | Finds congested cells, groups them into slowdown components, fits each one's propagation speed, applies the northbound/southbound upstream convention, flags incident overlap, and draws the time-space heatmap. |
| `run_phase1.py` | Command-line runner for real files, plus `--synthetic-test`. |
| `test_phase1.py` | Unit tests (all on synthetic fixtures). |

## Setup

```bash
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

Check the install right away, before downloading anything:

```bash
python phase1_pems/run_phase1.py --synthetic-test
python -m pytest phase1_pems/test_phase1.py -v
```

The self-test writes SYNTHETIC outputs to `phase1_pems/outputs/synthetic_nb/` and
`phase1_pems/outputs/synthetic_sb/` (git-ignored). It passes when the injected
-16 km/h upstream wave is recovered in both directions, the stationary bottleneck
and the downstream slowdown are rejected, and the wave with a synthetic incident
on it is marked incident-linked.

## Getting the data

### What pems.dot.ca.gov offers right now (checked 2026-12-26)

The PeMS site says it "is being upgraded". During the upgrade the homepage has
**no login** and links directly to:

- **District 7 5-minute aggregates**: <https://pems.dot.ca.gov/feeds/D7/Data/5min/>
  (`5minagg_latest.txt` and timestamped `5minagg_YYYYMMDDHHMMSS.txt`). Each file is
  **one 5-minute interval** for the whole district, and the folder only keeps the
  most recent few hours. Good for checking the format, not for months of history.
- **Station configuration**: <https://pems.dot.ca.gov/feeds/vds_config.xml>. One
  `<vds>` element per station with `id`, `name`, `type`, `freeway_id`,
  `freeway_dir`, `lanes`, `cal_pm` (state postmile), `abs_pm` (absolute postmile),
  latitude and longitude. The loader accepts this instead of the metadata TXT.
- **Clearinghouse-style daily files**: <https://pems.dot.ca.gov/feeds/clhouse/d07/>
  had `d07_text_station_5min_YYYY_MM_DD.txt.gz` for November and December 2026
  (one full day per file, classic format). No metadata or CHP incident folders
  were listed there.

For several months of history, and for CHP incidents, the classic route is still
a free PeMS account: Caltrans says registration is free and accounts are usually
approved within one to two business days (PeMS support: PeMS.Support@dot.ca.gov).
If the Clearinghouse is unavailable during the upgrade, ask PeMS support how to
get historical Station 5-Minute, Station Metadata and CHP Incidents files.

### Classic Clearinghouse downloads (with an account)

In the Data Clearinghouse choose **District 7** and download:

| Dataset | File name pattern | Format |
| --- | --- | --- |
| Station 5-Minute | `d07_text_station_5min_YYYY_MM_DD.txt.gz` | comma-separated, **no header**, one day per file |
| Station Metadata | `d07_text_meta_YYYY_MM.txt` (or `_DD`) | tab-separated, **header row** |
| CHP Incidents | `all_text_chp_incidents_day_*` or `..._month_*` (`.txt` / `.txt.gz`) | comma-separated, no header |

Keep raw downloads under `data/`, which is git-ignored.

## File formats the loader expects

**Station 5-Minute (classic).** First 12 columns, in order:
`timestamp, station, district, freeway, direction, lane_type, station_length,
samples, pct_observed, total_flow, avg_occupancy, avg_speed`, then 5 columns per
lane. Timestamp is `MM/DD/YYYY HH:MM:SS`. Speed is mph, occupancy is a fraction
0-1, flow is vehicles per 5 minutes. Verified on the real file
`d07_text_station_5min_2026_12_15.txt.gz` (52 columns per row, no header).

**Live snapshot (`5minagg_*.txt`).** Line 1 is the interval timestamp alone.
Each following line has 11 fields: `station, flow, occupancy, speed, ...`.
Fields 5-9 are performance measures the loader does not use; fields 10 and 11
look like samples and % observed. There is no freeway/direction/lane type, so
these files are joined with the metadata. The loader detects this format from
the first line.

**Station Metadata.** Header:
`ID, Fwy, Dir, District, County, City, State_PM, Abs_PM, Latitude, Longitude,
Length, Type, Lanes, Name, User_ID_1, User_ID_2, User_ID_3, User_ID_4`.
`State_PM` can carry a prefix letter (for example `R1.58`), which is stripped.

**CHP Incidents.** 20 columns, positions (0-based): 0 incident id, 3 timestamp,
4 description, 11 district, 14 freeway, 15 direction, 16 state postmile,
17 absolute postmile, 18 severity, 19 duration (minutes).

### Double-check on your first download

- Open your metadata file and confirm the header names above.
- Open a CHP file and confirm the column positions above (especially freeway,
  direction, absolute postmile and duration), and how direction is written
  (`N`/`S` is assumed; only the first letter is used).
- In the December 2026 District 7 daily file, most I-405 corridor rows had
  `samples = 0` and `pct_observed = 0` while still reporting speeds. The pipeline
  therefore keeps all rows by default. Look at these columns in your files before
  using `--min-pct-observed`.
- Confirm the corridor postmiles below against the station `Name` column.

## I-405 Sepulveda Pass postmile range

I-405 postmiles restart at the Orange/LA county line, so in LA County the
**state postmile** is about 23.77 mi smaller than the **absolute postmile**.
The loader filters on absolute postmile by default.

Landmark positions, from Caltrans State Highway Network postmile points matched
to the road crossings, and from station names in `vds_config.xml`:

| Landmark | State PM | Abs PM |
| --- | --- | --- |
| I-10 interchange | 29.5 | 53.27 |
| Wilshire Blvd | 31.6 | 55.34-55.43 |
| Sunset Blvd | 33.0 | 56.67-56.81 |
| Getty Center Dr | 34.2 | 57.96-58.50 |
| Skirball / Mulholland | 36.6-37.0 | 60.32-60.70 |
| US-101 interchange | 39.4 | 63.17 ("NORTH OF 101" station at 63.27) |

Default corridor: **Abs_PM 53.0 to 63.5** (just south of I-10 to just north of
US-101), mainline (`ML`) stations only, one direction at a time. In
`vds_config.xml` from 2026-12-26 that window holds 21 northbound and 23
southbound mainline stations. Change it with `--pm-min`, `--pm-max` and
`--pm-column State_PM`.

## Run on real files

```bash
# Classic daily files, northbound
python phase1_pems/run_phase1.py \
    --meta data/vds_config.xml \
    --station "data/station_5min/d07_text_station_5min_*.txt.gz" \
    --incidents "data/chp/all_text_chp_incidents_month_*.txt.gz" \
    --dir N --out phase1_pems/outputs/nb

# Southbound
python phase1_pems/run_phase1.py --meta data/vds_config.xml \
    --station "data/station_5min/*.txt.gz" --incidents "data/chp/*.txt.gz" \
    --dir S --out phase1_pems/outputs/sb

# Live snapshots (each file is one 5-minute interval)
python phase1_pems/run_phase1.py --meta data/vds_config.xml \
    --station "data/live/5minagg_*.txt" --dir N --out phase1_pems/outputs/live_nb
```

`--incidents` is optional. Without it the run warns that upstream waves were not
checked against incidents.

Useful options: `--threshold-kmh` (default 45), `--upstream-min` / `--upstream-max`
(default -25 and -10), `--incident-space-mi` (default 1.0),
`--incident-time-min` (default 30), `--min-pct-observed`.

Outputs in `--out`: `stations.csv`, `speed_kmh.csv`, `waves.csv`,
`incidents.csv` (if given), `time_space_speed.png`, `summary.txt`.

## How the detection works

1. **Congested cells**: speed below 45 km/h.
2. **Components**: congested cells that touch (including diagonally) form one
   slowdown.
3. **Propagation speed**: median postmile at each time step, then a straight
   line fit of postmile versus time. Slope in mph x 1.609344 = km/h along
   increasing postmile.
4. **Upstream convention**:
   - Northbound traffic drives toward **increasing** postmile, so upstream
     (backward) means postmile **decreases**: slope < 0.
   - Southbound traffic drives toward **decreasing** postmile, so upstream means
     postmile **increases**: slope > 0.
   - `upstream_speed = slope` for NB and `-slope` for SB, so backward waves are
     negative in both directions. Upstream band: -25 to -10 km/h.
   - Slope near 0 = stationary bottleneck; moving with traffic = downstream.
5. **Incidents**: a cell is masked if it is within ±1.0 mi and within
   [start - 30 min, end + 30 min] of a CHP incident on the same direction.
   An upstream wave touching the mask is `incident_linked`; otherwise it is a
   `candidate_phantom`. CHP logs do not list every lane closure, so candidates
   still need a visual check on the heatmap.

## Not done yet in Phase 1

- Early-warning model for waves starting to form.
- Validation on I-24 MOTION trajectory data.
- Lane-closure records (PeMS lane closures) in addition to CHP incidents.
