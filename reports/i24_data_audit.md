# I-24 MOTION Data Audit — 2022-11-29 (Westbound, Milestone 1)

Source file: `63858a2cfb3ff533c12df166__post9.zip` (5.53 GiB zipped; 19,998,418,801 bytes uncompressed JSON inside).
Local window: Tuesday **Nov 29, 2022**, `05:59:59 CST` to `09:59:50 CST` (`America/Chicago`).
Machine-readable outputs: [`results/phase6_i24/audit_2022-11-29.json`](../results/phase6_i24/audit_2022-11-29.json) and [`results/phase6_i24/waves_2022-11-29.json`](../results/phase6_i24/waves_2022-11-29.json).

> **Note:** Counts below are **trajectory records**, not unique vehicles. Tracks are heavily fragmented in v1.x.

## 1. Record & Point Funnel

| Step | Count | Dropped / Note |
| --- | ---: | --- |
| Raw JSON records streamed | 830,415 | Streamed directly from zip via `ijson` (`yajl2_c`) |
| Eastbound dropped (`direction == 1`) | 247,806 | EB lane ranges undocumented in v1.x |
| Other directions dropped | 0 | — |
| Westbound tracks kept (`direction == -1`) | **582,609** | 0 empty, 0 length mismatches, 0 no-grid tracks |
| Duplicate `_id.$oid` / endpoint signatures | 0 / 0 | Within WB tracks |
| Raw 25 Hz WB points | 216,656,467 | 0 non-finite, 0 duplicate timestamps, 0 unsorted tracks |
| Gaps > 0.3 s / > 0.5 s / > 1.0 s inside tracks | **0 / 0 / 0** | v1.x splits tracks at outages instead of leaving gaps |
| Tracks split at 0.5 s gap limit | 0 | 582,609 segments total (1 segment per track) |
| Short segments left unsmoothed (≤ 30 samples) | 79,146 | 13.6% of WB tracks; 1,623,706 rows (1.88%); flagged `is_short_seg=True` |
| Resampled 10 Hz WB rows written to Parquet | **86,241,564** | 16 zstd chunks, 3,315.8 MB, outside repo |

Runtime: **281.6 s** (4 min 42 s), peak RSS **422.2 MB**.

## 2. Track Fragmentation & Length Distribution

| Metric | Min | p25 | Median | p75 | p95 | Max |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Duration (s) | 0.28 | 5.28 | **10.08** | 18.20 | 43.88 | 2,892.80 |
| Straight-line length (m) | 0.00 | 45.09 | **116.03** | 253.84 | 605.85 | 1,248.17 |

- **49.32%** (287,348 of 582,609) of WB tracks are **shorter than 10 s**.
- No single track spans the full ~4.2-mile corridor (longest is 1,248 m).
- The longest-duration track (2,892.8 s ≈ 48 min) indicates a stalled vehicle or tracker lock; zero displacement occurs on at least one short track (`min length = 0.0 m`).
- **Stuck / stalled tracks (`duration > 60 s` and displacement `< 20 m`):** out of `14,095` tracks lasting `> 60 s`, **`12`** moved `< 20 m` (both net displacement and total spatial span; longest: `track_id=385123`, `742.1 s`, `13.6 m`).

## 3. Vehicle Class Mix (WB)

| Class ID | Label | Tracks | Share (tracks) | 10 Hz Rows | Share (rows) |
| ---: | --- | ---: | ---: | ---: | ---: |
| 0 | sedan | 202,874 | 34.8% | 32,757,202 | 37.98% |
| 1 | midsize | 205,849 | 35.3% | 32,872,981 | 38.12% |
| 2 | **van** | 17,935 | 3.1% | 2,187,818 | 2.54% |
| 3 | pickup | 93,818 | 16.1% | 12,895,003 | 14.95% |
| 4 | semi | 55,179 | 9.5% | 4,917,797 | 5.70% |
| 5 | truck | 6,954 | 1.2% | 610,763 | 0.71% |

Reminder: unlike NGSIM (where class 2 = car), here **class 2 is van**. Passenger cars are classes 0 and 1 (70.2% of tracks, 76.10% of rows).

## 4. Lane Positions & Outliers

Half-open WB bounds (`lo <= y < hi` in ft): Lane 1 `[12, 24)`, Lane 2 `[24, 36)`, Lane 3 `[36, 48)`, Lane 4 `[48, 60)`.

| Lane | 10 Hz Rows | Share |
| --- | ---: | ---: |
| 1 (HOV, leftmost) | 25,446,464 | 29.51% |
| 2 | 20,807,022 | 24.13% |
| 3 | 17,172,916 | 19.91% |
| 4 (rightmost) | 19,921,249 | 23.10% |
| **Outside lanes 1–4 (`lane_id = 0`)** | **2,893,913** | **3.356%** |

Raw lateral `y_position` spans **−99.91 to +94.79 ft** across WB-labeled tracks, confirming known v1.0 lateral-position noise.

## 5. Impossible Kinematics (Flagged, Not Dropped)

| Check | Raw (from unsmoothed 10 Hz) | Smoothed (`T = 1.0 s`) |
| --- | ---: | ---: |
| `v < −2.0 m/s` (backward) | 0 | 0 |
| `v > 55.0 m/s` (> 123 mph) | 10,846 (0.013%) | 10,858 (0.013%) |
| `\|a\| > 10.0 m/s²` | 0 | 0 |
| `\|a\| > 6.0 m/s²` | — | 0 |

Valid finite points: 86,241,490. **Tracks appear pre-smoothed upstream:** zero rows exceed `|a_raw| > 10 m/s²` or `|a_smooth| > 6 m/s²` across all 86.24M 10 Hz rows (unlike raw NGSIM US-101, which has large raw second-difference spikes).

## 6. Same-Lane Physical Overlap Audit (1 Hz Sample)

Because `x_position` marks the **rear bumper (back)** of each vehicle, two tracks at the same `(frame_id, lane_id)` sorted by `travel_m` overlap physically when back-to-back distance is less than the **rear** vehicle's length: `travel_m[ahead] - travel_m[behind] < length_m[behind]`.

Checked at `sample_stride_frames = 10` (1 Hz) across lanes 1–4 (8,373,803 observations, 57,563 lane-frames, 8,316,240 adjacent same-lane pairs):

- **Bumper-to-bumper overlaps** (`dx < length_m[behind]`): **153,626 pairs (1.847%)**. (The initial symmetric half-sum formula gave 180,121 / 2.166%, kept in `overlap_audit_previous_buggy_half_sum` in the JSON.)
- **Center/back-to-back distance < 3 m**: **100,693 pairs (1.211%)**.
- **Lane-frames with ≥ 1 overlap somewhere on the corridor**: **48,882 / 57,563 (84.92%)**.
- **Unique tracks involved in ≥ 1 overlap**: **142,137** (**24.4%** of all 582,609 WB tracks).

This is a key constraint for Milestone 3: nearly one quarter of WB tracks overlap another track in the same lane at least once.

## 7. Spatial Coverage, Pole 25 Gap & Missing Cells by Nearby Speed

Road position coverage was measured using **uninterpolated** Edie speed grids (`5 s × 20 m`), keeping unobserved cells as `NaN`:

- **Stretch 0 (upstream of Pole 25):** Miles **61.248–62.826** (`2,540 m`, mean coverage **83.3%**, min **19.6%**).
- **Pole 25 camera gap:** Miles **61.210–61.248** (~60 m gap where all cameras on Pole 25 were offline; coverage falls below the 15% threshold).
- **Stretch 1 (downstream of Pole 25):** Miles **58.650–61.210** (`4,120 m`, mean coverage **86.9%**, min **22.5%**).

Overall observed cell shares: `1 s × 10 m` **41.2%**, `5 s × 20 m` **81.5%**, `5 s × 50 m` **88.1%**. See [`results/phase6_i24/coverage_2022-11-29.png`](../results/phase6_i24/coverage_2022-11-29.png) and [`results/phase6_i24/timespace_2022-11-29.png`](../results/phase6_i24/timespace_2022-11-29.png).

Missing-cell rate by nearby observed speed (inside well-covered stretches only):

| Nearby speed band (km/h) | `1 s × 10 m` missing (by parent `5 s × 20 m` speed) | `5 s × 20 m` missing (by 4-neighbor observed speed) |
| --- | ---: | ---: |
| 0–20 (jam) | 39.43% | 14.77% |
| 20–40 | 46.23% | 10.62% |
| 40–65 | 48.98% | 8.66% |
| 65–90 | 52.01% | 9.57% |
| ≥ 90 (free flow) | 56.75% | 15.26% |

`1 s × 10 m` missingness rises with speed (sparser headways in free flow), while `5 s × 20 m` missingness is U-shaped (highest in both free flow and `< 20 km/h` jams).

## 8. Gap-Threshold Note (Decision 6.5.1)

The loader splits tracks where consecutive timestamps differ by more than `0.5 s`. On this real day, **0** internal gaps exceeded `0.3 s`, `0.5 s`, or `1.0 s`, so all three thresholds yield identical splits (0 tracks split).
