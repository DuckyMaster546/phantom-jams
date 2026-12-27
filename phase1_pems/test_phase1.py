"""
Unit tests for Phase 1 (PeMS loader + wave detector).

ALL test data here is SYNTHETIC: small files written in the PeMS layouts with
made-up numbers. Nothing in these tests is a real I-405 measurement.

Run from the repo root:
  python -m pytest phase1_pems/test_phase1.py -v
"""

import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pems_loader as pl  # noqa: E402
import wave_detector as wd  # noqa: E402


class TestMetadataParsing(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.paths = pl.make_synthetic_pems_files(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def test_metadata_columns_and_corridor_filter(self):
        meta = pl.load_metadata(self.paths["meta"])
        for col in ("ID", "Fwy", "Dir", "Type", "State_PM", "Abs_PM", "Name"):
            self.assertIn(col, meta.columns)
        nb = pl.select_corridor_stations(meta, "N")
        # Synthetic mainline stations every 0.5 mi from 52.0 to 64.5; window 53.0-63.5.
        self.assertTrue((nb["Fwy"] == 405).all())
        self.assertTrue((nb["Dir"] == "N").all())
        self.assertTrue((nb["Type"] == "ML").all())  # HOV station dropped
        self.assertGreaterEqual(nb["Abs_PM"].min(), 53.0)
        self.assertLessEqual(nb["Abs_PM"].max(), 63.5)
        self.assertEqual(len(nb), 22)
        self.assertTrue(nb["Abs_PM"].is_monotonic_increasing)
        sb = pl.select_corridor_stations(meta, "S")
        self.assertTrue((sb["Dir"] == "S").all())

    def test_state_pm_prefix_is_parsed(self):
        self.assertAlmostEqual(pl.parse_state_pm("R1.58"), 1.58)
        self.assertAlmostEqual(pl.parse_state_pm(".71"), 0.71)
        self.assertAlmostEqual(pl.parse_state_pm("33.0"), 33.0)

    def test_vds_config_xml_metadata(self):
        xml = Path(self.tmp.name) / "SYNTHETIC_vds_config.xml"
        xml.write_text(
            '<?xml version="1.0"?><pems><district id="7"><detector_stations>'
            '<vds id="1" name="SYNTHETIC A" type="ML" freeway_id="405" freeway_dir="N" lanes="5" cal_pm="29.5" abs_pm="53.272"/>'
            '<vds id="2" name="SYNTHETIC B" type="HV" freeway_id="405" freeway_dir="N" lanes="1" cal_pm="29.6" abs_pm="53.372"/>'
            '<vds id="3" name="SYNTHETIC C" type="ML" freeway_id="405" freeway_dir="S" lanes="4" cal_pm="33.0" abs_pm="56.772"/>'
            '</detector_stations></district></pems>',
            encoding="utf-8",
        )
        meta = pl.load_metadata(xml)
        nb = pl.select_corridor_stations(meta, "N")
        self.assertEqual(list(nb["ID"]), [1])
        self.assertAlmostEqual(nb["Abs_PM"].iloc[0], 53.272)
        self.assertAlmostEqual(nb["State_PM"].iloc[0], 29.5)


class TestStation5MinParsing(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.paths = pl.make_synthetic_pems_files(self.tmp.name)
        self.meta = pl.load_metadata(self.paths["meta"])

    def tearDown(self):
        self.tmp.cleanup()

    def test_classic_clearinghouse_file(self):
        self.assertEqual(pl.detect_station_file_format(self.paths["station"]), "clearinghouse")
        nb = pl.select_corridor_stations(self.meta, "N")
        data = pl.load_station_5min([self.paths["station"]], station_ids=nb["ID"])
        self.assertEqual(len(data), 22 * 288)
        self.assertEqual(data["timestamp"].min(), pd.Timestamp("2026-01-05 00:00"))
        self.assertAlmostEqual(data["avg_speed"].iloc[0], 65.0)
        self.assertAlmostEqual(data["speed_kmh"].iloc[0], 65.0 * 1.609344)

        grid = pl.build_speed_grid(data, nb, "N")
        self.assertEqual(grid.speed_mph.shape, (288, 22))
        self.assertTrue(np.allclose(grid.speed_kmh.to_numpy(), grid.speed_mph.to_numpy() * 1.609344))
        # Columns follow increasing postmile (south -> north).
        self.assertTrue(np.all(np.diff(grid.postmiles) > 0))
        self.assertEqual(grid.flow.shape, grid.speed_mph.shape)
        self.assertEqual(grid.occupancy.shape, grid.speed_mph.shape)

    def test_live_snapshot_files(self):
        # SYNTHETIC files in the live public snapshot layout: timestamp line, then 11 fields.
        folder = Path(self.tmp.name)
        nb = pl.select_corridor_stations(self.meta, "N")
        files = []
        for k, stamp in enumerate(["12/26/2026 17:05:00", "12/26/2026 17:10:00"]):
            f = folder / f"SYNTHETIC_5minagg_{k}.txt"
            lines = [stamp]
            for sid in nb["ID"]:
                lines.append(f"{sid},500,.12,{60 + k},300,5,{60 + k},,1,0,0")
            lines.append("715900,,,,,,,,0,0,0")  # station with no data
            f.write_text("\n".join(lines) + "\n", encoding="utf-8")
            files.append(f)
        self.assertEqual(pl.detect_station_file_format(files[0]), "live_snapshot")
        data = pl.load_station_files(files, self.meta, nb["ID"])
        self.assertEqual(len(data), 2 * len(nb))
        self.assertTrue((data["direction"] == "N").all())
        self.assertTrue((data["lane_type"] == "ML").all())
        grid = pl.build_speed_grid(data, nb, "N")
        self.assertEqual(grid.speed_mph.shape, (2, len(nb)))
        self.assertAlmostEqual(grid.speed_mph.iloc[0, 0], 60.0)
        self.assertAlmostEqual(grid.speed_mph.iloc[1, 0], 61.0)


class TestIncidentParsingAndMask(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.paths = pl.make_synthetic_pems_files(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def test_chp_parsing(self):
        inc = pl.load_chp_incidents([self.paths["incidents"]])
        self.assertEqual(len(inc), 2)
        first = inc[inc["incident_id"] == "1001"].iloc[0]
        self.assertEqual(first["timestamp"], pd.Timestamp("2026-01-05 08:10"))
        self.assertEqual(first["freeway"], 405)
        self.assertEqual(first["direction"], "N")
        self.assertAlmostEqual(first["abs_pm"], 54.77)
        self.assertEqual(first["duration_min"], 25)
        self.assertEqual(first["end_time"], pd.Timestamp("2026-01-05 08:35"))
        self.assertIn(",", first["description"])  # quoted comma kept in one field

        kept = pl.filter_incidents(inc, "N")
        self.assertEqual(list(kept["incident_id"]), ["1001"])  # I-10 incident dropped
        self.assertEqual(len(pl.filter_incidents(inc, "S")), 0)

    def test_mask_space_and_time_buffers(self):
        times = pd.date_range("2026-01-05 07:00", periods=36, freq="5min")  # 07:00-09:55
        pms = np.array([53.0, 54.0, 54.8, 55.5, 56.0, 57.0])
        inc = pd.DataFrame({
            "timestamp": [pd.Timestamp("2026-01-05 08:10")],
            "end_time": [pd.Timestamp("2026-01-05 08:35")],
            "abs_pm": [54.8],
        })
        mask = pl.build_incident_mask(times, pms, inc, space_buffer_mi=1.0, time_buffer_min=30.0)
        t = list(times)
        # Inside: 54.0 is 0.8 mi away, at 07:45 (within 30 min before 08:10).
        self.assertTrue(mask[t.index(pd.Timestamp("2026-01-05 07:45")), 1])
        # Outside in space: 53.0 is 1.8 mi away.
        self.assertFalse(mask[t.index(pd.Timestamp("2026-01-05 08:15")), 0])
        # Outside in time: 07:30 is 40 min before the incident.
        self.assertFalse(mask[t.index(pd.Timestamp("2026-01-05 07:30")), 2])
        # After: end 08:35 + 30 min = 09:05 included, 09:10 not.
        self.assertTrue(mask[t.index(pd.Timestamp("2026-01-05 09:05")), 2])
        self.assertFalse(mask[t.index(pd.Timestamp("2026-01-05 09:10")), 2])


class TestDirectionConvention(unittest.TestCase):
    def test_upstream_sign(self):
        # Northbound traffic flows toward increasing postmile: upstream slope is negative.
        self.assertEqual(wd.upstream_sign("N"), 1.0)
        # Southbound traffic flows toward decreasing postmile: upstream slope is positive,
        # so the sign flips to make upstream negative.
        self.assertEqual(wd.upstream_sign("S"), -1.0)

    def test_same_physical_wave_is_upstream_in_both_directions(self):
        cfg = wd.DetectorConfig()
        # NB: wave moves toward decreasing postmile at 16 km/h -> slope -16 -> upstream -16.
        self.assertEqual(wd.classify(1.0 * -16.0, -16.0, cfg), "upstream")
        # SB: wave moves toward increasing postmile at 16 km/h -> slope +16 -> upstream -16.
        self.assertEqual(wd.classify(-1.0 * 16.0, 16.0, cfg), "upstream")
        # Moving with traffic is downstream in both directions.
        self.assertEqual(wd.classify(1.0 * 30.0, 30.0, cfg), "downstream")
        self.assertEqual(wd.classify(-1.0 * -30.0, -30.0, cfg), "downstream")
        self.assertEqual(wd.classify(0.0, 0.0, cfg), "stationary")


class TestWaveDetector(unittest.TestCase):
    def _run(self, direction):
        speed, pm, inc = wd.make_synthetic_grid(direction)
        mask = pl.build_incident_mask(speed.index, pm, inc, 1.0, 30.0)
        waves, _ = wd.detect_waves(speed, pm, direction, mask)
        return waves

    def test_recovers_minus_16_upstream_wave_both_directions(self):
        for direction in ("N", "S"):
            waves = self._run(direction)
            cand = waves[waves["status"] == "candidate_phantom"]
            self.assertEqual(len(cand), 1, f"{direction}: {waves[['status', 'upstream_speed_kmh']]}")
            self.assertAlmostEqual(cand["upstream_speed_kmh"].iloc[0], -16.0, delta=1.0)
            slope = cand["slope_kmh_along_pm"].iloc[0]
            if direction == "N":
                self.assertLess(slope, 0)   # moves toward decreasing postmile
            else:
                self.assertGreater(slope, 0)  # moves toward increasing postmile

    def test_rejects_stationary_and_downstream(self):
        for direction in ("N", "S"):
            waves = self._run(direction)
            self.assertIn("stationary", set(waves["kind"]))
            self.assertIn("downstream", set(waves["kind"]))
            bad = waves[waves["kind"].isin(["stationary", "downstream"])]
            self.assertFalse(bad["status"].isin(["candidate_phantom", "incident_linked"]).any())

    def test_incident_mask_separates_incident_linked_from_candidate(self):
        for direction in ("N", "S"):
            waves = self._run(direction)
            linked = waves[waves["status"] == "incident_linked"]
            cand = waves[waves["status"] == "candidate_phantom"]
            self.assertEqual(len(linked), 1)
            self.assertEqual(len(cand), 1)
            self.assertTrue(linked["incident_linked"].all())
            self.assertFalse(cand["incident_linked"].any())
            # The incident-linked wave is the later one (starts 14:00).
            self.assertEqual(linked["start_time"].iloc[0], pd.Timestamp("2026-01-05 14:00"))

    def test_connected_components_diagonal(self):
        mask = np.array([[1, 0, 0], [0, 1, 0], [0, 0, 1]], dtype=bool)
        _, n8 = wd.label_components(mask, 8)
        _, n4 = wd.label_components(mask, 4)
        self.assertEqual(n8, 1)
        self.assertEqual(n4, 3)


class TestObservationHealthAndPlotting(unittest.TestCase):
    def test_observation_health_counts_imputed_cells(self):
        idx = pd.date_range("2026-12-02 00:00", periods=4, freq="5min")
        spd = pd.DataFrame({101: [100.0, 95.0, 90.0, 85.0], 102: [98.0, 98.0, 98.0, 98.0]}, index=idx)
        pct = pd.DataFrame({101: [100.0, 100.0, 100.0, 100.0], 102: [0.0, 0.0, 0.0, 0.0]}, index=idx)
        stations = pd.DataFrame({"ID": [101, 102], "Abs_PM": [55.0, 56.0], "Dir": ["N", "N"], "Type": ["ML", "ML"]})
        grid = pl.SpeedGrid(spd / pl.MPH_TO_KMH, spd, spd * 0, spd * 0, pct, stations, "N")
        health = pl.summarize_observation_health(grid, min_obs=50.0)
        self.assertEqual(health["n_stations"], 2)
        self.assertEqual(health["stations_any_obs"], 1)
        self.assertEqual(health["stations_live"], 1)
        self.assertEqual(health["cells_imputed"], 4)
        self.assertAlmostEqual(health["imputed_pct"], 50.0)
        self.assertAlmostEqual(health["mean_pct_observed"], 50.0)

    def test_filter_live_stations_drops_dead_columns(self):
        idx = pd.date_range("2026-12-02 00:00", periods=4, freq="5min")
        spd = pd.DataFrame({101: [100.0, 95.0, 90.0, 85.0], 102: [np.nan, np.nan, np.nan, np.nan]}, index=idx)
        pct = pd.DataFrame({101: [100.0, 100.0, 100.0, 100.0], 102: [0.0, 0.0, 0.0, 0.0]}, index=idx)
        stations = pd.DataFrame({"ID": [101, 102], "Abs_PM": [55.0, 56.0], "Dir": ["N", "N"], "Type": ["ML", "ML"]})
        grid = pl.SpeedGrid(spd / pl.MPH_TO_KMH, spd, spd * 0, spd * 0, pct, stations, "N")
        live = pl.filter_live_stations(grid, min_valid_fraction=0.8)
        self.assertEqual(list(live.speed_kmh.columns), [101])
        self.assertEqual(list(live.stations["ID"]), [101])

    def test_plot_time_space_no_legend_warning_when_empty(self):
        import warnings
        idx = pd.date_range("2026-12-02 00:00", periods=6, freq="5min")
        spd = pd.DataFrame({101: [100.0] * 6, 102: [100.0] * 6}, index=idx)
        empty_waves = pd.DataFrame(columns=["status", "start_time", "end_time", "fit_start_pm", "fit_end_pm", "upstream_speed_kmh"])
        with tempfile.TemporaryDirectory() as tmp:
            with warnings.catch_warnings(record=True) as caught:
                warnings.simplefilter("always")
                wd.plot_time_space(spd, np.array([55.0, 56.0]), "N", empty_waves, None, Path(tmp) / "empty.png", "Empty")
            legend_warns = [w for w in caught if "No artists with labels" in str(w.message)]
            self.assertEqual(legend_warns, [])


if __name__ == "__main__":
    unittest.main()
