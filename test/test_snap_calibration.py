"""The snap coupon protocol never changes material or print acceptance."""
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from verification.manufacturing.snap_calibration import OPS, analyze, reaction, template


class SnapCalibration(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)
        self.folder = self.base / "measurements"
        self.beam = dict(length_mm=30.55, thickness_mm=1.9, width_mm=7., young_mpa=1500.,
                         press_station_mm=24.65, elements=20)
        self.reference = self.base / "reference.json"
        self.reference.write_text(json.dumps(dict(
            beam=self.beam,
            estimated_peaks_n={k: dict.fromkeys(v, 1.) for k, v in OPS.items()})))
        template(self.reference, self.folder)

    def change(self, name, update):
        p = self.folder / (name + ".csv")
        with p.open(encoding="utf-8-sig", newline="") as f:
            rows = list(csv.DictReader(f))
        for index, row in enumerate(rows):
            update(index, row)
        with p.open("w", encoding="utf-8-sig", newline="") as f:
            w = csv.DictWriter(f, rows[0].keys())
            w.writeheader()
            w.writerows(rows)

    def test_without_measurements(self):
        report = analyze(self.folder)
        self.assertEqual(report["status"], "pending")
        self.assertEqual(report["summary"], {})
        self.assertEqual(report["fitted_count"], 0)
        self.assertAlmostEqual(report["nominal_single_gauge_n"][0], .2407, places=4)
        self.assertNotIn("print_ready", report)
        with self.assertRaises(FileExistsError):
            template(self.reference, self.folder)

    def synthetic(self):
        self.change("batch", lambda _, r: r.update(
            lot="test", gauge="simulated", operator="test", test_date="test", temperature_c=22.,
            speed_mm_min=1., dwell_s=0., matched_print_settings="yes"))
        self.change("specimens", lambda _, r: r.update(
            specimen_id=r["slot"], thickness_mm=1.9, width_mm=7., initial_mm=14.56,
            immediate_mm=14.5, after_60s_mm=14.55, damage="no", first_press="yes"))
        self.change("press", lambda i, r: r.update(
            actual_mm=r["target_mm"], force_n=reaction(self.beam, float(r["target_mm"])) *
            (1.2 if i % 7 < 3 else 1.1)))

    def test_peak_and_unload_are_never_used_in_fit(self):
        self.synthetic()
        out = analyze(self.folder)
        self.assertEqual(out["status"], "local_fit_only")
        self.assertAlmostEqual(out["summary"]["apparent_E_mpa"]["mean"], 1800.)
        self.assertGreater(out["samples"][0]["held_out"]["error_n"], .09)
        self.assertAlmostEqual(out["samples"][0]["residual_60s_mm"], .01)
        self.assertEqual(len(out["samples"][0]["unload"]), 3)
        self.change("batch", lambda _, r: r.update(matched_print_settings="no"))
        self.assertEqual(analyze(self.folder)["summary"], {})

    def test_reuse_and_damage(self):
        self.synthetic()
        self.change("specimens", lambda i, r: r.update(damage="yes") if i == 1 else None)
        self.assertEqual(analyze(self.folder)["fitted_count"], 2)
        self.assertFalse(analyze(self.folder)["summary"])
        self.change("specimens", lambda _, r: r.update(specimen_id="same"))
        with self.assertRaises(ValueError):
            analyze(self.folder)

    def test_unfinished_insertion_and_missing_values(self):
        self.synthetic()
        self.change("pairs", lambda i, r: r.update(
            pair_id="first", completed="no", peak_n=.8) if i == 0 else None)
        self.change("press", lambda i, r: r.update(force_n="") if i == 0 else None)
        out = analyze(self.folder)
        self.assertNotIn("measured_minus_reference_n", out["paired"][0])
        self.assertFalse(out["summary"])
        self.change("press", lambda i, r: r.update(force_n="NaN") if i == 0 else None)
        with self.assertRaises(ValueError):
            analyze(self.folder)

