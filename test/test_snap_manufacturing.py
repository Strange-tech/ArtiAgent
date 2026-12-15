"""A frozen snap profile must survive the A1 CLI. Other jobs retain stock settings."""

import json
from pathlib import Path
import tempfile
import unittest
import zipfile

from verification.manufacturing.bambu_profile import (
    BED, FILAMENT, PROCESS, snap_settings, validate_snap_a1,
)
from verification.manufacturing.printing import inspect_slice


class SnapManufacturingTests(unittest.TestCase):
    def setUp(self):
        self.request = dict(
            manufacturing=dict(process="FDM", printer="Bambu Lab A1", material="Bambu PLA Basic",
                               nozzle_diameter_mm=.4, layer_height_mm=.2, nozzle_temperature_c=220,
                               bed_temperature_c=55, wall_loops=4, joint_infill_ratio=1, annealed=False),
            material_reference=dict(density_kg_m3=1240),
        )
        self.effective = dict(
            printer_model="Bambu Lab A1", nozzle_diameter=["0.4"], print_settings_id=PROCESS,
            filament_settings_id=[FILAMENT], layer_height="0.2", curr_bed_type=BED,
            nozzle_temperature=["220"], nozzle_temperature_initial_layer=["220"],
            textured_plate_temp=["55"], textured_plate_temp_initial_layer=["55"],
            sparse_infill_density="100%", sparse_infill_pattern="zig-zag", wall_loops="4",
            initial_layer_print_height="0.2", filament_density=["1.24"],
        )

    def test_derived_fields_and_rejected_fallbacks(self):
        settings = snap_settings(self.request)
        self.assertEqual(settings["process"]["wall_loops"], "4")
        self.assertEqual(settings["process"]["sparse_infill_density"], "100%")
        self.assertEqual(settings["filament"]["filament_density"], ["1.24"])
        validate_snap_a1(self.effective, self.request)
        for key, value in dict(wall_loops="2", sparse_infill_density="15%", sparse_infill_pattern="grid",
                               textured_plate_temp=["65"], nozzle_temperature_initial_layer=["215"],
                               filament_density=["1.26"]).items():
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, key):
                validate_snap_a1({**self.effective, key: value}, self.request)

    def test_no_arbitrary_settings_and_invalid_ratios(self):
        job = self.request["manufacturing"]
        job["machine_start_gcode"] = "ignored"
        self.assertNotIn("machine_start_gcode", str(snap_settings(self.request)))
        for ratio in (True, 0, 1.01, "100%"):
            job["joint_infill_ratio"] = ratio
            with self.assertRaisesRegex(ValueError, "joint_infill_ratio"):
                snap_settings(self.request)

    def test_check_output_commands_only_for_snap_jobs(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "snap.sliced.3mf"

            def plate(temp):
                with zipfile.ZipFile(path, "w") as f:
                    f.writestr("Metadata/project_settings.config", json.dumps(self.effective))
                    f.writestr("Metadata/plate_1.gcode", (
                        "M104 S140\nM140 S55\nM104 S220\n; FEATURE: Inner wall\nG1 X5 Y5 E1\n"
                        f"M190 S{temp}\n; FEATURE: Outer wall\nG1 X1 Y1 E1\nM104 S0\nM140 S0\n"
                    ))

            plate(55)
            report = inspect_slice(path, snap_profile=self.request)
            self.assertEqual(report["snap_settings"]["infill_scope"], "whole_plate")
            self.assertEqual(report["profile"]["wall_loops"], "4")
            plate(65)
            with self.assertRaisesRegex(ValueError, "wall temperatures"):
                inspect_slice(path, snap_profile=self.request)
            self.assertNotIn("snap_settings", inspect_slice(path))
