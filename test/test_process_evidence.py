import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from generation.assessment import function_targets
from generation.session import check_plan
from verification.manufacturing.calibration import template, thresholds
from verification.manufacturing.coupons import build
from verification.manufacturing.route import route_evidence
from verification.refinement.priority import advice, score


class ProcessEvidence(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        root = Path(folder.name)
        self.source = dict(joints=[dict(type="revolute", name="lid")])
        self.profile = dict(
            printer_model="Bambu Lab A1",
            nozzle_diameter=["0.4"],
            layer_height="0.2",
            filament_settings_id=["Bambu PLA Basic @BBL A1"],
            print_settings_id="0.20mm Standard @BBL A1",
        )
        self.plan = dict(
            parts=dict(body="base", top="lid"),
            assembly=[dict(part="body", print_with=["top"])],
            process=dict(material="Bambu PLA Basic", nozzle_mm=0.4),
        )
        for name in self.plan["parts"]:
            (root / (name + ".stl")).write_bytes(name.encode())
        self.gap = dict(
            stage="co_print_gap",
            part="body",
            parts=["body", "top"],
            status="unknown",
            required_mm=None,
            overlap_mm3=0,
            surface_gap_mm=0.29,
        )
        checks = [
            dict(stage=s, status="pass")
            for s in (
                "geometry",
                "print_export",
                "plate_layout",
                "assembly",
                "build_volume",
                "interface",
            )
        ]
        self.slice = dict(
            stage="slice", status="pass", profile=self.profile, toolpath_sha256="c" * 64
        )
        self.report = dict(
            checks=checks
            + [
                self.gap,
                self.slice,
                dict(
                    stage="motion_range",
                    joint="lid",
                    mode="continuous",
                    status="pass",
                    coverage="pass",
                ),
            ],
            directory=str(root),
            renders=[{}, {}],
            physical_simulation=dict(status="simulated", summary=dict(lid="traversed")),
        )
        self.trial = template(self.profile)

    def check(self):
        self.report["fabrication_route"] = route_evidence(self.report, self.plan, self.source)
        return function_targets(self.report, self.source, {})

    def observations(self):
        for row in self.trial["rows"]:
            value = row["gap_mm"] >= (0.25 if row["kind"] == "radial_xy" else 0.30)
            row.update(specimen_id="test-only", first_release=value, full_travel=value)
        self.plan["co_print_calibration"] = self.trial

    def test_positive_nominal_and_actual_slice_defer_only_the_specimen(self):
        target = self.check()
        self.assertTrue(target["eligible_for_pass"])
        self.assertIn("first_release", target["physical_validation"]["pending"])
        self.assertIn("process_gap", target["physical_validation"]["pending"])
        self.assertFalse(target["physical_validation"]["print_ready"])
        self.assertEqual(self.report["fabrication_route"]["status"], "unknown")
        self.assertIn("measure_coupons_keep_design", [t["action"] for t in advice(self.report)])
        self.assertEqual(score(self.report)[-1], 0)
        self.report["physical_simulation"]["summary"]["lid"] = "partial"
        self.assertEqual(self.check()["physics_blockers"], ["lid/drive"])

    def test_host_threshold_or_blocking_measurement_survives(self):
        self.plan.update(print_in_place_gap_mm=0.4)
        self.gap.update(required_mm=0.4, status="fail")
        self.assertFalse(self.check()["eligible_for_pass"])
        self.observations()
        self.assertFalse(self.check()["eligible_for_pass"])

    def test_invalid_missing_and_incomplete_units_cannot_be_deferred(self):
        for edit in (
            dict(surface_gap_mm=0),
            dict(surface_gap_mm=float("nan")),
            dict(parts=["body", "wrong"]),
            dict(overlap_mm3=1),
            dict(surface_gap_mm=None),
        ):
            with self.subTest(edit=edit), patch.dict(self.gap, edit):
                self.assertFalse(self.check()["eligible_for_pass"])
        self.plan["assembly"][0]["print_with"].append("third")
        self.plan["parts"]["third"] = "lid"
        (Path(self.report["directory"]) / "third.stl").touch()
        self.assertFalse(self.check()["eligible_for_pass"])

    def test_slice_requires_matching_profile_and_gcode(self):
        for edit in (
            dict(profile={}),
            dict(toolpath_sha256=None),
            dict(status="fail"),
            dict(profile=dict(self.profile, nozzle_diameter=["0.6"])),
        ):
            with patch.dict(self.slice, edit):
                self.assertFalse(self.check()["eligible_for_pass"])

    def test_observed_release_failure_blocks(self):
        self.check()
        fixture = Path(self.report["directory"]) / "observations.json"
        fixture.write_text(
            json.dumps(
                {
                    self.report["fabrication_route"]["trial_key"]: dict(
                        specimen_id="test", first_release=False
                    )
                }
            )
        )
        with patch.dict("os.environ", {"ARTIAGENT_PRINT_TRIALS_JSON": str(fixture)}):
            self.assertIn("first_release", self.check()["physics_blockers"])

    def test_derived_limit_replicates_gaps_and_missing(self):
        self.assertEqual(set(thresholds(self.trial, self.profile).values()), {None})
        self.observations()
        self.assertEqual(thresholds(self.trial, self.profile), dict(radial_xy=0.25, bridge_z=0.30))
        self.assertFalse(self.check()["eligible_for_pass"])
        self.gap["surface_gap_mm"] = 0.34
        self.assertTrue(self.check()["eligible_for_pass"])
        self.assertEqual(self.report["fabrication_route"]["gates"]["co_print_gap"], "pass")
        self.trial["rows"].append(dict(self.trial["rows"][-3], specimen_id="B", full_travel=False))
        self.assertEqual(thresholds(self.trial, self.profile)["bridge_z"], 0.45)
        self.assertFalse(self.check()["eligible_for_pass"])
        self.trial["rows"].append(dict(self.trial["rows"][-1]))
        with self.assertRaises(ValueError):
            thresholds(self.trial, self.profile)

    def test_only_host_can_supply_calibration_or_torque(self):
        for k in ("co_print_calibration", "joint_evidence", "print_in_place_gap_mm"):
            with self.assertRaises(ValueError):
                check_plan({k: {}}, {})
        self.observations()
        with self.assertRaises(ValueError):
            thresholds(self.trial, dict(self.profile, layer_height="0.1"))
        self.trial["rows"][0]["first_release"] = 1
        with self.assertRaises(ValueError):
            thresholds(self.trial, self.profile)

    def test_no_release_at_any_gap_is_not_missing_calibration(self):
        self.plan["co_print_calibration"] = self.trial
        self.assertTrue(self.check()["eligible_for_pass"])
        for row in self.trial["rows"]:
            row.update(specimen_id="test-only", first_release=False, full_travel=False)
        targets = self.check()
        self.assertFalse(targets["eligible_for_pass"])
        self.assertIn("co_print_gap", targets["geometry_blockers"])
        self.assertEqual(targets["process_action"], "review_coupon_risk")
        self.assertNotIn("co_print_gap", self.report["fabrication_route"]["specimen_pending"])

    def test_incomplete_coupon_series_defers_only_without_conflicting_evidence(self):
        self.plan["co_print_calibration"] = self.trial
        self.trial["rows"][0].update(
            specimen_id="test-only", first_release=False, full_travel=False
        )
        self.assertTrue(self.check()["eligible_for_pass"])
        self.trial["rows"][-1].update(
            specimen_id="test-only", first_release=True, full_travel=False
        )
        self.assertFalse(self.check()["eligible_for_pass"])

    def test_clearance_plate_geometry(self):
        meshes = build().split(only_watertight=False)
        self.assertEqual(len(meshes), 33)
        self.assertTrue(all(m.is_volume and abs(m.bounds[0, 2]) < 1e-6 for m in meshes))
