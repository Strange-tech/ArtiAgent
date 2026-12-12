import json
import tempfile
import unittest
from pathlib import Path

import trimesh

from verification.external import evaluate
from verification.incremental import revision
from verification.stock_loss import diagnose


class TestStockLoss(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.work = Path(tmp.name)
        (self.work / "inputs").mkdir()
        self.before = trimesh.creation.box([62, 10, 62])
        self.path = self.work / "inputs" / "original.stl"
        self.before.export(self.path)
        self.plan = dict(
            parts={"rim": "wheel", "bolt": "wheel"},
            assembly=[dict(part="rim"), dict(part="bolt", thread={"receiver": "rim"})],
        )
        self.source = dict(links=dict(wheel=dict(visuals=[dict(module="original")])))

    def check(self, mesh, name="rim"):
        row = diagnose(self.work, name, self.plan, self.source, mesh)
        json.dumps(row, allow_nan=False)
        return row

    def test_closed_remnant_with_duplicate_sheets(self):
        remnant = trimesh.creation.cylinder(radius=7.5, height=12).apply_translation(
            [0, 15, 0]
        )
        sheets = trimesh.Trimesh(
            vertices=[[0, 5, 0], [0, 5, 1], [20, 5, 1], [-20, 5, 1]],
            faces=[[0, 1, 2], [2, 1, 0], [0, 1, 3], [3, 1, 0]],
            process=False,
        )
        mesh = trimesh.util.concatenate([remnant, sheets])
        original = mesh.faces.copy()
        self.source["joints"] = [
            dict(
                name="pivot",
                parent="support",
                child="wheel",
                type="revolute",
                axis=[0, 0, 1],
                origin_mm=[0, 15, 0],
            )
        ]
        row = self.check(mesh)
        self.assertEqual(row["source_span_mm"], 62)
        self.assertEqual(row["solid_span_mm"], 15)
        self.assertEqual(row["retained_fraction"], 0)
        self.assertEqual(row["duplicate_faces"], 2)
        self.assertAlmostEqual(row["axis_envelope"]["radius_mm"], 7.5)
        self.assertEqual(row["excluded_faces"], 4)
        self.assertEqual(row["valid_solids"], 1)
        self.assertIn("62 mm", row["message"])
        self.assertIn("15 mm", row["message"])
        self.assertIn("coplanar", row["suggestion"])
        self.assertTrue((mesh.faces == original).all())

    def test_overlap_not_volume_ratio(self):
        shifted = self.before.copy().apply_translation([0, 5, 0])
        self.assertAlmostEqual(self.check(shifted)["retained_fraction"], 0.5)

    def test_void_is_not_an_extra_piece(self):
        void = trimesh.creation.box([31, 5, 31])
        void.invert()
        shell = trimesh.util.concatenate([self.before, void])
        row = self.check(shell)
        self.assertEqual(row["valid_solids"], 1)
        self.assertAlmostEqual(row["retained_fraction"], 0.875)
        self.assertAlmostEqual(
            row["largest_solid_volume_mm3"], self.before.volume * 0.875
        )

    def test_multiple_solids_account_for_all_material(self):
        left = trimesh.creation.box([31, 10, 62]).apply_translation([-15.5, 0, 0])
        right = trimesh.creation.box([15.5, 10, 62]).apply_translation([15, 0, 0])
        row = self.check(trimesh.util.concatenate([left, right]))
        self.assertEqual(row["valid_solids"], 2)
        self.assertAlmostEqual(row["retained_fraction"], 0.75)

    def test_unclosed_input_not_repaired_or_scored_as_zero(self):
        broken = self.before.copy()
        broken.update_faces(range(11))
        row = self.check(broken)
        self.assertEqual(row["valid_solids"], 0)
        self.assertIsNone(row["retained_fraction"])
        self.assertIn("No closed", row["reason"])

    def test_ambiguous_parts_and_hardware_are_not_treated_as_lost_stock(self):
        self.assertIsNone(self.check(self.before, "bolt")["retained_fraction"])
        self.plan["assembly"][1].pop("thread")
        self.assertIsNone(self.check(self.before)["retained_fraction"])
        self.plan["pins"] = [dict(part="bolt")]
        self.assertIsNone(self.check(self.before, "bolt")["source_span_mm"])
        self.assertAlmostEqual(self.check(self.before)["retained_fraction"], 1)

    def test_damaged_main_shell_with_valid_boss_is_inconclusive(self):
        body = self.before.copy()
        body.update_faces(range(11))
        boss = trimesh.creation.box([2, 2, 2]).apply_translation([0, 12, 0])
        row = self.check(trimesh.util.concatenate([body, boss]))
        self.assertEqual(row["solid_span_mm"], 2)
        self.assertIsNone(row["retained_fraction"])
        self.assertGreater(row["unresolved_faces"], 0)

    def test_missing_reference_still_reports_geometry(self):
        self.source["links"]["wheel"]["visuals"][0]["module"] = "unavailable"
        row = self.check(self.before)
        self.assertIsNone(row["source_span_mm"])
        self.assertIsNone(row["retained_fraction"])
        self.assertEqual(row["solid_span_mm"], 62)

    def test_saved_build_rechecks_original_revision_before_comparison(self):
        build = self.work / "runs" / "old-build"
        (build / "rejected").mkdir(parents=True)
        remnant = trimesh.creation.box([15, 10, 15]).apply_translation([0, 16, 0])
        remnant.export(build / "rejected/rim.stl")
        for key, data in (("plan", self.plan), ("source", self.source)):
            (build / (key + ".json")).write_text(json.dumps(data))
        report = dict(renders=[], input_revision=revision(self.work))
        (build / "report.json").write_text(json.dumps(report))
        first = evaluate(build, self.work / "first", slicing=True, dynamics=True)
        self.assertEqual(first["stock_diagnosis"]["rim"]["retained_fraction"], 0)
        self.assertEqual(first["dynamics"]["status"], "unknown")
        self.assertEqual(first["slice"]["status"], "unknown")
        self.assertIn("rejected/rim.stl", first["input_sha256"])
        remnant.export(self.path)
        second = evaluate(build, self.work / "second", dynamics=True)
        self.assertIsNone(second["stock_diagnosis"]["rim"]["retained_fraction"])
        self.assertEqual(second["stock_diagnosis"]["rim"]["solid_span_mm"], 15)
