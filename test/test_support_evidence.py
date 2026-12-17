"""C2 checks use physical print units and the selected plate's actual slice."""

import copy
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
import trimesh

from verification.manufacturing.printing import slice_diagnostics
from verification.manufacturing.support import support_checks


class SupportEvidence(unittest.TestCase):
    def setUp(self):
        self.meshes = {
            "frame": trimesh.creation.box((2, 2, 2)),
            "moving": trimesh.creation.box((2, 2, 2)).apply_translation((4, 0, 1)),
        }
        self.plan = dict(parts=dict(frame="a", moving="b"),
                         assembly=[dict(part="frame", print_with=["moving"])])
        self.unit = dict(part="frame", members=["frame", "moving"], rotation_xyz_deg=[0, 0, 0])
        self.layout = dict(stage="plate_layout", status="pass", plates=[
            dict(file="plate-01.3mf", items=[self.unit])])
        self.slice = dict(stage="slice", status="pass", plate="plate-01", support_used="false",
                          profile=dict(enable_support="0", layer_height="0.2"),
                          features=["Inner wall", "Outer wall", "Overhang wall", "Bridge"],
                          warnings=[dict(msg="not_support_traditional_timelapse")])
        self.warning = ("It seems object frame has floating regions. "
                        "Please re-orient the object or enable support generation.")

    def rows(self):
        return {r["stage"]: r for r in support_checks(self.meshes, self.plan, [self.layout, self.slice])}

    def test_successful_slice_still_exposes_floating_member(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "plate-01.slice.json"
            path.write_text(json.dumps(dict(return_code=0, sliced_plates=[
                dict(id=1, warning_message=self.warning)])))
            self.slice["diagnostics"] = slice_diagnostics(path)
        original = copy.deepcopy(self.slice)
        rows = self.rows()
        self.assertEqual(self.slice, original)
        msg, = rows["support_feasibility"]["diagnostics"]["messages"]
        self.assertEqual((msg["kind"], msg["print_unit"]), ("floating_regions", "frame"))
        self.assertIn(self.warning, rows["support_feasibility"]["reason"])
        self.assertEqual(rows["support_feasibility"]["status"], "unknown")
        floating = rows["floating_components"]
        self.assertEqual(floating["status"], "fail")
        self.assertEqual(floating["floating_parts"], ["moving"])
        self.assertEqual(floating["member_min_z_mm"], {"frame": 0., "moving": 1.})
        self.assertIs(floating["support_used"], False)
        self.assertEqual(rows["support_removal"]["status"], "not_applicable")

    def test_shared_rotation_and_independent_placement(self):
        self.unit.update(rotation_xyz_deg=[180, 0, 0], yaw_deg=90)
        vertices = {n: m.vertices.copy() for n, m in self.meshes.items()}
        heights = self.rows()["floating_components"]["member_min_z_mm"]
        self.assertAlmostEqual(heights["frame"], 1.)
        self.assertAlmostEqual(heights["moving"], 0.)
        for n in self.meshes:
            np.testing.assert_array_equal(self.meshes[n].vertices, vertices[n])
        self.plan["assembly"] = [dict(part=n) for n in self.meshes]
        self.layout["plates"][0]["items"] = [dict(part=n) for n in self.meshes]
        rows = support_checks(self.meshes, self.plan, [self.layout, self.slice])
        self.assertTrue(all(r["status"] == "pass" for r in rows))
        self.assertEqual(sum(r["stage"] == "floating_components" for r in rows), 2)

    def test_unsupported_gap_requires_slice_evidence(self):
        self.meshes["moving"].apply_translation((0, 0, 4))
        self.assertEqual(self.rows()["floating_components"]["status"], "fail")
        self.slice["support_used"] = "true"
        self.assertEqual(self.rows()["floating_components"]["status"], "unknown")
        self.assertEqual(self.rows()["support_removal"]["status"], "unknown")
        self.slice["support_used"] = "false"
        self.slice["features"].append("Support interface")
        self.assertIsNone(self.rows()["support_feasibility"]["support_used"])
        self.assertEqual(self.rows()["floating_components"]["status"], "unknown")
        self.slice = dict(stage="slice", status="unknown", reason="Slicing disabled")
        self.assertEqual(self.rows()["floating_components"]["status"], "unknown")

    def test_first_layer_resolution_and_warning_scope(self):
        # A nominal sub-layer gap is ambiguous and requires review.
        self.meshes["moving"].apply_translation((0, 0, -.85))
        self.slice["diagnostics"] = dict(messages=[dict(message=self.warning)])
        self.assertEqual(self.rows()["floating_components"]["status"], "unknown")
        self.meshes["moving"].apply_translation((0, 0, .85))
        self.slice["diagnostics"]["messages"][0]["message"] = self.warning.replace("frame", "other")
        self.assertEqual(self.rows()["floating_components"]["status"], "unknown")

    def test_missing_layer_information_does_not_certify_a_gap(self):
        self.slice["diagnostics"] = dict(messages=[dict(message=self.warning)])
        del self.slice["profile"]["layer_height"]
        floating = self.rows()["floating_components"]
        self.assertEqual(floating["status"], "unknown")
        self.assertIsNone(floating["layer_reference_source"])
        self.slice["initial_layer_height_mm"] = "0.25"
        self.assertEqual(self.rows()["floating_components"]["status"], "fail")
        self.slice["diagnostics"] = dict(messages=[dict(message="There are floating regions.")])
        self.assertEqual(self.rows()["floating_components"]["status"], "unknown")

    def test_contact_at_a_single_vertex_requires_review(self):
        self.meshes["moving"] = trimesh.creation.icosphere(subdivisions=1).apply_translation((4, 0, 0))
        floating = self.rows()["floating_components"]
        self.assertEqual(floating["status"], "unknown")
        self.assertEqual(floating["grazing_parts"], ["moving"])

    def test_bridges_and_timelapse_do_not_imply_failure(self):
        self.meshes["moving"].apply_translation((0, 0, -1))
        rows = self.rows()
        self.assertEqual(rows["support_feasibility"]["status"], "pass")
        self.assertEqual(rows["floating_components"]["status"], "pass")
        for text in ("floating cantilever", "large overhangs", "floating_regions"):
            with self.subTest(text=text):
                self.slice["warnings"] = [dict(msg=text)]
                rows = self.rows()
                self.assertEqual(rows["support_feasibility"]["status"], "unknown")
                self.assertEqual(rows["floating_components"]["status"], "pass")

    def test_per_plate_usage_and_missing_inventory(self):
        self.layout["plates"].insert(0, dict(file="plate-02.3mf", items=[dict(part="other")]))
        self.slice["diagnostics"] = dict(messages=[dict(message=self.warning)])
        checks = [self.layout, dict(self.slice, plate="plate-02", support_used=True), self.slice]
        rows = support_checks(self.meshes, self.plan, checks)
        floating = {r["plate"]: r for r in rows if r["stage"] == "floating_components"}
        self.assertEqual(floating["plate-01"]["status"], "fail")
        self.assertEqual(floating["plate-02"]["status"], "unknown")
