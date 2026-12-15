"""Regression tests for local, process-relative C1 cut diagnostics."""

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
import trimesh

from synthesis.local_cut import inspect_cuts


def block(lo, hi):
    a, b = np.asarray(lo), np.asarray(hi)
    return trimesh.creation.box(b - a).apply_translation((b + a) / 2)


class LocalCutTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.inputs = Path(tmp.name) / "inputs"
        self.build = Path(tmp.name) / "runs" / "test"
        self.inputs.mkdir()
        self.build.mkdir(parents=True)
        self.stock = block([0, 0, 0], [8, 3, 6])
        self.source = {"links": {"body": {"visuals": [{"module": "source"}]}}}
        (self.build / "source.json").write_text(json.dumps(self.source))
        (self.build / "plan.json").write_text(json.dumps({"parts": {"base": "body"}}))

    def candidate(self, *cuts, transform=None):
        after = self.stock.copy()
        records = []
        for i, cutter in enumerate(cuts, 1):
            after = trimesh.boolean.difference([after, cutter], engine="manifold")
            records.append(
                {
                    "operation": "DIFFERENCE",
                    "index": i,
                    "lines": [7, 20 + i],
                    "operand_bounds_mm": cutter.bounds.tolist(),
                }
            )
        before = self.stock.copy()
        if transform is not None:
            before.apply_transform(transform)
            after.apply_transform(transform)
        before.export(self.inputs / "source.stl")
        after.export(self.build / "base.stl")
        (self.build / "base.booleans.json").write_text(json.dumps(records))
        return inspect_cuts(self.build)

    def test_flat_and_mutable_print_scale(self):
        result = self.candidate(block([1, 0.22, 3], [7, 4, 7]))
        self.assertEqual(result["status"], "review")
        self.assertTrue(result["diagnostic_only"])
        (sheet,) = result["findings"]
        self.assertEqual(sheet["kind"], "residual_sheet")
        self.assertEqual(sheet["attribution"], "candidate_cut")
        self.assertEqual(sheet["operations"][0]["lines"], [7, 21])
        self.assertAlmostEqual(sheet["thickness_mm"], 0.22, places=5)
        self.assertAlmostEqual(sheet["estimated_area_mm2"], 18, places=3)
        np.testing.assert_allclose(
            sheet["bounds_mm"], [[1, 0, 3], [7, 0.22, 6]], atol=1e-5
        )
        self.assertAlmostEqual(sheet["original_chord_mm"], 3, places=5)
        np.testing.assert_allclose(np.array(sheet["samples_mm"])[:, 1], 0.11, atol=1e-5)
        self.assertEqual(
            inspect_cuts(self.build, line_width_mm=0.18)["status"], "clear"
        )
        self.assertEqual(result, inspect_cuts(self.build))
        json.dumps(result, allow_nan=False)

    def test_two_new_faces_count_one_residual(self):
        a, b = block([1, 1.6, 3], [7, 4, 7]), block([1, -1, 3], [7, 1.4, 7])
        (sheet,) = self.candidate(a, b)["findings"]
        self.assertAlmostEqual(sheet["thickness_mm"], 0.2, places=5)
        self.assertEqual([op["index"] for op in sheet["operations"]], [1, 2])

    def test_untraced_rotated_edit_is_localized(self):
        transform = trimesh.transformations.rotation_matrix(0.78, [0.55, 1.0, -0.9])
        transform[:3, 3] = [-35.0, 21.0, 0.2]
        self.candidate(block([1, 0.22, 3], [7, 4, 7]), transform=transform)
        (self.build / "base.booleans.json").unlink()
        (sheet,) = inspect_cuts(self.build)["findings"]
        self.assertEqual(sheet["operations"], [])
        self.assertEqual(sheet["attribution"], "source_overlap_only")
        self.assertAlmostEqual(sheet["thickness_mm"], 0.22, places=4)
        p = np.linalg.inv(transform) @ np.r_[sheet["point_mm"], 1]
        self.assertAlmostEqual(p[1], 0.11, places=4)

    def test_through_cut_small_tip_and_existing_skin(self):
        for cutter in (
            block([1, -1, 3], [7, 4, 7]),
            block([1, 0.22, 5.94], [1.15, 4, 7]),
        ):
            result = self.candidate(cutter)
            self.assertEqual(result["status"], "clear")
        self.stock = block([0, 0, 0], [8, 0.2, 6])
        self.assertEqual(self.candidate()["status"], "clear")

    def test_taper_is_not_a_parallel_sheet(self):
        wedge = block([1, 0, 2], [7, 5, 7])
        wedge.vertices[:, 1] += 0.05 + 0.45 * (6 - wedge.vertices[:, 2])
        (patch,) = self.candidate(wedge)["findings"]
        self.assertEqual(patch["kind"], "tapered_edge")
        self.assertLess(patch["median_opposition_cosine"], 0.95)

    def test_unavailable_input_and_partial_build(self):
        self.assertEqual(inspect_cuts(self.build)["status"], "unknown")
        self.candidate(block([1, 0.22, 3], [7, 4, 7]))
        self.assertEqual(
            inspect_cuts(self.build, line_width_mm=None)["status"], "unknown"
        )
        (self.build / "plan.json").write_text(
            json.dumps({"parts": {"base": "body", "missing": "body"}})
        )
        report = inspect_cuts(self.build)
        self.assertEqual(report["parts"]["missing"]["status"], "unknown")
        self.assertEqual(len(report["findings"]), 1)


if __name__ == "__main__":
    unittest.main()
