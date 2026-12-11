import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
import trimesh

from modeling.export import save
from synthesis.preprocess import normalize
from verification.material import material_components
from verification.preflight import screen
from verification.preservation import preservation
from verification.revalidate import stage
from verification.solids import path_check, solid


def box(size=1, x=0):
    return trimesh.creation.box(extents=[size] * 3).apply_translation([x, 0, 0])


class TestPreflight(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.w = Path(tmp.name)
        (self.w / "inputs").mkdir()
        self.src = dict(
            links={n: dict(module=n, visuals=[dict(module=n)]) for n in ["a", "b"]},
            joints=[
                dict(
                    name="slide",
                    type="prismatic",
                    parent="a",
                    child="b",
                    axis=[1, 0, 0],
                    origin_mm=[0, 0, 0],
                    limits=[0, 8],
                )
            ],
        )
        save(self.w / "source.json", self.src)
        save(self.w / "edit_region.json", dict(boxes_mm=[]))
        box(x=4).export(self.w / "inputs/a.stl")
        box().export(self.w / "inputs/b.stl")

    def test_nested_material(self):
        outer = solid(box(8)) - solid(box(6))
        self.assertEqual(material_components(outer)[0]["cavities"], 1)
        nested = material_components(outer + (solid(box(4)) - solid(box(2))))
        self.assertEqual(sorted(c["cavities"] for c in nested), [1, 1])
        self.assertEqual(len(material_components(outer + solid(box(x=20)))), 2)
        with self.assertRaises(ValueError):
            material_components(solid(trimesh.util.concatenate([box(8), box(2)])))

    def test_budget_escalation_and_contact(self):
        a, b = solid(box()), solid(box(x=1.1))
        trace = {}
        move = lambda t: trimesh.transformations.translation_matrix([0, t, 0])
        self.assertEqual(path_check(a, b, move, 1, budget=1, trace=trace)[0], "unknown")
        self.assertEqual(trace["reason"], "query_limit")
        self.assertEqual(
            path_check(a, b, move, 1, budget=1, trace=trace, extensions=((16, 512),))[
                0
            ],
            "clear",
        )
        self.assertEqual(trace["budgets"], [1, 512])
        self.assertEqual(
            path_check(a, solid(box(x=1)), move, 1, depth=3, trace=trace)[0], "unknown"
        )
        self.assertEqual(trace["reason"], "depth_limit_or_contact")
        self.assertEqual(path_check(a, a, move, 1, trace=trace)[0], "blocked")

    def test_immutable_material_moves_with_link(self):
        r = screen(self.w)
        self.assertIs(r["feasible"], False)
        self.assertEqual(r["protected_conflicts"][0]["position"], 4)
        save(self.w / "edit_region.json", dict(boxes_mm=[[[-1, -1, -1], [1, 1, 1]]]))
        self.assertIsNone(screen(self.w)["feasible"])
        save(self.w / "edit_region.json", dict(boxes_mm=[], volume_tolerance_mm3=0.51))
        self.assertFalse(screen(self.w)["protected_conflicts"])

    def test_t_junction_and_archival(self):
        m = box()
        i, j, k = m.faces[0]
        v = np.vstack([m.vertices, (m.vertices[i] + m.vertices[j]) / 2])
        n = len(v) - 1
        raw = trimesh.Trimesh(
            v, np.vstack((m.faces[1:], [i, n, k], [n, j, k])), process=False
        )
        p = self.w / "inputs/b.stl"
        raw.export(p)
        old = p.read_bytes()
        dest = stage(self.w, self.w.parent / (self.w.name + "-copy"), repair=True)
        import shutil

        self.addCleanup(shutil.rmtree, dest)
        self.assertEqual(old, p.read_bytes())
        self.assertEqual(old, (dest / "source_original/b.stl").read_bytes())
        self.assertEqual(normalize(dest)[1]["edge_splits"], 1)
        self.assertEqual(screen(dest)["repairs"][0]["state"], "repaired_review")
        self.assertTrue(trimesh.load(dest / "inputs/b.stl").is_volume)

    def test_double_coverage_is_not_an_infeasibility_proof(self):
        # Two overlapping consistently wound shells can report excess material.
        trimesh.util.concatenate([box(), box(x=0.1)]).export(self.w / "inputs/b.stl")
        r = screen(self.w)
        self.assertIn("exceeds bounding box", r["invalid_links"]["b"])
        self.assertIsNone(r["feasible"])
        self.assertEqual(r["protected_screen"], "partial")

    def test_host_exposes_conflict_before_submit(self):
        from generation.session import call, init

        host = self.w / "host"
        c = dict(
            edit_region=dict(boxes_mm=[[[20, 20, 20], [21, 21, 21]]]),
            fixed_plan=dict(min_wall_mm=1.2),
            gap_mm=[0.2, 0.8],
        )
        anchor = init(host, self.w, c)["anchor"]
        r = call(host, anchor, "inputs", {})["result"]["preflight"]
        self.assertIs(r["feasible"], False)
        self.assertEqual(r["protected_conflicts"][0]["joint"], "slide")

    def test_refuses_large_opening(self):
        m = box()
        m.update_faces(np.arange(len(m.faces) - 2))
        m.export(self.w / "inputs/a.stl")
        self.assertEqual(normalize(self.w)[0]["state"], "invalid")
        self.assertIn("a", screen(self.w)["invalid_links"])

    def test_control_is_spatial_and_strict_gate_remains(self):
        (self.w / "design.py").touch()
        src = dict(links={"a": self.src["links"]["a"]})

        def check(m):
            return preservation(
                self.w, {"a": m}, dict(parts={"a": "a"}), src, dict(boxes_mm=[])
            )

        with patch(
            "verification.preservation.roundtrip", return_value=solid(box(x=4.1))
        ):
            calibrated = check(box(x=4.1))
            self.assertEqual([x["status"] for x in calibrated], ["pass", "fail"])
            self.assertEqual(calibrated[1]["stage"], "export_fidelity")
            self.assertEqual(check(box(x=3.9))[0]["status"], "fail")
            self.assertEqual(check(box(x=4))[0]["raw_status"], "pass")
