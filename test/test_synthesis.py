"""C1 numerical screens on source material, independent of author and verifier verdict."""

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
import trimesh

from modeling.export import save
from modeling.sandbox import inspect_design
from synthesis.geometry_query import query
from synthesis.source import prepare


class Synthesis(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.w = Path(tmp.name)
        (self.w / "inputs").mkdir()
        self.src = dict(
            links={k: {"visuals": [{"module": k}]} for k in ("block", "runner")},
            joints=[
                dict(
                    name="axis",
                    parent="block",
                    child="runner",
                    origin_mm=[10, 0, 0],
                    axis=[1, 0, 0],
                    limits=[0, 4],
                    type="prismatic",
                )
            ],
        )
        self.box("block", [10, 3, 0], [2, 2, 2])
        self.box("runner", [10, 0, 0], [2, 2, 2])
        self.sync()

    def sync(self):
        save(self.w / "source.json", self.src)

    def box(self, k, center, extent):
        trimesh.creation.box(extents=extent).apply_translation(center).export(
            self.w / "inputs" / (k + ".stl")
        )

    def ask(self, op, **kw):
        r = query(
            self.w, dict(op=op, domain="source", joint="axis", radial=[0, 1, 0], **kw)
        )
        json.dumps(r, allow_nan=False)
        return r

    def test_frame_stock_and_edit_limits(self):
        save(self.w / "edit_region.json", dict(boxes_mm=[[[10, -3, -3], [14, 3, 3]]]))
        r = self.ask("local_geometry", radius_mm=0.5)
        np.testing.assert_allclose(
            r["local_to_world"],
            [[0, 0, 1, 10], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1]],
        )
        self.assertEqual(set(r["links"]), {"runner"})
        self.assertAlmostEqual(r["links"]["runner"]["volume_mm3"], 1)
        self.assertAlmostEqual(r["links"]["runner"]["editable_stock_mm3"], 0.5)
        self.assertFalse(r["verified"])

    def test_finite_probe_is_wider_than_a_ray(self):
        self.box("block", [10, 3, 1.5], [2, 2, 1])
        r = self.ask("available_space", start_mm=1.2, probe_radius_mm=1.3)
        self.assertAlmostEqual(r["corridors"]["+x"]["clear_length_mm"], 0.8)
        self.assertEqual(r["corridors"]["+x"]["stock"][0]["link"], "block")
        self.assertAlmostEqual(r["corridors"]["-x"]["clear_length_mm"], 8.8)
        narrow = self.ask("available_space", start_mm=1.2, probe_radius_mm=0.5)
        self.assertFalse(narrow["corridors"]["+x"]["stock"])

    def test_probe_witness_and_intended_direction(self):
        r = self.ask("existing_constraints", translation_mm=6)
        self.assertEqual(len(r["probes"]), 12)

        def row(axis, amount, kind="translation"):
            return next(
                v
                for v in r["probes"]
                if (v["axis"], v["amount"], v["kind"]) == (axis, amount, kind)
            )

        p = row("x", 6)
        self.assertEqual(p["state"], "blocked")
        self.assertGreater(p["witness"]["overlap_mm3"], 0)
        self.assertLess(p["witness"]["amount"], 6)
        self.assertEqual(row("x", -6)["state"], "clear")
        self.assertEqual(row("z", 6)["role"], "extends_beyond_limits")
        self.assertEqual(row("z", 3, "rotation")["role"], "off_target")
        r = self.ask("existing_constraints", translation_mm=2)
        self.assertEqual(sum(p["role"] == "requested" for p in r["probes"]), 1)

    def test_move_descendants_and_ignore_invalid_rest(self):
        self.src["links"]["tip"] = dict(visuals=[dict(module="tip")])
        self.src["joints"].insert(
            0, dict(name="fixed", parent="runner", child="tip", type="fixed")
        )
        self.box("tip", [10, 1.5, 0], [0.2, 0.2, 0.2])
        self.sync()
        r = self.ask("existing_constraints", translation_mm=0.8)
        self.assertEqual(r["moving"], ["runner", "tip"])
        self.assertEqual(r["probes"][1]["witness"]["parts"], ["tip", "block"])
        self.box("tip", [10, 3, 0], [0.2, 0.2, 0.2])
        r = self.ask("existing_constraints")
        self.assertEqual(r["state"], "unknown")
        self.assertFalse(r["probes"])
        self.assertTrue(r["rest_intersections"])

    def test_missing_material_and_invalid_parameters(self):
        (self.w / "inputs/block.stl").unlink()
        r = self.ask("available_space")
        self.assertIn("block", r["invalid_links"])
        self.assertIsNone(r["corridors"]["+x"]["clear_length_mm"])
        self.assertEqual(self.ask("existing_constraints")["state"], "unknown")
        with self.assertRaises(ValueError):
            self.ask("local_geometry", radius_mm=0)
        with self.assertRaises(ValueError):
            self.ask("available_space", start_mm=10)
        with self.assertRaises(ValueError):
            self.ask("existing_constraints", rotation_deg=200)
        with self.assertRaises(ValueError):
            query(self.w, dict(op="local_geometry", domain="build", joint="axis"))
        with self.assertRaises(ValueError):
            query(
                self.w,
                dict(
                    op="local_geometry", domain="source", joint="axis", radial=[1, 0, 0]
                ),
            )

    def test_existing_probe_api(self):
        self.assertIn(
            "local_geometry",
            query(self.w, dict(op="help", domain="source"))["operations"],
        )
        self.assertEqual(
            query(self.w, dict(op="list", domain="source"))["parts"],
            ["block", "runner"],
        )

    def test_prepare_native_only_and_preserve_edits(self):
        urdf = self.w / "in.urdf"
        urdf.write_text(
            '<robot name="a"><link name="body"><visual><geometry><box size=".002 .004 .006"/></geometry></visual><visual><geometry><sphere radius=".002"/></geometry></visual></link></robot>'
        )
        root = self.w / "prepared"
        src = prepare(urdf, root)
        self.assertEqual(
            src["links"]["body"]["visuals"][0]["bounds_mm"], [[-1, -3, -2], [1, 3, 2]]
        )
        design = root / "design.py"
        inspect_design(design.read_text())
        self.assertIn("body_0_1", design.read_text())
        self.assertEqual(sorted(p.name for p in root.glob("design.*")), ["design.py"])
        original = design.read_text() + "\n# Local adjustment\n"
        design.write_text(original)
        prepare(urdf, root)
        self.assertEqual(design.read_text(), original)
