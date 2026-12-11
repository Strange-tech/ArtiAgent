import json
import os
import shutil
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import trimesh
from PIL import Image

from modeling.blender import executable
from synthesis.source import prepare
from verification.compiler import compile_design
from verification.geometry import query


class IterationTests(unittest.TestCase):
    def setUp(self):
        t = TemporaryDirectory()
        self.addCleanup(t.cleanup)
        self.w = Path(t.name).resolve() / "work"
        self.w.mkdir()

    @patch.dict(os.environ, {"BAMBU_STUDIO_BIN": ""})
    def test_local_change_and_import_invalidation(self):
        try:
            executable()
            if sys.platform != "darwin" or not shutil.which("sandbox-exec"):
                self.skipTest("macOS Seatbelt unavailable")
        except FileNotFoundError:
            self.skipTest("Blender unavailable")
        w = self.w
        mesh = w.parent / "cube.stl"
        trimesh.creation.box(extents=[0.01] * 3).export(mesh)
        urdf = w.parent / "model.urdf"
        urdf.write_text(
            '<robot><link name="a"><visual><geometry><mesh filename="cube.stl"/></geometry></visual></link></robot>'
        )
        prepare(urdf, w)
        p = json.loads((w / "plan.json").read_text())
        p.update(
            parts={"a": "a", "b": "a"},
            interfaces=[dict(parts=["a", "b"], gap_mm=[0, 100])],
            assembly=[],
        )

        def plan():
            (w / "plan.json").write_text(json.dumps(p))

        plan()
        design = w / "design.py"
        design.write_text("""
import bpy
def build(part):
    if part=="a":return asset("body_0_0")
    bpy.ops.mesh.primitive_cube_add(size=5,location=[25,0,0])
    return bpy.context.object
""")
        a = compile_design(w)
        self.assertEqual(len(a["renders"]), 2, a["checks"])
        design.write_text(design.read_text().replace("size=5", "size=6"))
        b = compile_design(w)
        # Shared Python helpers can affect any piece.
        self.assertEqual(b["cache"]["render_hits"], [])
        p["interfaces"][0]["gap_mm"] = [0, 1]
        plan()
        c = compile_design(w)
        self.assertEqual(c["cache"]["render_hits"], ["a", "b"])
        self.assertGreaterEqual(c["cache"]["pair_hits"], 2)
        self.assertEqual(
            next(x for x in c["checks"] if x["stage"] == "interface")["status"], "fail"
        )
        trimesh.creation.box(extents=[9] * 3).export(w / "inputs/body_0_0.stl")
        d = compile_design(w)
        self.assertEqual(d["cache"]["render_hits"], [])
        (Path(d["directory"]) / "b.stl").write_bytes(b"broken")
        self.assertEqual(compile_design(w)["cache"]["render_hits"], ["a"])
        f = compile_design(w, full=True)
        self.assertEqual(f["cache"]["render_hits"], [])
        self.assertEqual(f["cache"]["pair_hits"], 0)
        probe = dict(domain="build", op="list")
        self.assertTrue(query(w, probe)["current"])
        (w / "meshes" / "v1").mkdir(parents=True)
        (w / "meshes" / "v1" / "part.stl").write_bytes(mesh.read_bytes())
        self.assertFalse(query(w, probe)["current"])
        f.pop("input_revision")
        (w / "report.json").write_text(json.dumps(f))
        self.assertIsNone(query(w, probe)["current"])

    def test_diagnostic_views(self):
        w = self.w
        (w / "inputs").mkdir()
        (w / "source.json").write_text(
            json.dumps(
                dict(
                    links=dict(a=dict(visuals=[dict(module=n) for n in ("a", "b")])),
                    joints=[dict(name="pivot", axis=[1, 0, 0], origin_mm=[0, 0, 0])],
                )
            )
        )
        for i, n in enumerate(["a", "b"]):
            trimesh.creation.box().apply_translation([i * 0.5, 0, 0]).export(
                w / "inputs" / (n + ".stl")
            )
        images = []
        for op in (
            "render_section",
            "render_joint",
            "render_assembly",
            "render_exploded",
            "render_collision",
        ):
            r = query(
                w,
                dict(domain="source", op=op, joint="pivot", parts=["a", "b"]),
                notify=images.append,
            )
            with Image.open(r["image"]) as image:
                image.verify()
        self.assertAlmostEqual(r["overlap_mm3"], 0.5)
        self.assertEqual(len(images), 5)
        with self.assertRaises(ValueError):
            query(w, dict(domain="source", op="render_joint", joint="absent"))
