import shutil
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import trimesh

from generation.session import call, init, work
from modeling.blender import build, executable
from verification.explore import gravity
from verification.solids import load_volume


def installed():
    try:
        return (
            sys.platform == "darwin"
            and shutil.which("sandbox-exec")
            and bool(executable())
        )
    except FileNotFoundError:
        return False


class Balance(unittest.TestCase):
    def test_reflection_and_weighted_center(self):
        a = trimesh.creation.box(extents=[2, 2, 2]).apply_translation([0, 3, 0])
        b = a.copy().apply_translation([5, 0.5, 0])
        owners = dict(a="base", b="base")
        result = gravity(
            dict(a=a, b=b),
            dict(parts=owners),
            dict(links={"base": {}}, joints=[]),
            dict(a=1000, b=3000),
            mirror_axis="y",
            plane_mm=3,
        )
        self.assertAlmostEqual(result["assembly"]["offset_mm"], 0.375)
        self.assertAlmostEqual(result["assembly"]["mass_kg"], 0.000032)
        self.assertAlmostEqual(result["bodies"]["a"]["unmatched_volume_fraction"], 0)
        self.assertAlmostEqual(result["bodies"]["b"]["unmatched_volume_fraction"], 0.5)

    def test_invalid_names_and_payload(self):
        for names in ([], ["../bad"], ["BODY", "body"], ["x" * 63]):
            with self.assertRaises(ValueError):
                build(Path("unused"), CODE, dict(links=names, joints=[]))
        with self.assertRaises(ValueError):
            build(Path("unused"), {}, SPEC)


CODE = """import bpy
def build(part):
    bpy.ops.mesh.primitive_cube_add(size=2)
    body=bpy.context.object
    if part=="arm":
        body.scale=(6,9,1)
        body.location=(4,0,5)
        mod=body.modifiers.new("round","BEVEL")
        mod.width=.1
        mod.segments=3
    return body
"""
SPEC = dict(
    links=["base", "arm"],
    joints=[
        dict(
            name="pivot",
            parent="base",
            child="arm",
            type="revolute",
            origin_mm=[3, 0, 5],
            axis=[0, 0, 1],
            limits=[-0.2, 0.2],
        )
    ],
)


@unittest.skipUnless(installed(), "Isolated Blender unavailable")
class BlenderAuthor(unittest.TestCase):
    def test_scene_and_urdf_round_trip(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d) / "virtual"
            anchor = init(root)["anchor"]
            result = call(root, anchor, "author", dict(design=CODE, spec=SPEC))[
                "result"
            ]
            self.assertEqual(result["backend"], "bpy")
            self.assertTrue(Path(result["blend"]).is_file())
            self.assertEqual(Path(result["recipe"]).read_text(), CODE)
            self.assertTrue(Path(result["view"]).is_file())
            self.assertEqual(result["intersections"], [])
            self.assertEqual(result["motion"][0]["status"], "pass")
            asset = work(root) / "asset"
            raw = load_volume(asset / "arm.stl")[0]
            restored = load_volume(asset / "prepared/inputs/body_1_0.stl")[0]
            np.testing.assert_allclose(raw.bounds, restored.bounds, atol=1e-4)
            self.assertGreater(len(raw.faces), 12)
            self.assertAlmostEqual(raw.extents[1], 18, places=3)
            summary = call(
                root, anchor, "gravity", dict(density_kg_m3=1250, mirror_axis="y")
            )["result"]
            self.assertAlmostEqual(summary["assembly"]["offset_mm"], 0, places=4)
            self.assertLess(summary["bodies"]["arm"]["unmatched_volume_fraction"], 1e-5)
            previous = work(root)
            with self.assertRaises(ValueError):
                call(root, anchor, "author", dict(spec=SPEC, design={}))
            self.assertEqual(work(root), previous)

    def test_disconnected_part_rejected(self):
        code = """import bpy
def build(part):
    bpy.ops.mesh.primitive_cube_add(location=(0,0,0))
    a=bpy.context.object
    bpy.ops.mesh.primitive_cube_add(location=(5,0,0))
    a.select_set(True)
    bpy.ops.object.join()
    return bpy.context.object
"""
        with (
            tempfile.TemporaryDirectory() as d,
            self.assertRaisesRegex(ValueError, "disconnected"),
        ):
            build(Path(d) / "asset", code, dict(links=["a"], joints=[]))
