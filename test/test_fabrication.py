import json
import os
import shutil
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
import trimesh

from modeling.blender import executable
from synthesis.source import prepare
from verification.connector_retention import withdraw
from verification.checks import inspect
from verification.compiler import compile_design
from verification.solids import solid


def has_blender():
    try:
        return (
            sys.platform == "darwin"
            and bool(shutil.which("sandbox-exec"))
            and bool(executable())
        )
    except FileNotFoundError:
        return False


class FabricationTests(unittest.TestCase):
    def test_mid_path_and_escape(self):
        a = solid(trimesh.creation.box())
        bodies = dict(pin=a, stop=a.translate([8, 0, 0]))
        self.assertEqual(
            withdraw("pin", [1, 0, 0], ["stop"], bodies)["state"], "blocked"
        )
        self.assertEqual(
            withdraw("pin", [-1, 0, 0], ["stop"], bodies)["state"], "clear"
        )

    def test_mid_rotation_collision(self):
        a = trimesh.creation.box().apply_translation([5, 0, 0])
        b = a.copy()
        plan = dict(parts=dict(a="parent", b="child"), min_wall_mm=2)
        joint = dict(
            name="hinge",
            type="revolute",
            parent="parent",
            child="child",
            axis=[0, 0, 1],
            origin_mm=[0, 0, 0],
            limits=[-1, 1],
        )
        result = inspect(dict(a=a, b=b), plan, dict(joints=[joint]))
        motion = next(x for x in result if x["stage"] == "motion")
        self.assertEqual(motion["status"], "fail")
        self.assertAlmostEqual(motion["findings"][0]["position"], 0)
        self.assertNotIn("wall_samples", {x["stage"] for x in result})
        volumes = [x for x in result if x["stage"] == "build_volume"]
        self.assertEqual(len(volumes), 2)
        self.assertTrue(all("downward_area_over_45_deg_mm2" in x for x in volumes))

    def test_archived_checks_do_not_return_as_agent_warnings(self):
        from generation.cli import summarize
        from verification.external import categories
        from verification.refinement.priority import advice, score

        route = dict(stage="fabrication_route", status="fail",
                     gates=dict(assembly="pass", slice="unknown", wall_samples="fail"),
                     unresolved=["slice", "wall_samples"])
        old = dict(status="failure", directory=".", renders=[dict(part="pad")],
                   checks=[dict(stage="wall_samples", status="fail", part="pad"), route],
                   fabrication_route=route)
        before = json.dumps(old)
        info = summarize(old, False)
        self.assertEqual(info["fabrication_route"]["unresolved"], ["slice"])
        self.assertEqual(info["fabrication_route"]["status"], "unknown")
        self.assertNotIn("wall_samples", json.dumps(info))
        self.assertNotIn("wall_samples", json.dumps(categories(old, {})))
        self.assertNotIn("inspect_wall_screen", json.dumps(advice(old)))
        self.assertEqual(score(old)[-2:], [0, 1])
        self.assertEqual(json.dumps(old), before)

    def test_no_thickness_setting_required(self):
        from generation.session import validate_contract
        from synthesis.parameters import stock_allowance
        from verification.manufacturability import print_checks

        config = dict(fixed_plan={}, edit_region=dict(boxes_mm=[[[0,0,0],[1,1,1]]]),
                      gap_mm=[.1,.3])
        validate_contract(config, dict(links={"a": {}}, joints=[]))
        self.assertEqual(stock_allowance(config["fixed_plan"]), 1.)
        self.assertEqual(stock_allowance({"min_wall_mm": .8}), .8)
        mesh = trimesh.creation.box([10,10,.2])
        a = print_checks({"body":mesh}, {})
        b = print_checks({"body":mesh}, {"min_wall_mm": 5.})
        self.assertEqual(a,b)
        self.assertEqual([x["stage"] for x in a], ["build_volume", "printability"])

    def test_transform_and_pose(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            trimesh.creation.box(extents=[0.01, 0.02, 0.03]).export(root / "cube.stl")
            visual = '<visual><origin xyz="0 0 .1"/><geometry><mesh filename="cube.stl"/></geometry></visual>'
            path = root / "model.urdf"
            path.write_text(
                f'<robot><link name="a">{visual}</link><link name="b">{visual}</link>'
                '<joint name="j" type="revolute"><parent link="a"/><child link="b"/>'
                '<origin xyz=".1 .2 .3"/><axis xyz="0 1 0"/><limit lower="-1" upper="1"/></joint></robot>'
            )
            work = root / "work"
            meta = prepare(path, work)
            np.testing.assert_allclose(meta["joints"][0]["origin_mm"], [100, -300, 200])
            np.testing.assert_allclose(meta["joints"][0]["axis"], [0, 0, 1])
            mesh = trimesh.load(work / "inputs/body_1_0.stl")
            np.testing.assert_allclose(mesh.bounds.mean(0), [100, -400, 200])
            (work / "design.py").write_text("custom")
            prepare(path, work)
            self.assertEqual((work / "design.py").read_text(), "custom")
            path.write_text(path.read_text().replace(".1 .2 .3", ".2 .2 .3"))
            with self.assertRaises(ValueError):
                prepare(path, work)

    @unittest.skipUnless(has_blender(), "isolated Blender unavailable")
    @patch.dict(os.environ, {"BAMBU_STUDIO_BIN": ""})
    def test_native_feedback(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            trimesh.creation.box(extents=[0.02, 0.02, 0.01]).export(root / "cube.stl")
            path = root / "model.urdf"
            path.write_text(
                '<robot><link name="a"><visual><geometry><mesh filename="cube.stl"/></geometry></visual></link></robot>'
            )
            work = root / "work"
            prepare(path, work)
            design = work / "design.py"
            design.write_text("""
import bpy
def build(part):
    body=asset("body_0_0")
    bpy.ops.mesh.primitive_cylinder_add(vertices=128,radius=3,depth=24)
    cutter=bpy.context.object
    op=body.modifiers.new("bore","BOOLEAN")
    op.operation="DIFFERENCE"
    op.object=cutter
    bpy.context.view_layer.objects.active=body
    bpy.ops.object.modifier_apply(modifier=op.name)
    bpy.data.objects.remove(cutter,do_unlink=True)
    return body
""")
            self.assertEqual(compile_design(work)["status"], "incomplete")
            report = json.loads((work / "report.json").read_text())
            mesh = trimesh.load(Path(report["directory"]) / "body_0.stl")
            self.assertAlmostEqual(mesh.volume, 4000 - 180 * np.pi, delta=2)
            (work / "edit_region.json").write_text(
                json.dumps({"boxes_mm": [[[-4, -4, -11], [4, 4, 11]]]})
            )
            within = compile_design(work)
            self.assertEqual(
                next(c for c in within["checks"] if c["stage"] == "preservation")[
                    "status"
                ],
                "pass",
            )
            (work / "edit_region.json").write_text(
                json.dumps({"boxes_mm": [[[20, 20, 20], [25, 25, 25]]]})
            )
            outside = compile_design(work)
            self.assertEqual(
                next(c for c in outside["checks"] if c["stage"] == "preservation")[
                    "status"
                ],
                "fail",
            )
            design.write_text("def build(part): return missing_module()")
            bad = compile_design(work)
            self.assertEqual(bad["status"], "failure")
            self.assertIn("missing_module", bad["checks"][0]["error"])
            self.assertFalse((Path(bad["directory"]) / "body_0.stl").exists())

    @unittest.skipUnless(has_blender(), "isolated Blender unavailable")
    @patch.dict(os.environ, {"BAMBU_STUDIO_BIN": ""})
    def test_native_union_preserves_source_and_checks_final_stl(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            trimesh.creation.box(extents=[0.01] * 3).export(root / "cube.stl")
            path = root / "model.urdf"
            path.write_text(
                '<robot><link name="a">'
                '<visual><geometry><mesh filename="cube.stl"/></geometry></visual>'
                '<visual><origin xyz=".008 0 0"/><geometry><mesh filename="cube.stl"/></geometry></visual>'
                "</link></robot>"
            )
            work = root / "work"
            prepare(path, work)
            plan = json.loads((work / "plan.json").read_text())
            (work / "edit_region.json").write_text('{"boxes_mm":[]}')
            report = compile_design(work)
            self.assertEqual(report["status"], "incomplete", report)
            m = trimesh.load(Path(report["directory"]) / "body_0.stl")
            self.assertAlmostEqual(m.volume, 1800)
            self.assertEqual(
                next(c for c in report["checks"] if c["stage"] == "preservation")[
                    "status"
                ],
                "pass",
            )
            plan["union_after_render"] = {"body_0": ["missing"]}
            (work / "plan.json").write_text(json.dumps(plan))
            self.assertEqual(compile_design(work)["status"], "failure")

    def test_rigid_distance_reuses_mesh_without_leaking_pose(self):
        from verification.solids import SurfaceDistances

        a = solid(trimesh.creation.box())
        b = a.translate([4, 0, 0])
        distances = SurfaceDistances()
        self.assertAlmostEqual(distances.gap(a, b), 3)
        self.assertAlmostEqual(
            distances.gap(a, b, trimesh.transformations.translation_matrix([2, 0, 0])),
            1,
        )
        self.assertAlmostEqual(distances.gap(a, b), 3)
