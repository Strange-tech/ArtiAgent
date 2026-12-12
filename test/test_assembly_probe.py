"""Analytic rigid assemblies. No Blender, slicer or generation client."""

import copy
import json
import tempfile
import unittest
from pathlib import Path

import manifold3d as md
import trimesh

from generation import session
from modeling.export import save
from verification.refinement.assembly_feedback import diagnose
from verification.refinement.assembly_probe import probe
from verification.refinement.counterexample import alternatives
from verification.assemblability import check_assembly
from verification.incremental import revision
from verification.motion_coverage import check_motion
from verification.solids import SurfaceDistances, solid


def mesh(body):
    data = body.to_mesh64()
    return trimesh.Trimesh(data.vert_properties[:, :3], data.tri_verts, process=False)


class AssemblyProbe(unittest.TestCase):
    def setUp(self):
        self.shell = md.Manifold.cube([24, 20, 16], True) - md.Manifold.cube([20, 16, 12], True)
        self.meshes = dict(case=mesh(self.shell), key=trimesh.creation.box([6, 6, 4]))
        self.source = dict(links=dict(housing={}, button={}), joints=[])
        self.plan = dict(
            parts=dict(case="housing", key="button"),
            assembly=[dict(part="case"), dict(part="key", insert=[0, 0, -1])],
        )
        self.region = dict(boxes_mm=[[[-4, -4, -4], [4, 4, 4]]])
        self.cut = dict(point_mm=[0, 0, 0], normal=[0, 0, 1], gap_mm=0.2)
        self.args = dict(part="key", obstacle="case")

    def trial(self, **options):
        result = probe(self.meshes, self.plan, self.source, self.region, **self.args, **options)
        json.dumps(result, allow_nan=False)
        return result

    def test_delay_is_insufficient_and_a_split_is_conditional(self):
        original = copy.deepcopy(self.plan)
        deferred = self.trial(close_insert=[0, 0, -1])
        self.assertEqual(deferred["intact"]["state"], "blocked")
        self.assertEqual(deferred["without_obstacle"]["state"], "clear")
        self.assertEqual(deferred["closure"]["state"], "blocked")
        self.assertEqual(self.trial()["closure"]["state"], "unknown")
        result = self.trial(**self.cut)
        self.assertEqual(result["with_base"]["state"], "clear")
        self.assertEqual(result["closure"]["state"], "clear")
        self.assertAlmostEqual(result["seam"]["removed_mm3"], 32)
        self.assertAlmostEqual(result["seam"]["outside_edit_region_mm3"], 32)
        self.assertEqual(self.plan, original)
        self.region["link_boxes_mm"] = {"housing": [[[-13, -11, -1], [13, 11, 1]]]}
        result = self.trial(**self.cut, close_insert=[0, 0, 1])
        self.assertEqual(result["with_base"]["state"], "clear")
        self.assertEqual(result["closure"]["state"], "blocked")
        self.assertAlmostEqual(result["seam"]["outside_edit_region_mm3"], 0)

    def test_actual_three_piece_sequence_matches_probe(self):
        # A 3 mm push stem fits the aperture. Its 6 mm internal flange does not.
        hole = md.Manifold.cube([4, 4, 4], True).translate([0, 0, 7])
        shell = self.shell - hole
        stem = md.Manifold.cube([3, 3, 10], True).translate([0, 0, 6])
        button = solid(self.meshes["key"]) + stem
        self.meshes.update(case=mesh(shell), key=mesh(button))
        self.source["joints"] = [dict(
            name="press", type="prismatic", parent="housing", child="button",
            axis=[0, 0, -1], origin_mm=[0, 0, 0], limits=[0, 2],
        )]
        result = self.trial(**self.cut)
        self.assertEqual(result["intact"]["state"], "blocked")
        self.assertEqual(result["with_base"]["state"], "clear")
        self.assertEqual(result["closure"]["state"], "clear")
        # Build both sides independently of the proposed split operation.
        slab = md.Manifold.cube([26, 22, 10], True)
        pieces = dict(
            base=shell ^ slab.translate([0, 0, -5.1]),
            key=button,
            cover=shell ^ slab.translate([0, 0, 5.1]),
        )
        plan = dict(
            parts=dict(base="housing", key="button", cover="housing"),
            assembly=[dict(part="base"), dict(part="key", insert=[0, 0, -1]),
                      dict(part="cover", insert=[0, 0, -1])],
        )
        meshes = {n: mesh(b) for n, b in pieces.items()}
        rows = check_assembly(meshes, plan, pieces, SurfaceDistances())
        self.assertEqual([(r["part"], r["status"]) for r in rows], [("key", "pass"), ("cover", "pass")])
        for m, p, bodies in (
            (self.meshes, self.plan, dict(case=shell, key=button)),
            (meshes, plan, pieces),
        ):
            motion, = check_motion(m, p["parts"], self.source, bodies, SurfaceDistances())
            self.assertEqual(motion["status"], "pass")
            self.assertEqual(motion["limits"], [0, 2])

    def test_other_installed_obstacles_are_retained(self):
        self.meshes["rail"] = trimesh.creation.box([10, 10, 1]).apply_translation([0, 0, 4])
        self.plan["parts"]["rail"] = "housing"
        self.plan["assembly"].insert(1, dict(part="rail", insert=[0, 0, -1]))
        result = self.trial(**self.cut)
        for name in ("without_obstacle", "with_base"):
            self.assertEqual(result[name]["state"], "blocked")
            self.assertEqual(result[name]["obstacle"], "rail")

    def test_invalid_cuts_or_unsupported_steps(self):
        for change in ({"gap_mm": 0}, {"normal": [0, 0, 0]}, {"point_mm": [0, 0, 99]}):
            with self.assertRaises(ValueError):
                self.trial(**{**self.cut, **change})
        with self.assertRaises(ValueError):
            self.trial(normal=[0, 1, 0])
        self.plan["assembly"][1]["thread"] = {}
        with self.assertRaisesRegex(ValueError, "helical"):
            self.trial()
        self.plan["assembly"] = [dict(part="case", print_with=["key"])]
        with self.assertRaisesRegex(ValueError, "print_with"):
            self.trial()
        report = dict(checks=[dict(stage="assembly", status="fail", part="case")])
        self.assertEqual(diagnose(report, self.meshes, self.plan)["state"], "unknown")
        with self.assertRaisesRegex(ValueError, "print_with"):
            alternatives(self.meshes, self.plan, report)

    def test_dispatch_read_only_stale_and_control(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            seed = root / "seed"
            seed.mkdir()
            save(seed / "constraints.json", dict(fixed_plan={}))
            w = root / "candidate-a"
            d = w / "runs" / "build-a"
            d.mkdir(parents=True)
            (root / "current").write_text(w.name)
            session.store_design(w, "def build(part): return asset(part)", self.plan)
            save(w / "edit_region.json", self.region)
            save(d / "source.json", self.source)
            save(d / "plan.json", self.plan)
            for name, m in self.meshes.items():
                m.export(d / (name + ".stl"))
            save(w / "report.json", dict(
                directory=str(d), input_revision=revision(w),
                checks=[dict(stage="geometry", status="pass")],
                renders=[dict(part=n) for n in self.meshes],
            ))

            def call():
                return session.dispatch(root, "fabrication", "assembly_probe", {**self.args, **self.cut})

            before = session.tree(root)
            self.assertEqual(call()["closure"]["state"], "clear")
            self.assertEqual(before, session.tree(root))
            (w / "design.py").write_text("def build(part): return asset('revised')")
            with self.assertRaisesRegex(ValueError, "Stale"):
                call()
            save(seed / "constraints.json", dict(guidance="c2_only"))
            with self.assertRaisesRegex(ValueError, "C2-only"):
                call()
