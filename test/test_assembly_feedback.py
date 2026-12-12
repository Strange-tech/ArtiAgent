import unittest
import numpy as np
import manifold3d as md
from verification.refinement.assembly_feedback import (
    straight_order,
    split_screen,
    trim_section,
    obstruction,
    diagnose,
)
from verification.routes import approach
from verification.solids import SurfaceDistances


class Feedback(unittest.TestCase):
    def setUp(self):
        disk = md.CrossSection.circle(3.3, 96)
        self.tip = disk - md.CrossSection.square((9, 1.6), True)
        self.wall = md.CrossSection.square((12, 12), True) - md.CrossSection.circle(
            2.8, 96
        )

    def test_transverse_width_and_trim(self):
        r = split_screen(self.tip, self.wall)
        self.assertEqual(r["conclusion"], "translation_alone_too_wide")
        self.assertGreater(r["excess_mm"], 0.7)
        meta, relaxed, pressed = trim_section(self.tip, self.wall)
        self.assertLess((relaxed - self.tip).area(), 1e-6)
        self.assertGreater(meta["remaining_lip_mm2"], 0)
        self.assertLess(meta["remaining_lip_mm2"], meta["original_lip_mm2"])
        self.assertLess((pressed ^ self.wall.offset(0.149)).area(), 1e-6)
        self.assertEqual(len(pressed.decompose()), 2)
        self.assertIsNone(trim_section(self.tip, self.wall, 2))
        with self.assertRaises(ValueError):
            trim_section(self.tip, self.wall, 0)

    def test_no_claim_for_open_or_single(self):
        self.assertIsNone(split_screen(self.tip, md.CrossSection.square((4, 4), True)))
        self.assertIsNone(split_screen(md.CrossSection.circle(3), self.wall))
        self.assertIsNone(diagnose({"checks": []}, {}, {}))
        self.assertEqual(
            diagnose(
                {"checks": [dict(stage="assembly", status="fail")]},
                {},
                {"assembly": [{"thread": {}}]},
            )["state"],
            "unsupported_path",
        )

    def test_collision_section(self):
        bodies = {
            "pin": self.tip.extrude(1).translate([0, 0, -3]),
            "plate": self.wall.extrude(2),
        }
        row = dict(part="pin", obstacle="plate", travel_mm=3.5, insertion=[0, 0, -1])
        r = obstruction(bodies, row)
        self.assertAlmostEqual(
            r["section_overlap_mm2"], (self.tip ^ self.wall).area(), places=5
        )
        self.assertEqual(len(r["section_options"]), 3)
        self.assertIsNone(obstruction(bodies, dict(row, travel_mm=0)))

    def test_replay_order_and_budget(self):
        cube = md.Manifold.cube([1, 1, 1])
        bodies = {
            "a": cube,
            "b": cube.translate([2, 0, 0]),
            "c": cube.translate([4, 0, 0]),
        }
        steps = [
            {"part": "a"},
            {"part": "b", "insert": [1, 0, 0]},
            {"part": "c", "insert": [1, 0, 0]},
        ]
        self.assertEqual(straight_order(bodies, steps, 0)["state"], "unknown")
        r = straight_order(bodies, steps)
        self.assertEqual(r["state"], "candidate")
        installed = []
        for s in r["assembly"]:
            if installed:
                self.assertEqual(
                    approach(
                        s, -np.array(s["insert"]), installed, bodies, SurfaceDistances()
                    )["state"],
                    "clear",
                )
            installed.append(s["part"])
        self.assertCountEqual(installed, bodies)

    def test_captive(self):
        cube = md.Manifold.cube([1, 1, 1], True)
        shell = md.Manifold.cube([4, 4, 4], True) - md.Manifold.cube([3, 3, 3], True)
        r = straight_order({"a": cube, "b": shell}, [])
        self.assertEqual(r["state"], "blocked_on_tested_rays")
        self.assertEqual(r["rays"], 12)


class ThreadAccess(unittest.TestCase):
    def test_release_before_side_approach(self):
        import trimesh
        from verification.solids import solid
        from verification.thread_motion import check_thread

        # A floor prevents downward exit, a roof obstructs straight upward exit.
        # The released tip sits between these two slabs.
        floor = trimesh.creation.box([10, 10, 1])
        floor.apply_translation([0, 0, -1.1])
        roof = trimesh.creation.box([10, 10, 1])
        roof.apply_translation([0, 0, 4])
        meshes = dict(base=floor + roof, pin=trimesh.creation.box([1, 1, 1]))
        bodies = {n: solid(m) for n, m in meshes.items()}
        step = dict(
            part="pin",
            insert=[0, 0, -1],
            thread=dict(
                receiver="base", origin_mm=[0, 0, 0], lead_mm=2, turns=1, hand="right"
            ),
        )
        plan = dict(assembly=[dict(part="base"), step])

        def checked(s):
            return next(
                check_thread(
                    s,
                    ["base"],
                    dict(base="base", pin="base"),
                    meshes,
                    bodies,
                    SurfaceDistances(),
                )
            )

        initial = checked(step)
        self.assertEqual(initial["status"], "fail")
        result = diagnose(dict(checks=[initial]), meshes, plan)["access"][0]
        self.assertEqual(result["state"], "candidate")
        self.assertAlmostEqual(result["release_transform"][2][3], 2)
        proposed = result["proposed_step"]
        self.assertNotIn("route", step)
        self.assertEqual(proposed["insert"], step["insert"])
        self.assertEqual(checked(proposed)["status"], "pass")
        blocked = dict(initial, helical_findings=[dict(state="blocked")])
        result = diagnose(dict(checks=[blocked]), meshes, plan)["access"][0]
        self.assertEqual(result["state"], "unknown")
        self.assertNotIn("proposed_step", result)
