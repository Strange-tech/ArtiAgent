import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from modeling.export import save
from synthesis.edit_region import adapt
from verification.fixed import check_fixed, groups
from verification.preflight import screen
from verification.preservation import preservation
from verification.routes import approach, replay
from verification.solids import SurfaceDistances, solid


def box(x=0, y=0, size=1):
    return trimesh.creation.box(extents=[size] * 3).apply_translation([x, y, 0])


class P1(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.w = Path(tmp.name)
        (self.w / "inputs").mkdir()
        self.src = dict(
            digest="test",
            links={n: dict(module=n, visuals=[dict(module=n)]) for n in "ab"},
            joints=[
                dict(
                    name="j",
                    parent="a",
                    child="b",
                    type="fixed",
                    origin_mm=[0, 0, 0],
                    axis=[1, 0, 0],
                    limits=[0, 0],
                )
            ],
        )
        save(self.w / "source.json", self.src)
        save(self.w / "edit_region.json", dict(boxes_mm=[]))
        box(-2, size=4).export(self.w / "inputs/a.stl")
        box(2, size=4).export(self.w / "inputs/b.stl")

    def test_fixed(self):
        reg = adapt(self.w, bridge_mm=1)
        self.assertIn("a", reg["link_boxes_mm"])
        plan = dict(parts={"one": "a"}, fused={"b": "one"})
        self.assertEqual(groups(self.src, plan), {"a": ["a", "b"]})
        merged = trimesh.creation.box(extents=[8, 4, 4])
        self.assertEqual(
            check_fixed(self.w, self.src, plan, {"one": merged})[0]["status"], "pass"
        )
        self.assertEqual(
            preservation(self.w, {"one": merged}, plan, self.src, reg)[0]["status"],
            "pass",
        )
        broken = trimesh.util.concatenate([box(-2), box(2)])
        self.assertEqual(
            check_fixed(self.w, self.src, plan, {"one": broken})[0]["status"], "fail"
        )
        self.assertEqual(check_fixed(self.w, self.src, {}, {})[0]["status"], "unknown")
        self.src["joints"][0]["type"] = "revolute"
        with self.assertRaises(ValueError):
            groups(self.src, plan)

    def test_adapt_in_rest_coordinates(self):
        self.src["joints"][0].update(type="prismatic", limits=[-4, 0])
        save(self.w / "source.json", self.src)
        box(0, size=1).export(self.w / "inputs/b.stl")
        box(-2, size=1).export(self.w / "inputs/a.stl")
        self.assertTrue(screen(self.w)["protected_conflicts"])
        # An entire small body would have to be opened. The cap must block this.
        reg = adapt(self.w)
        self.assertFalse(reg["link_boxes_mm"])
        self.assertTrue(screen(self.w)["protected_conflicts"])
        with self.assertRaises(ValueError):
            adapt(self.w)

    def test_local_extension_and_original(self):
        self.src["joints"][0].update(type="prismatic", limits=[-0.2, 0])
        save(self.w / "source.json", self.src)
        box(0, size=10).export(self.w / "inputs/a.stl")
        box(5.2, size=1).export(self.w / "inputs/b.stl")
        self.assertTrue(screen(self.w)["protected_conflicts"])
        reg = adapt(self.w)
        self.assertEqual(set(reg["link_boxes_mm"]), {"a"})
        self.assertFalse(screen(self.w)["protected_conflicts"])
        self.assertEqual(
            json.loads((self.w / "original_region.json").read_text()), dict(boxes_mm=[])
        )

    def test_rotation_midpoint_and_exit(self):
        s = dict(a=solid(box(3)), b=solid(box(0, 3)))
        route = dict(
            segments=[dict(axis=[0, 0, 1], pivot_mm=[0, 0, 0], angle_deg=180)],
            exit=[1, 0, 0],
        )
        self.assertEqual(
            replay("a", route, ["b"], s, SurfaceDistances())["state"], "blocked"
        )
        route["segments"][0]["angle_deg"] = -180
        self.assertEqual(
            replay("a", route, ["b"], s, SurfaceDistances())["state"], "clear"
        )
        route["segments"] = []
        route["exit"] = [-1, 1, 0]
        self.assertEqual(
            replay("a", route, ["b"], s, SurfaceDistances())["state"], "blocked"
        )

    def test_turn_after_translation(self):
        # Four surrounding walls prevent immediate lateral extraction.
        s = {"a": solid(box()), "stop": solid(box(5))}
        for i, p in enumerate(
            [[0, 1.3, 0], [0, -1.3, 0], [0, 0, 1.3], [0, 0, -1.3], [-1.3, 0, 0]]
        ):
            s[str(i)] = solid(box().apply_translation(p))
        others = sorted(set(s) - {"a"})
        result = approach(
            dict(part="a", auto_route=True), [1, 0, 0], others, s, SurfaceDistances()
        )
        self.assertEqual(result["direct"]["state"], "blocked")
        self.assertEqual(result["state"], "clear")
        self.assertTrue(result["route"]["segments"])
        self.assertEqual(
            replay("a", result["route"], others, s, SurfaceDistances())["state"],
            "clear",
        )

    def test_full_compile_dual_region_and_fixed(self):
        from modeling.blender import executable
        from synthesis.source import SOURCE_BUILD
        from verification.compiler import compile_design

        try:
            executable()
        except FileNotFoundError:
            self.skipTest("Blender unavailable")
        save(
            self.w / "plan.json",
            dict(
                parts={"combined": "a"},
                fused={"b": "combined"},
                assembly=[dict(part="combined")],
                min_wall_mm=1,
            ),
        )
        adapt(self.w, bridge_mm=1)
        fixed = json.loads((self.w / "region_policy.json").read_text())["fixed"][0]
        self.assertEqual(fixed["child_assets"], ["b"])
        self.assertTrue(
            (self.w / "inputs" / (fixed["bridge_asset"] + ".stl")).is_file()
        )
        visuals = {"combined": ["a", fixed["bridge_asset"], *fixed["child_assets"]]}
        (self.w / "design.py").write_text(
            "VISUALS = " + repr(visuals) + "\n" + SOURCE_BUILD
        )
        for expanded in (True, False):
            if not expanded:
                save(self.w / "edit_region.json", dict(boxes_mm=[]))
            r = compile_design(self.w, full=True)
            self.assertFalse(
                [x for x in r["checks"] if "error" in x], str(r["checks"])[:1200]
            )
            progress = json.loads((Path(r["directory"]) / "progress.json").read_text())
            stages = [step["stage"] for step in progress["transitions"]]
            self.assertEqual(progress["stage"], "finished/" + r["status"])
            self.assertIn("assembly/1-of-1/combined", stages)
            self.assertIn("original_preservation", stages)
            self.assertIn("plate_layout", stages)
            self.assertTrue(r["original_region_preservation"])
            self.assertTrue(
                any(
                    x["stage"] == "fixed_joint" and x["status"] == "pass"
                    for x in r["checks"]
                )
            )
            self.assertTrue(any(x["stage"] == "print_export" for x in r["checks"]))

    def test_bridge_covers_whole_line_contact(self):
        from synthesis.edit_region import bridge

        a = trimesh.creation.box(extents=[8, 8, 18]).apply_translation([-4, 4, 0])
        b = trimesh.creation.box(extents=[8, 8, 14]).apply_translation([4, -4, 0])
        low, high = bridge(solid(a), solid(b), [], np.zeros(3), 5)
        self.assertLess(low[2], -7)
        self.assertGreater(high[2], 7)

    def test_order_deadline_is_unknown(self):
        from verification.explore import order

        result = order(
            {"a": box(), "b": box(4)}, dict(parts={"a": "x", "b": "y"}), time_limit_s=0
        )
        self.assertEqual(result["status"], "unknown")
        self.assertTrue(result["time_limit_reached"])
        self.assertIsNone(result["assembly"])

    def test_order_cache_separates_directions_and_replays(self):
        from verification.assemblability import check_assembly
        from verification.explore import order

        meshes = {"a": box(), "b": box(4)}
        plan = dict(parts={"a": "x", "b": "y"})
        result = order(
            meshes,
            plan,
            directions=[[-1, 0, 0], [-1, 0, 0], [1, 0, 0]],
            multi_stage=False,
        )
        self.assertEqual(result["status"], "found")
        self.assertGreater(result["cached_paths"], 0)
        self.assertEqual(result["assembly"][-1]["insert"], [1, 0, 0])
        plan["assembly"] = result["assembly"]
        rows = check_assembly(
            meshes, plan, {k: solid(v) for k, v in meshes.items()}, SurfaceDistances()
        )
        self.assertEqual(
            [(r["stage"], r["status"]) for r in rows],
            [("assembly", "pass")],  # Operational evidence is resolved by the compiler.
        )
