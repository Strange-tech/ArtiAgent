import copy
import json
import unittest
from types import SimpleNamespace

import manifold3d as md
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation
from generation.control import check
from verification.refinement.priority import decision, protected_losses, score, advice
from verification.range_witnesses import witnesses, replay
from synthesis.travel import arc_bounds, plan_limits


class TravelDesign(unittest.TestCase):
    def test_sector_extrema_on_oblique_axis(self):
        frame = np.eye(4)
        frame[:3, :3] = Rotation.from_euler("xyz", [0.4, -0.7, 1.2]).as_matrix()
        frame[:3, 3] = [7, 3, -5]
        box = arc_bounds(frame, [3, 6], [4.7, 9.4], [-1, 2])
        pts = np.array(
            [
                [r * np.cos(t), r * np.sin(t), z]
                for r in (3, 6)
                for z in (-1, 2)
                for t in np.linspace(4.7, 9.4, 2001)
            ]
        )
        pts = pts @ frame[:3, :3].T + frame[:3, 3]
        np.testing.assert_allclose(box, [pts.min(0), pts.max(0)], atol=1e-5)

    def scene(self, kind):
        return SimpleNamespace(
            joint=dict(type=kind, parent="a", child="b", limits=[-0.45, 1.1]),
            local_to_world=np.eye(4),
            invalid_links={},
            region={"boxes_mm": [[[-12] * 3, [12] * 3]]},
            bodies={k: md.Manifold.cube([8] * 3, center=True) for k in ["a", "b"]},
        )

    def test_asymmetric_sector_uses_tab_edges(self):
        p = plan_limits(
            self.scene("revolute"),
            dict(mode="bounded", tolerance=[0.04, 0.08]),
            1.0,
            0.15,
        )
        json.dumps(p, allow_nan=False)
        t = p["candidates"][0]
        np.testing.assert_allclose(
            np.radians(np.subtract(t["fixed_contact_faces_deg"], t["rest_tab_deg"])),
            [-0.47, 1.14],
        )

    def test_slide_and_no_room(self):
        d = self.scene("prismatic")
        policy = dict(mode="bounded", tolerance=[0.1, 0.5])
        t = plan_limits(d, policy, 1.0, 0.15)["candidates"][0]
        np.testing.assert_allclose(
            np.subtract(t["fixed_contact_faces_z_mm"], t["rest_tab_z_mm"]), [-0.5, 1.35]
        )
        d.region = {"boxes_mm": [[[0] * 3, [1] * 3]]}
        self.assertEqual(plan_limits(d, policy, 1.0, 0.15)["candidates"], [])

    def test_no_stops_for_free_or_coverage_only(self):
        for mode in ["continuous", "coverage_only"]:
            p = plan_limits(
                self.scene("continuous" if mode == "continuous" else "revolute"),
                dict(mode=mode, tolerance=[0.0, 0.0]),
                1.0,
                0.15,
            )
            self.assertFalse(p["candidates"])

    def test_control_blocks_recommendations(self):
        for op in (
            "joint_analysis",
            "repair",
            "apply_stop",
            "stop_candidates",
            "compare_design",
            "optimize",
        ):
            with self.assertRaises(ValueError):
                check(op, {})
        with self.assertRaises(ValueError):
            check("query", dict(op="available_space"))
        check("query", dict(op="section"))
        check("verify", {})


def report():
    return dict(
        renders=[{}],
        appearance=dict(silhouette_pct=1.0, worst_view_pct=2.0, solid_xor_pct=4.0),
        checks=[
            dict(stage="geometry", status="pass"),
            dict(stage="motion", joint="j", status="pass"),
            dict(
                stage="motion_range",
                joint="j",
                unit="mm",
                mode="bounded",
                required=[-1, 1],
                tolerance=[0.2, 0.2],
                status="fail",
                coverage="pass",
                lower=dict(status="pass", tolerance=0.2, limit=-1, blocked_extra=0.15),
                upper=dict(
                    status="fail",
                    tolerance=0.2,
                    limit=1,
                    clear_extra=1.0,
                    replay=[0, 1, 2],
                ),
            ),
        ],
    )


class MotionFirst(unittest.TestCase):
    def test_no_trade_of_left_for_right(self):
        a = report()
        b = copy.deepcopy(a)
        b["checks"][2]["lower"]["status"] = "fail"
        b["checks"][2]["upper"]["status"] = "pass"
        self.assertIn("j/lower", protected_losses(a, b))
        self.assertEqual(decision(a, b)["choice"], "keep")

    def test_travel_beats_minor_failures(self):
        a, b = report(), report()
        a["checks"].extend([dict(stage="print_export", status="fail")] * 12)
        b["checks"][1]["status"] = "fail"
        b["checks"][2]["coverage"] = "fail"
        self.assertLess(score(a), score(b))
        self.assertEqual(advice(b)[0]["action"], "restore_full_travel")
        self.assertEqual(decision(a, b)["choice"], "keep")

    def test_bypass_not_hidden_by_nominal_stop(self):
        a, b = report(), report()
        b["checks"][2]["escape"] = {"lower": dict(status="fail", path=[{}])}
        self.assertIn("j/lower", protected_losses(a, b))
        self.assertEqual(advice(b)[0]["action"], "prevent_bypass")

    def test_large_outline_trade_needs_review(self):
        a, b = report(), report()
        b["checks"][2]["upper"]["status"] = "pass"
        b["appearance"]["worst_view_pct"] = 38.0
        self.assertEqual(decision(a, b)["choice"], "review")

    def test_replay_old_translation_against_new_stop(self):
        src = dict(
            joints=[
                dict(
                    name="j",
                    parent="base",
                    child="moving",
                    type="prismatic",
                    axis=[1, 0, 0],
                    origin_mm=[0, 0, 0],
                )
            ]
        )
        plan = dict(parts={"part": "moving", "stop": "base"})
        m = {k: trimesh.creation.box([1.0, 1.0, 1.0]) for k in plan["parts"]}
        m["stop"].apply_translation([5, 0, 0])
        paths = list(witnesses(report(), src))
        self.assertEqual(len(paths), 1)
        self.assertEqual(replay(m, plan, src, paths * 2)[0]["status"], "clear")
        m["stop"].apply_translation([-2.9, 0, 0])
        self.assertEqual(replay(m, plan, src, paths)[0]["status"], "blocked")


class RepairTests(unittest.TestCase):
    def test_tiny_change_allowed_only_with_primary_gain(self):
        a, b = report(), report()
        b["appearance"]["silhouette_pct"] += 0.01
        self.assertEqual(decision(a, b)["choice"], "review")
        b["checks"][2]["upper"].update(status="pass", blocked_extra=0.1)
        self.assertEqual(decision(a, b)["choice"], "advance")

    def test_surviving_path_overrides_apparent_stop(self):
        b = report()
        b["refinement"] = {
            "prior_paths": [
                dict(joint="j", side="lower", status="clear", kind="detour")
            ]
        }
        self.assertEqual(advice(b)[0]["action"], "block_surviving_path")
        self.assertIn("j/lower", protected_losses(report(), b))

    def test_partial_assembly_regression(self):
        a = report()
        a["checks"] += [
            dict(stage="assembly", part="head", status="pass"),
            dict(stage="assembly", part="pin", status="fail"),
        ]
        b = copy.deepcopy(a)
        b["checks"][-2]["status"] = "fail"
        self.assertIn("assembly/previous_pass", protected_losses(a, b))

    def test_changed_base_or_split_needs_review(self):
        a, b = report(), report()
        a["checks"].append(dict(stage="assembly", part="shell", status="pass"))
        b["checks"].extend(
            dict(stage="assembly", part=n, status="pass") for n in ["key", "cover"]
        )
        self.assertEqual(decision(a, b)["choice"], "review")
        b["checks"][-1]["status"] = "fail"
        self.assertEqual(decision(a, b)["choice"], "keep")
        self.assertTrue(any("assembly_probe" in x.get("hint", "") for x in advice(b)))

    def test_entry_tracks_actual_order(self):
        from verification.refinement.sector_stop import withdrawal

        f = np.eye(4)
        p = {"assembly": [{"part": "a"}, {"part": "b", "insert": [0, 0, -2]}]}
        np.testing.assert_allclose(withdrawal(p, "a", "b", f), [0, 0, 1])
        np.testing.assert_allclose(withdrawal(p, "b", "a", f), [0, 0, -1])
        p["assembly"][1]["thread"] = {}
        self.assertIsNone(withdrawal(p, "a", "b", f))

    def test_channel_includes_swept_tab_and_is_closed(self):
        from verification.refinement.sector_stop import body, cutter

        t = dict(radial=[4.0, 5.0], angles=[-0.1, 0.1], heights=[0.0, 1.0])
        s = dict(radial=[3.8, 5.2], angles=[-0.5, 0.6], heights=[-0.2, 1.2])
        b = body(np.eye(4), t)
        c = cutter(dict(tab=t, slot=s, entry_shift_mm=[3.0, 0, 0], entry_gap_mm=0.15))
        self.assertEqual(c.status(), md.Error.NoError)
        self.assertGreater(b.volume(), 0)
        for x in [0.0, 1.5, 3.0]:
            self.assertAlmostEqual((b.translate([x, 0, 0]) - c).volume(), 0, places=6)


class ControlIntegration(unittest.TestCase):
    def test_session_exposes_checks_without_synthesis_or_refinement(self):
        from generation.session import init, call
        from examples.generation import fixture as example
        import tempfile
        from pathlib import Path

        with tempfile.TemporaryDirectory() as d:
            v = Path(d) / "v"
            root = Path(d) / "physical"
            a = init(v)["anchor"]
            src = Path(call(v, a, "author", example("virtual"))["result"]["prepared"])
            contract = dict(example("contract"), guidance="c2_only", compile_limit=1)
            anchor = init(root, src, contract)["anchor"]
            self.assertNotIn("synthesis", call(root, anchor, "manual", {})["result"])
            self.assertIsNone(call(root, anchor, "inputs", {})["result"]["synthesis"])
            for op in (
                "joint_analysis",
                "sector_candidates",
                "apply_stop",
                "compare_design",
            ):
                with self.assertRaises(ValueError):
                    call(root, anchor, op, {})
            call(root, anchor, "submit", example("design"))
            out = call(root, anchor, "compile", {})["result"]
            self.assertIn("travel", out)
            self.assertIn("appearance", out)
            self.assertIn("draft_detours", out)
            self.assertNotIn("score", out)
            self.assertNotIn("refinement", out)
            self.assertEqual(out["source_replay"]["state"], "withheld")
            with self.assertRaises(ValueError):
                call(root, anchor, "compile", {})
