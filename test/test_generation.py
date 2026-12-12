import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

import trimesh

from generation.session import audit, call, init, work
from synthesis.parameters import bearing
from verification.mobility import mobility
from modeling.blender import executable
from modeling.visualization import html
from verification.explore import coupled, gravity, order, play
from verification.physics import trial

ROOT = Path(__file__).resolve().parents[1]
EX = ROOT / "examples/generation"


from examples.generation import fixture as example


def has_blender():
    try:
        return bool(executable())
    except FileNotFoundError:
        return False


class Research(unittest.TestCase):
    def setUp(self):
        self.src = {
            "links": {"base": {}, "arm": {}},
            "joints": example("virtual")["spec"]["joints"],
        }
        self.plan = example("design")["plan"]
        self.m = {
            "arm": trimesh.creation.box().apply_translation([5, 0, 4]),
            "base": trimesh.creation.box(),
        }

    def test_cone_line_ray_and_lineality(self):
        contacts = []
        for z in (-1, 1):
            for x, y in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                contacts.append(dict(point_mm=[x, y, z], normal=[-x, -y, 0]))
        self.assertEqual(mobility(contacts, [0, 0, 1])["status"], "fail")
        for z in (-1, 1):
            contacts.append(dict(point_mm=[0, 0, z], normal=[0, 0, -z]))
        self.assertEqual(mobility(contacts, [0, 0, 1])["status"], "pass")
        contacts.append(dict(point_mm=[1, 0, 0], normal=[0, 1, 0]))
        self.assertEqual(mobility(contacts, [0, 0, 1])["status"], "fail")
        self.assertEqual(mobility(contacts, [0, 0, 1], one_way=True)["status"], "pass")
        self.assertEqual(mobility([], [0, 0, 1])["status"], "fail")

    def test_fit_bound(self):
        b = bearing([10, 20], [0.02, 0.1], 0.01, 0.04, 90, 1)
        self.assertAlmostEqual(b["best"]["transverse_bound_mm"], 0.99)
        self.assertEqual(b["best"]["span_mm"], 20)

    def test_witness_and_unknown(self):
        args = (self.m, self.plan, self.src, "pivot", 0.5)
        w = play(*args, probes=[dict(shift_mm=[0, 0, 1])])
        self.assertEqual(w["status"], "fail")
        self.assertAlmostEqual(w["lower_bound_mm"], 1)
        self.assertEqual(play(*args, probes=[dict(angle_deg=20)])["status"], "unknown")

    def test_order_and_preview(self):
        self.assertEqual(order(self.m, self.plan)["status"], "found")
        self.assertEqual(order(self.m, self.plan, budget=0)["status"], "unknown")
        self.assertNotIn("__DATA__", html(self.m, self.plan, self.src))
        self.assertEqual(len(gravity(self.m, self.plan, self.src, 1000)["loads"]), 1)

    def test_coupled_mid_path(self):
        self.src["links"]["tip"] = {}
        self.src["joints"].append(
            dict(
                name="slide",
                parent="arm",
                child="tip",
                type="prismatic",
                origin_mm=[5, 0, 4],
                axis=[1, 0, 0],
                limits=[-2, 2],
            )
        )
        self.m["tip"] = trimesh.creation.box().apply_translation([10, 0, 4])
        self.m["base"] = trimesh.creation.box().apply_translation([10, 0, 4])
        self.plan["parts"]["tip"] = "tip"
        r = coupled(
            self.m,
            self.plan,
            self.src,
            [dict(pivot=-1, slide=-2), dict(pivot=1, slide=2)],
        )
        self.assertEqual(r["status"], "fail")
        self.assertEqual(r["findings"][0]["fraction"], 0.5)

    def test_guard(self):
        from modeling.sandbox import inspect_design

        for expr in ["import os", "open('x')", "import subprocess", "eval('1')"]:
            with self.assertRaises(ValueError):
                inspect_design(expr + "\ndef build(part):return None")
        with tempfile.TemporaryDirectory() as d:
            root = Path(d) / "session"
            anchor = init(root)["anchor"]
            with self.assertRaises(ValueError):
                call(root, anchor, "shell", {})
            self.assertTrue(audit(root))
            (root / "seed/extra").write_text("changed")
            with self.assertRaisesRegex(ValueError, "Frozen"):
                call(root, anchor, "author", {})
            f = root / "audit.jsonl"
            f.write_text(f.read_text().replace("shell", "other"))
            with self.assertRaisesRegex(ValueError, "audit"):
                audit(root)

    @unittest.skipUnless(has_blender(), "Blender unavailable")
    def test_independent_rebuild_and_escape(self):
        with tempfile.TemporaryDirectory() as d:
            v = Path(d) / "v"
            w = Path(d) / "w"
            prepared = call(v, init(v)["anchor"], "author", example("virtual"))[
                "result"
            ]["prepared"]
            a = init(w, Path(prepared), example("contract"))["anchor"]
            bad = example("design")
            bad["plan"]["min_wall_mm"] = 0.001
            with self.assertRaises(ValueError):
                call(w, a, "submit", bad)
            call(w, a, "submit", example("design"))
            old = work(w)
            (old / "source.json").write_text("{}")
            (old / "report.json").write_text('{"status":"success"}')
            r = call(w, a, "verify", {})["result"]
            self.assertNotEqual(work(w), old)
            self.assertEqual(r["status"], "failure", r)
            rows = {x["stage"]: x for x in r["diagnostics"]}
            self.assertEqual(rows["coupled"]["status"], "pass")
            self.assertEqual(rows["play"]["lower_bound_mm"], 16.0)
            self.assertTrue(Path(call(w, a, "preview", {})["result"]["view"]).exists())
            from generation.session import review

            self.assertTrue(review(w, a, audit(w))["current_verification"])
            with self.assertRaises(ValueError):
                review(w, a, "truncated")
            (Path(r["report"]).parent / "arm.stl").write_bytes(b"changed")
            self.assertFalse(review(w, a)["current_verification"])

    def test_planar_patch_and_gap(self):
        from verification.contact import contacts

        self.m["arm"] = trimesh.creation.box().apply_translation([0, 0, 1])
        result = contacts(self.m, self.plan, self.src, "pivot", ["arm"])
        self.assertGreaterEqual(result["contact_count"], 4)
        self.assertEqual(result["status"], "unknown")
        self.m["arm"].apply_translation([0, 0, 0.1])
        self.assertEqual(
            contacts(self.m, self.plan, self.src, "pivot", ["arm"])["contact_count"], 0
        )

    def test_launch_boundary(self):
        from generation.launch import command

        cmd = command(ROOT, "test", ROOT, "test")
        self.assertIn("read-only", cmd)
        self.assertIn("--ignore-user-config", cmd)
        self.assertIn("shell_tool", cmd)
        self.assertIn("multi_agent", cmd)
        self.assertIn('web_search="disabled"', cmd)
        self.assertNotIn("--dangerously-bypass-approvals-and-sandbox", cmd)

    @unittest.skipUnless(has_blender(), "Blender unavailable")
    def test_grid_rechecks_assembly(self):
        # Fusing a large head blocks axial escape but also blocks installation.
        with tempfile.TemporaryDirectory() as d:
            v = Path(d) / "v"
            w = Path(d) / "w"
            prepared = call(v, init(v)["anchor"], "author", example("virtual"))[
                "result"
            ]["prepared"]
            a = init(w, Path(prepared), example("contract"))["anchor"]
            call(w, a, "submit", example("design"))
            from verification.refinement.constraint_analysis import apply_box

            # One width changes the square head from passable to obstructing.
            template = apply_box(
                example("design")["design"],
                dict(
                    part="base",
                    kind="add",
                    box_mm=[[-3.123, -3.123, 14], [3.123, 3.123, 16]],
                ),
            ).replace("6.246", "@d@")
            r = call(w, a, "optimize", dict(template=template, grid={"d": [5, 13]}))[
                "result"
            ]
            self.assertEqual(len(r["trials"]), 2)
            rows = [
                {x["stage"]: x for x in trial["diagnostics"]} for trial in r["trials"]
            ]
            self.assertEqual(rows[0]["play"]["status"], "fail")
            self.assertEqual(rows[1]["assembly"]["status"], "fail")
            self.assertEqual(rows[1]["play"]["status"], "unknown")
            self.assertTrue(
                all(t["automatic_checks"] == "blocked" for t in r["trials"])
            )

    def test_contact_trial(self):
        import importlib.util

        if not (
            os.getenv("ARTIAGENT_MUJOCO_PYTHON")
            or (
                Path(sys.executable).resolve().parents[2] / "mujoco/bin/python"
            ).exists()
            or importlib.util.find_spec("mujoco")
        ):
            self.skipTest("Optional MuJoCo unavailable")
        r = trial(json.loads((ROOT / "examples/fabrication/contact.json").read_text()))
        self.assertTrue(r["contacts"])
        self.assertGreater(r["peak_translation_mm"]["slider"], 1)
        self.assertEqual(r["peak_translation_mm"]["table"], 0)
