import copy
import tempfile
import unittest
from pathlib import Path
import numpy as np
import trimesh

from verification.contract import freeze, validate, support
from verification.independent import audit, combine, data, save, verified
from verification.finite_motion.objective import ideal, metric, slider_error


class ObjectiveTests(unittest.TestCase):
    pts = [[0, 0, 0], [1, 0, 0], [0, 1, 0]]

    def test_slide_and_stops(self):
        c = dict(type="prismatic", landmarks_mm=self.pts, axis=[2, 0, 0], allowed=None)
        T = ideal(c, 8)
        self.assertLess(metric(c, T)["upper_mm"], 1e-6)
        T[1, 3] = 4
        self.assertAlmostEqual(metric(c, T)["lower_mm"], 4, places=5)
        c["allowed"] = [0, 5]
        self.assertAlmostEqual(metric(c, T)["upper_mm"], 5, places=5)

    def test_slider_common_displacement(self):
        t = np.diag([-1.0, -1.0, 1.0, 1.0])
        pts = [[-2, 0, 0], [2, 0, 0], [0, 0, 1]]
        r = slider_error(pts, [1, 0, 0], t)
        self.assertAlmostEqual(r["upper_mm"], 4, places=5)
        self.assertAlmostEqual(r["shared_parameter"], 0, places=5)
        with self.assertRaises(ValueError):
            slider_error(pts, [1, 0, 0], np.diag([-1.0, 1.0, 1.0, 1.0]))

    def test_status(self):
        self.assertEqual(combine(["not_run", "pass"]), "unknown")
        self.assertEqual(combine(["not_applicable", "pass"]), "pass")
        self.assertEqual(combine(["measured"]), "not_applicable")
        self.assertEqual(combine(["measured", "pass"]), "pass")
        self.assertEqual(combine(["measured", "fail"]), "fail")
        self.assertEqual(combine(["fail", "unknown"]), "fail")
        self.assertIsNone(verified(dict(witness=dict(replay=dict(status="unknown")))))

    def test_frozen_slider_end_to_end(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root / "inputs").mkdir()
            mesh = trimesh.creation.box()
            mesh.export(root / "inputs/m.stl")
            mesh.export(root / "lid.stl")
            mesh.copy().apply_translation([0, 30, 0]).export(root / "body.stl")
            source = dict(
                links={"tray": dict(visuals=[dict(module="m")]), "base": {}},
                joints=[
                    dict(
                        name="slide",
                        type="prismatic",
                        parent="base",
                        child="tray",
                        axis=[1, 0, 0],
                        origin_mm=[0, 0, 0],
                        limits=[0, 3],
                    )
                ],
            )
            save(root / "source.json", source)
            save(root / "plan.json", dict(parts={"lid": "tray", "body": "base"}))
            frozen = freeze(root, seeds=[3], attempts=20, budget=400)
            corrupt = copy.deepcopy(frozen)
            corrupt["targets"][0]["tolerance_mm"] = 100
            with self.assertRaises(ValueError):
                validate(corrupt, source)
            self.assertEqual(
                support(
                    {"lid": mesh.copy().apply_translation([0, 4, 0])},
                    {"lid": "tray"},
                    frozen["targets"][0],
                )["status"],
                "unknown",
            )
            out = root / "out"
            result = audit(root, root, out, frozen=frozen)
            row = result["joints"][0]
            self.assertIsNone(row["reference_mm"])
            self.assertGreater(row["fixed_mm"], 1.)
            self.assertEqual((row["fixed_play"], row["play"]), ("measured", "measured"))
            replay = data(out / row["fixed_play_path"])["fixed_group"]
            self.assertEqual(replay["status"], "measured")
            self.assertIsNone(replay["stats"]["first_observed_exceedance"])
            self.assertIsNone(replay["witness"]["crossing"])
            self.assertEqual(verified(replay), row["fixed_mm"])
            explicit = audit(root, root, root / "explicit", seeds=[3], attempts=20,
                             budget=400, tolerance_mm=0.5, gallery=False)
            self.assertEqual(explicit["joints"][0]["fixed_play"], "fail")
            self.assertTrue((out / "index.html").exists())
            html = (out / "index.html").read_text(encoding="utf-8")
            self.assertNotIn("/*DATA*/", html)
            self.assertIn("当前模型", html)
            self.assertFalse(result["print_ready"])
            self.assertEqual(
                data(out / "contexts.json")[0]["target"]["type"], "prismatic"
            )

    def test_matching_bound_only(self):
        from verification.independent import fixed_verdict

        c = dict(
            type="revolute",
            joint="hinge",
            moving=["b"],
            fixed=["a"],
            landmarks_mm=self.pts,
            allowed=[-3.0, 3.0],
            tolerance_mm=1.0,
        )
        bound = dict(
            stage="bound",
            joint="hinge",
            moving=["b"],
            fixed=["a"],
            landmarks_mm=self.pts,
            allowed_rad=c["allowed"],
            global_upper_mm=0.5,
        )

        def status(b, x=0.2):
            return fixed_verdict(c, dict(fixed_mm=x), c, [b], {})["status"]

        self.assertEqual(status(bound), "pass")
        self.assertEqual(status(dict(bound, allowed_rad=[-4.0, 4.0])), "unknown")
        self.assertEqual(status(dict(bound, moving=["another"])), "unknown")
        self.assertEqual(status(bound, 1.2), "unknown")
        self.assertEqual(status(dict(bound, global_upper_mm=2.0), 1.2), "fail")
        c["tolerance_mm"] = None
        self.assertEqual(status(bound), "measured")
        self.assertEqual(status(bound, 1.2), "unknown")  # contradictory evidence
        self.assertEqual(status({}, 1.2), "measured")
        self.assertEqual(status({}, None), "unknown")
