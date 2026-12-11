"""Regression checks for independent finite-motion search."""
import json
import unittest

import numpy as np
import trimesh

from verification.finite_motion.multi_paths import MultiScene
from verification.finite_motion.new_search import search, simplify
from verification.finite_motion.ns_edges import Segment, first_crossing
from verification.finite_motion.ns_proposals import project
from verification.finite_motion.paths import edge


def fixture():
    c = dict(
        joint="slide", type="prismatic", origin_mm=[0, 0, 0], axis=[1, 0, 0],
        required=[0, 2], allowed=None, tolerance_mm=.5,
        landmarks_mm=[[0, 0, 0], [0, 1, 0], [0, 0, 1]],
        moving=["head"], fixed=["base", "pin"], connectors=["pin"],
    )
    meshes = {
        k: trimesh.creation.box().apply_translation([0, y, 0])
        for k, y in (("head", 0), ("base", 40), ("pin", -40))
    }
    return c, meshes


class IndependentSearch(unittest.TestCase):
    def test_peak_and_crossing_inside_edge(self):
        c, meshes = fixture()
        scene = MultiScene(meshes, ["head"], [0, 0, 0], 400)
        # A complete turn returns to exactly the same pose.
        s = {"child": edge([2*np.pi, 0, 0], [0, 0, 0])}
        seg = Segment(c, np.eye(4), s)
        result = seg.peak()
        self.assertAlmostEqual(result["t"], .5)
        self.assertAlmostEqual(result["error"]["lower_mm"], 2., places=5)
        self.assertGreaterEqual(result["edge_upper_mm"], 2.-1e-8)
        bracket = first_crossing(c, scene, [s])
        actual = np.arcsin(.25)/np.pi
        self.assertLessEqual(bracket["safe_until"], actual)
        self.assertGreaterEqual(bracket["first_observed"]["time"], actual)

    def test_joint_projection(self):
        contacts = [
            dict(groups=["child", "fixed"], moving_mm=[0]*3, fixed_mm=[0]*3,
                 normal=n, gap_mm=.1)
            for n in np.eye(3)[:2]
        ]
        step = {"child": edge([0]*3, [-1, -1, 1])}
        projected, count = project({"child": np.eye(4)}, step, contacts, np.zeros(3), 1.)
        self.assertEqual(count, 2)
        np.testing.assert_allclose(projected["child"]["shift_mm"], [-.08, -.08, 1])

    def test_shortcut(self):
        c, meshes = fixture()
        scene = MultiScene(meshes, c["moving"], c["origin_mm"], 400)
        s = {"child": edge([0]*3, [0, 1, 0])}
        path, _ = simplify(scene, [s, s, s])
        self.assertEqual(len(path), 1)
        self.assertEqual(scene.recheck(path)["status"], "clear")

    def test_budget_replay_and_free_connector(self):
        c, meshes = fixture()
        c["paired_budget"] = True
        args = dict(seed=42, attempts=50, budget=1800)
        r = search(meshes, c, **args)
        json.dumps(r, allow_nan=False)
        self.assertEqual(r["status"], "fail")
        self.assertEqual(r["replay"]["status"], "clear")
        self.assertLessEqual(r["stats"]["distance_queries"], args["budget"])
        self.assertLessEqual(r["stats"]["attempts"], args["attempts"])
        self.assertGreater(len(r["coverage"]["anchor_parameters"]), 2)
        self.assertGreater(r["scopes"][1]["stats"]["counts"]["coupled"], 0)
        other = search(meshes, dict(c, connectors=[]), **args)
        self.assertEqual(other["fixed_group"], r["fixed_group"])

    def test_no_certification_from_exhaustion(self):
        c, meshes = fixture()
        r = search(meshes, c, budget=1, attempts=1)
        self.assertEqual(r["status"], "unknown")
        self.assertIsNone(r["global_upper_mm"])

    def test_rest_penetration(self):
        c, meshes = fixture()
        meshes["base"] = meshes["head"].copy()
        r = search(meshes, dict(c, nominal_clear=True), budget=100, attempts=10)
        self.assertEqual(r["status"], "unknown")
        self.assertEqual(r["reason"], "invalid_rest")
        self.assertIsNone(r["witness"])
