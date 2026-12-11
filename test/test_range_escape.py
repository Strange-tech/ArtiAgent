"""Continuous detours must replay from rest before they can refute a stop."""

import json
import math
import unittest
from unittest.mock import patch

import numpy as np
import trimesh

from verification.finite_motion.multi_paths import MultiScene
from verification.finite_motion.paths import edge
from verification.range_escape import path_travel, search_escape
from verification.solids import SurfaceDistances, solid


def box(center, size):
    return trimesh.creation.box(size).apply_translation(center)


def fixture(hinge=False, wall=False):
    kind = "revolute" if hinge else "prismatic"
    axis = [0, 0, 1] if hinge else [1, 0, 0]
    limit = 0.2 if hinge else 1.0
    joint = dict(name="test", parent="base", child="arm", type=kind,
                 origin_mm=[0, 0, 0], axis=axis, limits=[-limit, limit])
    if hinge:
        meshes = {"child": box([2, 0, 0], [.2, .2, .1])}
        for sign in (-1, 1):
            meshes[str(sign)] = box([2*math.cos(.35), sign*2*math.sin(.35), 0],
                                    [.2, .2, .1])
    else:
        meshes = {"child": box([0, 0, 0], [1, .25, .25])}
        width = 50 if wall else .25
        for sign in (-1, 1):
            meshes[str(sign)] = box([sign*1.60, 0, 0], [.10, width, width])
    nominal = dict(coverage="pass", unit="rad" if hinge else "mm",
                   lower=dict(status="pass", limit=-limit, tolerance=.1),
                   upper=dict(status="pass", limit=limit, tolerance=.1))
    owners = {k: ("arm" if k == "child" else "base") for k in meshes}
    return dict(meshes=meshes, owners=owners, source={"joints": [joint]},
                bodies={k: solid(v) for k, v in meshes.items()},
                distances=SurfaceDistances(), joint=joint, nominal=nominal)


class RangeEscapeTest(unittest.TestCase):
    def test_checked_detours_bypass_both_stops(self):
        for hinge in (False, True):
            with self.subTest(hinge=hinge):
                case = fixture(hinge)
                result = search_escape(**case, budget=20)
                json.dumps(result, allow_nan=False)
                self.assertEqual(result["status"], "fail")
                self.assertLessEqual(result["stats"]["attempts"], 20)
                self.assertLessEqual(result["stats"]["distance_queries"], 20*128)
                scene = MultiScene(case["meshes"], result["moving"], [0]*3, 1)
                for side in ("lower", "upper"):
                    row = result[side]
                    self.assertEqual(row["status"], "fail")
                    self.assertGreater(row["extra"], row["tolerance"])
                    self.assertEqual(scene.recheck(row["path"])["status"], "clear")
                    # Repeating only the nominal motion to that same coordinate
                    # hits the original stop, even if the endpoint itself clears.
                    v = row["travel"] * np.asarray(case["joint"]["axis"])
                    direct = edge(v, [0]*3) if hinge else edge([0]*3, v)
                    self.assertNotEqual(scene.recheck([{"child": direct}])["status"], "clear")

    def test_no_global_pass_when_path_missing_or_replay_rejected(self):
        self.assertEqual(search_escape(**fixture(wall=True), budget=30)["status"], "unknown")
        self.assertEqual(search_escape(**fixture(), budget=0)["status"], "unknown")
        with patch.object(MultiScene, "recheck", return_value={"status": "unknown"}):
            result = search_escape(**fixture(), budget=12)
            self.assertGreater(result["stats"]["replays"], 0)
            self.assertEqual(result["status"], "unknown")

    def test_skip_existing_failure_and_continuous(self):
        case = fixture()
        case["nominal"]["lower"]["status"] = "fail"
        result = search_escape(**case)
        self.assertEqual(result["lower"]["reason"], "already_witnessed")
        self.assertEqual(result["upper"]["status"], "fail")
        case["joint"]["type"] = "continuous"
        self.assertEqual(search_escape(**case)["status"], "not_applicable")

    def test_invalid_start_cannot_supply_a_path(self):
        case = fixture()
        case["meshes"]["1"] = case["meshes"]["child"].copy()
        case["bodies"]["1"] = solid(case["meshes"]["1"])
        result = search_escape(**case)
        self.assertEqual(result["status"], "unknown")
        self.assertEqual(result["reason"], "invalid_rest")

    def test_unwrapped_twist_and_slider_projection(self):
        j = dict(type="revolute", axis=[0, 0, 1])
        path = [
            {"child": edge([0, 0, 4*math.pi+.1], [1, 2, -3])},
            {"connector": edge([0, 0, 2], [0, 0, 2])},
            {"child": edge([.2, 0, 0], [0, 0, 0])},
            {"child": edge([0, 0, -5*math.pi], [1, 2, 4])},
        ]
        q = 4*math.pi+.1
        np.testing.assert_allclose(path_travel(j, path), [0, q, q, q, q-5*math.pi])
        self.assertEqual(path_travel(dict(j, type="prismatic"), path), [0, -3, -3, -3, 1])
        with self.assertRaisesRegex(ValueError, "Ambiguous"):
            path_travel(j, [{"child": edge([3.4, 0, 0], [0]*3)}])


if __name__ == "__main__":
    unittest.main()
