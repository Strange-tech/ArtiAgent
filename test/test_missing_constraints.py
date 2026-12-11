"""Finite motion evidence for C1, independent of any language model."""

import json
import unittest

import manifold3d as md
import numpy as np

from synthesis.local_geometry import Neighborhood
from synthesis.missing_constraints import identify
from verification.path_probe import sweep
from verification.solids import SurfaceDistances


def box(size, center=(0, 0, 0)):
    return md.Manifold.cube(size, center=True).translate(center)


def fixture(fixed, kind="prismatic", limits=(0, 4)):
    joint = {
        "name": "slide",
        "type": kind,
        "limits": list(limits),
        "parent": "body",
        "child": "part",
        "origin_mm": [0, 0, 0],
        "axis": [0, 0, 1],
    }
    bodies = {"body": fixed, "part": box([0.2] * 3)}
    src = {"joints": [joint], "links": {k: {} for k in bodies}}
    return Neighborhood(joint, src, np.eye(4), bodies, {}, None)


class MissingConstraints(unittest.TestCase):
    def test_shared_replay_mixed_path_hits_only_in_the_middle(self):
        # The part traces a helix. At the midpoint it is at (0, 2, 1).
        bodies = {"part": box([0.2] * 3, [2, 0, 0]), "body": box([0.3] * 3, [0, 2, 1])}
        row = {
            "id": "helical",
            "rotation_deg": [0, 0, 180],
            "translation_mm": [0, 0, 2],
        }

        def run(path, pairs=(("part", "body"),)):
            return sweep(bodies, pairs, SurfaceDistances(), path, budget=64)

        hit = run(row)
        self.assertEqual(hit["state"], "blocked")
        self.assertLess(abs(hit["witness"]["fraction"] - 0.5), 0.05)
        bodies["body"] = box([0.3] * 3, [0, 2, 8])
        replay = run(hit)
        self.assertEqual(replay["state"], "clear")
        self.assertNotIn("witness", replay)
        self.assertEqual(run(row, ())["state"], "unknown")
        with self.assertRaises(ValueError):
            run(dict(row, translation_mm=[0, float("nan"), 0]))

    def test_diagonal_escape_despite_blocked_cardinal_translations(self):
        # A diagonal channel. Its two walls obstruct every lateral unit move
        # along a coordinate axis, but the runner can slide along (-1,+1,0).
        rails = sum(
            (box([2, 12, 12], [s * 1.35, 0, 0]) for s in (-1, 1)),
            md.Manifold(),
        ).rotate([0, 0, 45])
        r = identify(fixture(rails))
        json.dumps(r, allow_nan=False)
        paths = {p["id"]: p for p in r["paths"]}
        self.assertEqual(len(paths), len(r["paths"]))
        self.assertEqual(paths["-tx"]["state"], "blocked")
        self.assertEqual(paths["+ty"]["state"], "blocked")
        self.assertEqual(paths["mix-tx+ty"]["state"], "clear")
        self.assertEqual(paths["mix-tx+ty"]["translation_mm"], [-1, 1, 0])
        need = next(n for n in r["needs"] if "mix-tx+ty" in n["evidence"])
        self.assertEqual(need["kind"], "coupled_restraint")
        self.assertEqual(need["candidate_kinds"], ["radial_guidance"])
        self.assertFalse(any(n["kind"] == "radial_guidance" for n in r["needs"]))
        self.assertFalse(r["verified"])

    def test_travel_midpoint_obstruction_and_optional_stop(self):
        r = identify(fixture(box([4, 4, 0.2], [0, 0, 2])))
        self.assertIn("travel+tz", r["target_obstructions"])
        p = next(p for p in r["paths"] if p["id"] == "travel+tz")
        self.assertEqual(p["translation_mm"], [0, 0, 4])
        self.assertAlmostEqual(p["witness"]["fraction"], 0.5)
        self.assertGreater(p["witness"]["overlap_mm3"], 0)
        self.assertEqual(r["limit_overtravel"], ["-tz"])
        kinds = {n["kind"] for n in r["needs"]}
        self.assertIn("anti_rotation", kinds)
        self.assertNotIn("axial_retention", kinds)

    def test_continuous_and_bounded_turns(self):
        obstacle = box([1] * 3, [0, 0, -5])
        r = identify(fixture(obstacle, "continuous"))
        self.assertEqual(r["target_interval"], [-180, 180])
        self.assertFalse(r["limit_overtravel"])
        needs = {n["kind"]: n for n in r["needs"]}
        self.assertEqual(
            set(needs), {"radial_guidance", "axial_retention", "tilt_restraint"}
        )
        self.assertEqual(set(needs["axial_retention"]["directions"]), {"-tz", "+tz"})
        r = identify(fixture(obstacle, "revolute", (-np.pi / 2, np.pi / 4)))
        np.testing.assert_allclose(r["target_interval"], [-90, 45])
        self.assertEqual(r["target_unit"], "deg")
        self.assertEqual(r["limit_overtravel"], ["beyond-rz", "beyond+rz"])

    def test_unknown_at_tangency_and_unusable_rest(self):
        r = identify(fixture(box([1, 5, 10], [0.6, 0, 0])))
        self.assertIn("travel+tz", r["untested_or_unknown"])
        self.assertFalse(any("travel+tz" in n["evidence"] for n in r["needs"]))
        data = fixture(box([1] * 3))
        r = identify(data)
        self.assertEqual(r["state"], "unknown")
        self.assertTrue(r["rest_intersections"])
        self.assertEqual(r["needs"], [])
        data.invalid_links["body"] = "corrupt mesh"
        self.assertEqual(identify(data)["paths"], [])

    def test_invalid_inputs_do_not_generate_recommendations(self):
        data = fixture(box([1] * 3), limits=(2, 4))
        self.assertEqual(identify(data)["state"], "unknown")
        data.joint["type"] = "fixed"
        self.assertEqual(identify(data)["needs"], [])
        with self.assertRaises(ValueError):
            identify(data, translation_mm=-1)
        with self.assertRaises(ValueError):
            identify(data, rotation_deg=181)
