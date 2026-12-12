import json
import math
import unittest

import numpy as np
import trimesh

from verification.tolerance import evaluate_tolerance


def box(center, dims=(1, 1, 1)):
    mesh = trimesh.creation.box(dims)
    mesh.apply_translation(center)
    return mesh


def example():
    meshes = {"housing": box((0, 0, 0)), "rail": box((2.2, 0, 0))}
    plan = dict(parts=dict(housing="base", rail="drawer"),
                assembly=[dict(part="housing"), dict(part="rail", insert=[-1, 0, 0])])
    source = dict(joints=[dict(name="slide", type="prismatic", parent="base", child="drawer",
                               axis=[-1, 0, 0], origin_mm=[0, 0, 0], limits=[0., 1.])])
    return meshes, plan, source


class Tolerance(unittest.TestCase):
    def test_bottleneck_inside_motion_and_signed_scenarios(self):
        meshes, plan, src = example()
        verts = meshes["rail"].vertices.copy()
        out = evaluate_tolerance(meshes, plan, src)
        json.dumps(out, allow_nan=False)
        np.testing.assert_array_equal(verts, meshes["rail"].vertices)
        self.assertEqual(out["status"], "measured")
        self.assertAlmostEqual(out["stages"]["rest"]["min_gap_mm"], 1.2)
        self.assertAlmostEqual(out["stages"]["assembly"]["min_gap_mm"], 1.2)
        self.assertAlmostEqual(out["critical_offset_mm"], 0.1)
        witness = out["witness"]
        self.assertEqual(witness["joint"], "slide")
        self.assertEqual(witness["position"], 1.)
        self.assertEqual(witness["parts"], ["rail", "housing"])
        a, b = np.asarray(witness["nearest_points_mm"])
        self.assertAlmostEqual(a[0], .7)
        self.assertAlmostEqual(b[0], .5)
        r = {v["offset_mm"]: v for v in out["scenarios"]}
        self.assertEqual(r[.05]["outcome"], "sampled_clear")
        self.assertEqual(r[.10]["outcome"], "marginal")
        self.assertEqual(r[.15]["outcome"], "interference")
        self.assertAlmostEqual(r[-.15]["margin_mm"], .5)
        self.assertEqual(r[-.15]["outcome"], "looser")

    def test_assembly_can_be_tighter_than_rest_or_stroke(self):
        meshes, plan, source = example()
        meshes["rail"] = box((1.2, 2, 0))
        source["joints"][0]["axis"] = [0, 1, 0]
        plan["assembly"][1]["insert"] = [0, 1, 0]
        result = evaluate_tolerance(meshes, plan, source)
        self.assertEqual(result["witness"]["stage"], "assembly")
        self.assertAlmostEqual(result["min_gap_mm"], .2)
        self.assertGreater(result["witness"]["reverse_mm"], 0.)

    def test_co_print_and_continuous_rotation(self):
        meshes, plan, source = example()
        source["joints"][0].update(type="continuous", axis=[0, 0, 1])
        plan["assembly"] = [dict(part="housing", print_with=["rail"])]
        out = evaluate_tolerance(meshes, plan, source)
        self.assertEqual(out["stages"]["assembly"]["status"], "not_applicable")
        self.assertEqual(out["stages"]["motion"]["witness"]["unit"], "deg")
        self.assertLess(out["min_gap_mm"], 1.2)
        self.assertGreater(out["stages"]["motion"]["samples"], 50)

    def test_helix_follows_declared_direction_and_straight_approach(self):
        meshes, plan, source = example()
        plan["parts"]["screw"] = "base"
        meshes["screw"] = box((-2., 0., 0.))
        plan["assembly"].append(dict(
            part="screw", insert=[1, 0, 0], thread=dict(
                receiver="housing", origin_mm=[0., 0., 0.], lead_mm=1., turns=2, hand="right")))
        rows = evaluate_tolerance(meshes, plan, source)["stages"]["assembly"]["pairs"]
        gaps = {r["path"]:r for r in rows if r["parts"] == ["screw", "housing"]}
        self.assertAlmostEqual(gaps["helix"]["gap_mm"], 1.)
        self.assertAlmostEqual(gaps["approach"]["gap_mm"], 3.)
        self.assertAlmostEqual(gaps["helix"]["reverse_turns"], 0.)

    def test_explicit_route(self):
        meshes, plan, source = example()
        plan["assembly"][1]["route"] = dict(segments=[dict(shift_mm=[-1.1, 0., 0.])],
                                           exit=[1, 0, 0])
        out = evaluate_tolerance(meshes, plan, source)
        self.assertEqual(out["witness"]["path"], "segment-0")
        self.assertAlmostEqual(out["min_gap_mm"], .1)

    def test_missing_assembly_and_invalid_parts(self):
        meshes, plan, source = example()
        plan["assembly"] = []
        out = evaluate_tolerance(meshes, plan, source)
        self.assertEqual(out["status"], "partial")
        self.assertEqual(out["scenarios"][0]["outcome"], "unknown")
        self.assertEqual(out["scenarios"][-2]["outcome"], "interference")
        for invalid in ([], [0.], [-.1], [True], [math.inf], [math.nan]):
            with self.assertRaises(ValueError):
                evaluate_tolerance(meshes, plan, source, invalid)
        del meshes["rail"]
        with self.assertRaises(ValueError):
            evaluate_tolerance(meshes, plan, source)

    def test_contained_material_is_not_a_positive_gap(self):
        meshes, plan, source = example()
        meshes["housing"] = box((2.2, 0, 0), (5, 5, 5))
        out = evaluate_tolerance(meshes, plan, source)
        self.assertAlmostEqual(out["witness"]["overlap_mm3"], 1.)
        self.assertEqual(out["min_gap_mm"], 0.)
        self.assertEqual(out["scenarios"][1]["outcome"], "unknown")
