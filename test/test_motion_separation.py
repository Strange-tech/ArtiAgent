"""End-to-end regressions for separate coverage, axial stops and assembly evidence."""

import json
import math
import unittest
from unittest.mock import patch

import manifold3d as md
import trimesh

from generation.assessment import measurements
from verification.finite_motion.paths import rest_issues
from verification.geometry import check_geometry
from verification.motion_coverage import check_motion
from verification.motion_range import evaluate_ranges, policies, unavailable
from verification.solids import SurfaceDistances, intersection_state, solid


def cube(x=0, y=0, z=0):
    return trimesh.creation.box().apply_translation([x, y, z])


def inspect_pair(meshes, owners, *, turn=False, continuous=False, limits=(0.0, 1.0)):
    joint = dict(
        name="j",
        parent="base",
        child="link",
        limits=list(limits),
        origin_mm=[0, 0, 0],
        axis=[0, 0, 1] if turn else [1, 0, 0],
        type="continuous" if continuous else "revolute" if turn else "prismatic",
    )
    src = dict(joints=[joint])
    b = {k: solid(x) for k, x in meshes.items()}
    dist = SurfaceDistances()
    g = check_geometry(b, dist, dict(parts=owners, interfaces=[]))[0]
    motions = check_motion(meshes, owners, src, b, dist)
    (r,) = evaluate_ranges(
        meshes,
        owners,
        src,
        b,
        dist,
        motions,
        policies(src),
        geometry=g["status"],
        full=True,
        escape_budget=0,
    )
    json.dumps(r, allow_nan=False)
    return g, motions[0], r


class MotionSeparation(unittest.TestCase):
    def test_same_group_conflict_keeps_coverage_and_flags_geometry(self):
        for owner in ("base", "link"):
            with self.subTest(owner=owner):
                meshes = dict(
                    car=cube(), base=cube(0, 4), cap=cube(0.2, 4 if owner == "base" else 0)
                )
                g, motion, row = inspect_pair(meshes, dict(car="link", base="base", cap=owner))
                self.assertEqual(g["status"], "fail")
                self.assertEqual(motion["status"], "pass")
                self.assertEqual(row["coverage"], "pass")
                self.assertTrue(row["conditional_on_seating"])
                self.assertEqual(row["internal_rest_issues"][0]["state"], "penetration")
                self.assertEqual(row["containment"], "unrestricted")
                self.assertIsNone(row["escape"])
                self.assertNotEqual(row["status"], "pass")

    def test_initial_cross_group_penetration_cannot_pass(self):
        g, _, r = inspect_pair(dict(a=cube(), b=cube(0.75)), dict(a="link", b="base"))
        self.assertEqual(g["status"], "fail")
        self.assertNotEqual(r["coverage"], "pass")
        self.assertEqual(r["containment"], "unknown")
        self.assertTrue(r["rest_issues"])

    def test_contact_versus_real_thin_overlap(self):
        a = md.Manifold.cube((1.0, 1.0, 1.0))
        self.assertFalse(rest_issues(dict(a=a, b=a.translate([1.0, 0.0, 0.0]))))
        # Tiny resolved thickness remains ambiguous, never rounded away.
        self.assertEqual(intersection_state(a ^ a.translate([1.0 - 1.0e-8, 0.0, 0.0])), "unknown")
        self.assertEqual(intersection_state(a ^ a.translate([0.99, 0.0, 0.0])), "penetration")

    def test_contact_both_ends_preserves_motion_evidence(self):
        g, m, r = inspect_pair(
            dict(a=cube(), b=cube(-1.0), c=cube(2.0)), dict(a="link", b="base", c="base")
        )
        self.assertEqual(g["status"], "pass")
        self.assertEqual(m["status"], "pass")
        self.assertTrue(all(x["contact_evidence"]["status"] == "clear" for x in m["sweeps"]))
        self.assertEqual(r["coverage"], "pass")
        self.assertEqual(r["containment"], "bounded")
        self.assertEqual(r["axial_limit_status"], "pass")
        self.assertEqual(r["coupled_containment"], "not_run")
        self.assertEqual(r["status"], "unknown")
        self.assertEqual(measurements(dict(checks=[r]))[0]["containment"], "bounded")

    def test_rotation_isolated_contact_and_full_turn_are_distinct(self):
        g, m, r = inspect_pair(
            dict(a=cube(2.5, 0.5), b=cube(2.5, -0.5)),
            dict(a="link", b="base"),
            turn=True,
            limits=(0.0, 0.6),
        )
        self.assertEqual(m["sweeps"][0]["contact_evidence"]["status"], "clear")
        self.assertEqual(r["coverage"], "pass")
        self.assertEqual(r["containment"], "bounded")
        self.assertEqual(r["axial_limit_status"], "fail")
        for cont in [True, False]:
            _, _, r = inspect_pair(
                dict(a=cube(3), b=cube()),
                dict(a="link", b="base"),
                turn=True,
                continuous=cont,
                limits=(-math.pi, math.pi) if cont else (-0.1, 0.2),
            )
            self.assertEqual(r["coverage"], "pass")
            self.assertTrue(r["full_turn"])
            self.assertEqual(r["containment"], "not_applicable" if cont else "unrestricted")

    def test_endpoint_exception_does_not_overwrite_coverage(self):
        with patch("verification.range_axis._Axis.endpoint", side_effect=ValueError("no bound")):
            _, _, r = inspect_pair(dict(a=cube(), b=cube(3)), dict(a="link", b="base"))
        self.assertEqual(r["coverage"], "pass")
        self.assertEqual(r["containment"], "unknown")
        self.assertEqual(r["status"], "unknown")

    def test_missing_mesh_never_counts_as_free_travel(self):
        src = dict(joints=[dict(name="j", type="prismatic", limits=[0, 5])])
        (row,) = unavailable(src, policies(src), "incomplete")
        self.assertEqual((row["coverage"], row["containment"]), ("unknown", "unknown"))
