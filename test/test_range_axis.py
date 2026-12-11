"""Regression cases for signed travel on the nominal axis."""

import json
import math
import unittest

import trimesh

from verification.range_axis import check_range
from verification.solids import SurfaceDistances, solid


def box(x, y=0, z=0):
    return trimesh.creation.box([1., 1., 1.]).apply_translation([x, y, z])


def run(meshes, limits, *, kind="prismatic", tol=(0., 0.), mode=None, prior=None, refine=True):
    owners = {n: "moving" if n == "child" else "ground" for n in meshes}
    joint = dict(name="j", type=kind, child="moving", parent="ground",
                 axis=[1, 0, 0] if kind == "prismatic" else [0, 0, 1],
                 origin_mm=[0, 0, 0], limits=limits)
    policy = dict(tolerance=tol)
    if mode:
        policy["mode"] = mode
    bodies = {n: solid(m) for n, m in meshes.items()}
    row, = check_range(meshes, owners, dict(joints=[joint]), bodies,
                       SurfaceDistances(), prior, {"j": policy}, refine=refine)
    json.dumps(row, allow_nan=False)
    return row


class RangeAxis(unittest.TestCase):
    def test_exact_slider_contact_with_support_and_both_stops(self):
        m = dict(child=box(0), support=box(0, 0, -1), left=box(-2), right=box(4))
        r = run(m, [-1., 3.])
        self.assertEqual(r["status"], "pass")
        self.assertEqual(r["unit"], "mm")
        self.assertEqual(r["lower"]["stop_extra"], 0.)
        self.assertEqual(r["upper"]["blocking_pair"], ["child", "right"])
        self.assertGreater(r["upper"]["blocked_extra"], 0.)

    def test_asymmetric_tolerances_and_replay(self):
        m = dict(child=box(0), left=box(-2.25), right=box(4.125))
        r = run(m, [-1., 3.], tol=[.25, .124])
        self.assertEqual(r["coverage"], "pass")
        self.assertEqual(r["lower"]["status"], "pass")
        self.assertEqual(r["upper"]["status"], "fail")
        self.assertEqual(r["upper"]["replay"], [0., 3., 3.125])
        self.assertEqual(run(m, [-1., 3.], tol=[.25, .125])["status"], "pass")
        self.assertEqual(run(m, [-1., 3.], mode="coverage_only")["status"], "pass")

    def test_no_teleport_across_obstruction_or_unreachable_start(self):
        m = dict(child=box(0), obstacle=box(2.))
        self.assertEqual(run(m, [0., 5.])["coverage"], "fail")
        # The entire requested interval beyond the obstacle is clear by itself.
        r = run(m, [4., 5.], prior={"j": "pass"})
        self.assertEqual(r["coverage"], "fail")
        self.assertIsNone(r["upper"])

    def test_unbounded_slider(self):
        r = run(dict(child=box(0), base=box(0, 3)), [-1., 1.], tol=[25., 30.])
        self.assertTrue(r["lower"]["unrestricted"])
        self.assertGreater(r["upper"]["clear_extra"], 30.)
        self.assertFalse(r["full_turn"])

    def test_limited_axis_spinning_through_nominal_stops(self):
        m = dict(child=box(3), center=box(0))
        r = run(m, [-.1, .15], kind="revolute")
        self.assertEqual(r["coverage"], "pass")
        self.assertEqual(r["status"], "fail")
        self.assertTrue(r["full_turn"])
        self.assertGreaterEqual(r["lower"]["clear_extra"], math.tau)
        self.assertEqual(r["upper"]["status"], "fail")
        self.assertEqual(run(m, [-.1, .15], kind="continuous")["status"], "pass")

    def test_short_continuous_reference_does_not_hide_obstacle(self):
        m = dict(child=box(3), stop=box(0, 3))
        r = run(m, [-.1, .15], kind="continuous", prior={"j": "pass"})
        self.assertEqual(r["coverage"], "fail")
        self.assertFalse(r["full_turn"])
        self.assertIsNone(r["upper"])

    def test_first_angular_stop_is_bracketed_even_if_full_turn_endpoint_clear(self):
        m = dict(child=box(3), left=box(0, 3), right=box(0, -3))
        r = run(m, [-.1, .1], kind="revolute")
        self.assertEqual(r["status"], "fail")
        self.assertFalse(r["full_turn"])
        for side in ("lower", "upper"):
            end = r[side]
            self.assertGreater(end["clear_extra"], .5)
            self.assertLess(end["clear_extra"], end["blocked_extra"])
            self.assertLess(end["blocked_extra"]-end["clear_extra"], .001)
        self.assertEqual(run(m, [-.1, .1], kind="revolute", tol=[1.5, 1.5])["status"], "pass")
        self.assertEqual(run(m, [-.1, .1], kind="revolute", refine=False)["status"], "fail")

    def test_invalid_or_ambiguous_geometry_abstains(self):
        self.assertEqual(run(dict(child=box(0), base=box(.1)), [-1, 1])["status"], "unknown")
        self.assertEqual(run(dict(child=box(0)), [-1, 1])["status"], "unknown")
        # Persistent coplanar contact on a generic rotational sweep is ambiguous.
        r = run(dict(child=box(0), base=box(0, 0, -1)), [-.1, .1], kind="revolute")
        self.assertEqual(r["status"], "unknown")
        self.assertFalse(r["full_turn"])


if __name__ == "__main__":
    unittest.main()
