import math
import unittest

import manifold3d as md

from verification.rotation_contact import rotation_contact
from verification.solids import SurfaceDistances


class RotationContactTests(unittest.TestCase):
    def setUp(self):
        self.d = SurfaceDistances()
        self.arm = md.Manifold.cube([1, 1, 1]).translate([2, 0, 0])
        self.stop = md.Manifold.cube([2, 1, 1]).translate([1.5, -1, 0])

    def check(self, lo=0.0, hi=0.6, fixed=None, axis=(0, 0, 1)):
        return rotation_contact(
            self.arm, self.stop if fixed is None else fixed, axis, [0, 0, 0], lo, hi, self.d
        )

    def test_clear_start_and_reverse(self):
        forward = self.check()
        self.assertEqual(forward["status"], "clear")
        self.assertTrue(forward["contact_at_start"])
        reverse = self.check(-0.6, 0.0, axis=(0, 0, -1))
        self.assertEqual(reverse["status"], "clear")
        self.assertTrue(reverse["contact_at_end"])

    def test_nonzero_endpoint_and_offset_pivot(self):
        other = self.stop.rotate([0, 0, 90])
        shift = [10, -8, 13]
        row = rotation_contact(
            self.arm.translate(shift),
            other.translate(shift),
            [0, 0, 1],
            shift,
            math.pi / 2,
            math.pi / 2 + 0.5,
            self.d,
        )
        self.assertEqual(row["status"], "clear")

    def test_contact_entering_obstacle_or_sliding_is_unknown(self):
        self.assertEqual(self.check(-0.6, 0.0)["status"], "unknown")
        plate = md.Manifold.cube([10, 10, 1]).translate([-5, -5, -1])
        self.assertEqual(self.check(fixed=plate)["status"], "unknown")
        self.assertEqual(self.check(fixed=self.stop.translate([0, 1e-8, 0]))["status"], "unknown")

    def test_intermediate_crossing_with_clear_endpoints_is_unknown(self):
        # At 0 the arm leaves the stop safely but hits it again before 360°.
        self.assertEqual(self.check(0, 2 * math.pi)["status"], "unknown")
        stop2 = self.stop + self.stop.translate([-5, 0, 0])
        row = self.check(0.0, 1.5 * math.pi, fixed=stop2)
        self.assertEqual(row["status"], "unknown")
        self.assertEqual(row["reason"], "Interior sweep blocked")
