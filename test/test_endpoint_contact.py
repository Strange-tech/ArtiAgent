"""Continuous translation tests with contact allowed only at endpoints."""

import json
import math
import unittest

import manifold3d as md
from verification.endpoint_contact import translation_contact


def box(x, y=0, z=0, size=(1, 1, 1)):
    return md.Manifold.cube(size).translate((x, y, z))


class EndpointContact(unittest.TestCase):
    def test_both_stops_and_absolute_positions(self):
        slider = box(2)
        stops = box(-2) + box(6)
        for start, end in [(-3, 3), (3, -3)]:
            r = translation_contact(slider, stops, [start, 0, 0], [end, 0, 0])
            self.assertEqual(r["status"], "clear", r)
            self.assertTrue(r["contact_at_start"])
            self.assertTrue(r["contact_at_end"])
            self.assertGreater(r["triangle_pairs"], 0)
            json.dumps(r, allow_nan=False)

    def test_starting_in_contact_and_moving_away(self):
        r = translation_contact(box(0), box(1), [0, 0, 0], [-3, 0, 0])
        self.assertEqual(r["status"], "clear", r)
        self.assertTrue(r["contact_at_start"])
        self.assertFalse(r["contact_at_end"])

    def test_cylinder_tangent_to_stop_at_end(self):
        pin = md.Manifold.cylinder(1, 1, circular_segments=24)
        r = translation_contact(pin, box(4, -1, size=(1, 2, 1)), [0, 0, 0], [3, 0, 0])
        self.assertEqual(r["status"], "clear", r)
        self.assertFalse(r["contact_at_start"])
        self.assertTrue(r["contact_at_end"])

    def test_contact_on_oblique_plane(self):
        # Prism with diagonal face x+y=3, opposing the moving unit cube.
        ramp = md.Manifold.hull_points(
            [(x, y, z) for x, y in [(0, 3), (3, 0), (3, 3)] for z in (0, 1)]
        )
        r = translation_contact(box(0), ramp, [0, 0, 0], [0.5, 0.5, 0])
        self.assertEqual(r["status"], "clear", r)
        self.assertTrue(r["contact_at_end"])

    def test_sub_ulp_of_world_coordinate_is_not_rounded_away(self):
        # 1 + nextafter(1, 2) rounds to 2 in binary64. The moving face
        # crosses the fixed plane just before the end of this segment.
        end = math.nextafter(1.0, 2.0)
        r = translation_contact(box(0), box(2), [0, 0, 0], [end, 0, 0])
        self.assertNotEqual(r["status"], "clear")

    def test_contact_at_end_does_not_hide_an_earlier_crossing(self):
        slider = box(0, size=(0.015625, 1, 1))
        thin_stop = box(0.125, size=(0.001, 1, 1))
        end_stop = box(2.015625)
        r = translation_contact(slider, thin_stop + end_stop, [0, 0, 0], [2, 0, 0])
        self.assertNotEqual(r["status"], "clear", r)

    def test_contained_without_surface_intersections(self):
        enclosure = box(-2, -2, -2, (6, 6, 6))
        r = translation_contact(box(0), enclosure, [0, 0, 0], [1, 1, 1])
        self.assertEqual(r["status"], "blocked", r)
        self.assertEqual(r["fraction"], 0.5)

    def test_sliding_contact_is_outside_the_certificate(self):
        r = translation_contact(box(0), box(0, 1, size=(6, 1, 1)), [0, 0, 0], [4, 0, 0])
        self.assertEqual(r["status"], "unknown", r)

    def test_invalid_data_are_unresolved(self):
        r = translation_contact(box(0), box(2), [0, 0, 0], [math.inf, 0, 0])
        self.assertEqual(r["status"], "unknown")
        r = translation_contact(md.Manifold(), box(2), [0, 0, 0], [1, 0, 0])
        self.assertEqual(r["status"], "unknown")
