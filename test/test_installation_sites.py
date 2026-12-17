"""Independent geometric checks of C1's conditional installation envelopes."""

import json
import unittest

import manifold3d as md
import numpy as np

from synthesis.installation_sites import _guide_centres, find_sites
from synthesis.local_geometry import Neighborhood


def block(low, high):
    return md.Manifold.cube(np.subtract(high, low)).translate(low)


def fixture(kind="revolute"):
    joint = dict(name="pivot", type=kind, parent="a", child="b", limits=[0, 2])
    bodies = dict(
        a=block([-6, -6, -5], [6, 6, -1]),
        b=block([-6, -6, 1], [6, 6, 5]),
    )
    region = dict(boxes_mm=[[[-5, -5, -6], [5, 5, 6]]])
    return Neighborhood(joint, {}, np.eye(4), bodies, {}, region)


def screen(data, wall=1, gap=0.25):
    result = find_sites(data, wall_mm=wall, gap_mm=gap)
    json.dumps(result, allow_nan=False)
    return result


class InstallationSites(unittest.TestCase):
    def test_pivot_range_depends_on_edit_width_wall_and_gap(self):
        data = fixture("continuous")
        result = screen(data)
        self.assertFalse(result["verified"])
        site = result["sites"][0]
        self.assertEqual(site["kind"], "pivot")
        self.assertEqual(site["axial_interval_mm"], [-5, 5])
        self.assertEqual(site["evidence"]["open_ends"], ["-z", "+z"])
        lo, hi = site["bounds"]["shaft_radius_mm"]
        self.assertEqual(lo, 0.5)
        # The screening cylinder circumscribes the nominal envelope.
        self.assertGreater(hi, 3.72)
        self.assertLessEqual(hi, 3.75)
        smaller = screen(data, wall=1.5, gap=0.5)["sites"][0]
        self.assertAlmostEqual(
            smaller["bounds"]["shaft_radius_mm"][1], hi - 0.75, delta=0.01
        )
        self.assertEqual(screen(data, wall=4)["sites"], [])

    def test_real_material_and_off_axis_anchors(self):
        data = fixture()
        data.bodies["a"] = block([2.9, -2, -5], [6, 2, -1])
        site = screen(data)["sites"][0]
        self.assertGreater(site["bounds"]["shaft_radius_mm"][0], 2.9 - 1.25)
        anchor = site["evidence"]["anchor_stock"]["a"]
        self.assertGreater(anchor["volume_mm3"], 0)
        self.assertGreaterEqual(anchor["stock_point_local_mm"][0], 2.899)
        # A hollow body's AABB spans the entire edit volume, but no stock
        # approaches the axis closely enough to reach the largest legal seat.
        data.bodies["a"] = block([-8, -8, -5], [8, 8, -1]) - md.Manifold.cylinder(
            10, 5.6, circular_segments=64
        ).translate([0, 0, -6])
        self.assertEqual(screen(data)["sites"], [])

    def test_permissions_of_both_links_and_multiple_supports(self):
        data = fixture()
        data.bodies = dict(
            a=block([-4, -4, -10], [4, 4, -8]) + block([-4, -4, 8], [4, 4, 10]),
            b=block([-4, -4, -7], [4, 4, 7]),
        )
        left = [[-5, -5, -12], [5, 5, -4]]
        right = [[-5, -5, 4], [5, 5, 12]]
        data.region = dict(boxes_mm=[], link_boxes_mm={"a": [left, right], "b": [left]})
        self.assertEqual(len(screen(data)["sites"]), 1)
        data.region["link_boxes_mm"]["b"].append(right)
        sites = screen(data)["sites"]
        self.assertEqual([s["evidence"]["open_ends"] for s in sites], [["-z"], ["+z"]])
        data.region["link_boxes_mm"]["a"] = []
        self.assertEqual(screen(data)["sites"], [])

    def test_obstacle_reduces_radius_or_blocks_approach(self):
        data = fixture()
        data.bodies["c"] = block([4, -1, -0.5], [5, 1, 0.5])
        hi = screen(data)["sites"][0]["bounds"]["shaft_radius_mm"][1]
        self.assertAlmostEqual(hi, 4 - 0.25 - 1.25, delta=0.02)
        data.bodies["c"] = block([-1, -1, -0.5], [1, 1, 0.5])
        self.assertFalse(screen(data)["sites"])
        data.bodies["c"] = block([-1, -1, 7], [1, 1, 9])
        ev = screen(data)["sites"][0]["evidence"]
        self.assertEqual(ev["open_ends"], ["-z"])
        self.assertEqual(ev["blocked_by"], {"+z": ["c"]})

    def test_disjoint_guide_sections_do_not_seed_a_phantom_centre(self):
        stock = dict(
            a=block([-10, -2, -3], [-8, 2, 3]),
            b=block([8, -2, -3], [10, 2, 3]),
        )
        window = block([-12, -5, -4], [12, 5, 4])
        with np.errstate(over="raise", invalid="raise"):
            self.assertEqual(list(_guide_centres(stock, window, 0, 1)), [])

    def test_empty_first_offset_still_allows_a_later_guide_patch(self):
        stock = dict(
            a=block([8, -2, -3], [10, 2, 3]),
            b=block([14, -2, -3], [16, 2, 3]),
        )
        window = block([5, -5, -4], [19, 5, 4])
        with np.errstate(over="raise", invalid="raise"):
            centres = list(_guide_centres(stock, window, 0, 1))
        # The first dilation is disjoint, the second just touches.
        # Only the last dilation overlaps in a patch centred at (12, 0).
        self.assertTrue(centres)
        np.testing.assert_allclose(centres[0], [12, 0])
        self.assertTrue(all(10 <= x <= 14 and -4 <= y <= 4 for x, y in centres))

    def test_offset_guide_and_world_frame(self):
        data = fixture("prismatic")
        data.bodies = dict(
            a=block([6, -3, -6], [9, 3, 6]),
            b=block([9.5, -3, -6], [13, 3, 6]),
        )
        data.local_to_world[:3, 3] = [20, 30, 40]
        data.region = dict(boxes_mm=[[[25, 25, 32], [34, 35, 48]]])
        sites = screen(data)["sites"]
        self.assertTrue(sites)
        for s in sites:
            self.assertEqual(s["kind"], "guide")
            self.assertGreater(s["center_local_mm"][0], 5)
            np.testing.assert_allclose(
                s["center_world_mm"], np.add(s["center_local_mm"], [20, 30, 40])
            )
            self.assertGreater(s["bounds"]["rail_half_width_mm"][1], 0)
            self.assertEqual(s["evidence"]["min_equal_rail_overlap_mm"], 10)

    def test_unknowns_and_invalid_parameters(self):
        data = fixture()
        with self.assertRaises(ValueError):
            screen(data, gap=-1)
        data.invalid_links["other"] = "bad mesh"
        self.assertEqual(screen(data)["state"], "unknown")
        data.invalid_links.clear()
        data.region = None
        self.assertEqual(screen(data)["state"], "unknown")
        self.assertEqual(screen(fixture("fixed"))["state"], "unknown")
