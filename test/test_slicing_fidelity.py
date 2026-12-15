"""Tests of deposition evidence, not printer strength."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import manifold3d as md
import numpy as np
import trimesh

from verification.manufacturing.fidelity import (
    Footprint,
    brief,
    inspect_fidelity,
    scan_layers,
)
from verification.manufacturing.registration import plate_parts
from verification.manufacturing.toolpaths import Layer


def layers(paths, count=2):
    for i in range(1, count + 1):
        yield Layer(i, 0.2 * i, 0.2, np.array(paths, float).reshape(-1, 5), (), ())


def walls(x):
    p = [(x + 0.2, 0.2), (x + 3.8, 0.2), (x + 3.8, 3.8), (x + 0.2, 3.8)]
    return [(*a, *b, 0.4) for a, b in zip(p, p[1:] + p[:1])]


def assess(data):
    with patch("verification.manufacturing.fidelity._audit", return_value=[data]):
        return inspect_fidelity(Path("."), [])


class TestFidelity(unittest.TestCase):
    def setUp(self):
        self.block = md.Manifold.cube([4, 4, 0.4])
        self.parts = {"a": (self.block, np.eye(4), "a")}

    def test_infill_is_not_a_missing_feature(self):
        data = scan_layers(self.parts, layers(walls(0)), 0.4)
        self.assertEqual(data["findings"], [])
        self.assertEqual(assess(data)["status"], "pass")
        data["warnings"] = ["width unknown"]
        self.assertEqual(assess(data)["status"], "unknown")

    def test_persistent_missing_stock_requires_local_confirmation(self):
        x = md.Manifold.cube([2, 0.22, 0.4]).translate([4, 1, 0])
        m = np.eye(4)
        m[:3, 3] = [1, 1, 0]
        parts = {"tray": (self.block + x, m, "tray")}
        cuts = [
            {
                "part": "tray",
                "kind": "residual_sheet",
                "samples_mm": [[4, 0.11, 0.1], [4, 0.11, 0.3]],
            }
        ]
        data = scan_layers(parts, layers(walls(0)), 0.4, cuts)
        self.assertEqual(assess(data)["status"], "fail")
        self.assertEqual(data["local_probes"][0]["uncovered"], 2)
        self.assertEqual(data["findings"][0]["layer_range"], [1, 2])
        # A second build has a taper, and no evidence of a sheet loss.
        cuts[0]["kind"] = "tapered_edge"
        data = scan_layers(parts, layers(walls(0)), 0.4, cuts)
        self.assertEqual(assess(data)["status"], "unknown")
        self.assertNotIn(
            "samples_mm", str(brief({"local_cut_quality": {"findings": cuts}}))
        )
        # A single-layer artefact is retained for inspection without a repeated-loss claim.
        cuts[0]["kind"] = "residual_sheet"
        data = scan_layers(
            parts,
            [
                next(layers(walls(0))),
                list(layers(walls(0) + [(4, 1.11, 6, 1.11, 0.22)]))[1],
            ],
            0.4,
            cuts,
        )
        self.assertEqual(assess(data)["missing_cut_regions"], 0)

    def test_separate_co_print_void_and_filled_gap(self):
        self.parts["b"] = (self.block.translate([4.4, 0, 0]), np.eye(4), "a")
        paths = walls(0) + walls(4.4)
        clear = scan_layers(self.parts, layers(paths), 0.4)
        self.assertGreater(clear["gap_probes"], 0)
        self.assertEqual(assess(clear)["status"], "pass")
        fill = scan_layers(
            self.parts, layers(paths + [(4.2, 0.1, 4.2, 3.9, 0.44)]), 0.4
        )
        self.assertEqual(fill["findings"][0]["kind"], "filled_gap_probe")
        self.assertEqual(assess(fill)["status"], "unknown")

    def test_width_matters_on_long_segments(self):
        footprint = Footprint(np.array([[0, 0, 50, 0, 0.3], [0, 1, 50, 1, 0.6]]), 0.42)
        np.testing.assert_allclose(
            footprint.distance(np.array([[33, 0.2], [33, 0.8], [50.1, 1]]), 0.42),
            [0.05, -0.10, -0.2],
            atol=1e-6,
        )

    def test_registration_groups_and_rejects_other_transform(self):
        with tempfile.TemporaryDirectory() as d:
            box = trimesh.creation.box(extents=[1, 2, 3])
            peer = box.copy().apply_translation([0, 3, 0])
            box.export(Path(d) / "a.stl")
            peer.export(Path(d) / "b.stl")
            item = {
                "part": "a",
                "members": ["a", "b"],
                "rotation_xyz_deg": [0, 90, 0],
                "yaw_deg": 90,
                "xy_mm": [10, 30],
            }
            v = np.vstack([box.vertices, peer.vertices])
            xyz = np.column_stack((14 - v[:, 1], 31.5 + v[:, 2], 0.5 - v[:, 0]))
            with patch(
                "verification.manufacturing.registration._embedded", return_value=[xyz]
            ):
                parts = plate_parts(Path(d), [item], None)
                self.assertEqual(len(parts), 2)
                np.testing.assert_allclose(parts["a"][1], parts["b"][1])
                item["xy_mm"] = [11, 30]
                with self.assertRaises(ValueError):
                    plate_parts(Path(d), [item], None)

    def test_missing_or_unsliced_plate(self):
        for checks in [[], [{"stage": "plate_layout", "plates": []}]]:
            self.assertEqual(inspect_fidelity(Path("."), checks)["status"], "unknown")
        with self.assertRaises(ValueError):
            scan_layers(self.parts, [list(layers(walls(0)))[1]], 0.4)
