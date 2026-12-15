"""C2 path parsing tests. All fixtures are in-memory, without a slicer."""

import io
import unittest
import zipfile

import numpy as np

from verification.manufacturing.printing import inspect_slice
from verification.manufacturing.toolpaths import read_layers


def sliced(commands, settings=b'{"line_width":"0.42"}'):
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as f:
        f.writestr("Metadata/plate_1.gcode", commands)
        f.writestr("Metadata/project_settings.config", settings)
    return buf


START = """M83
; FEATURE: Outer wall
G1 X-10 Y-10 E1
; CHANGE_LAYER
; Z_HEIGHT: 0.2
; LAYER_HEIGHT: 0.2
G1 X0 Y0
; FEATURE: Outer wall
; LINE_WIDTH: 0.42
"""


class ToolpathTests(unittest.TestCase):
    def test_digest_precedes_any_paths_and_includes_settings(self):
        gcode = START + "G1 X1 E.1\n"
        job = sliced(gcode)
        digest = inspect_slice(job)["toolpath_sha256"]
        (layer,) = read_layers(job, expected_sha256=digest)
        self.assertEqual(layer.number, 1)
        self.assertEqual(layer.warnings, ())
        for stale in (sliced(gcode + "; changed"), sliced(gcode, b"{}")):
            with self.assertRaisesRegex(ValueError, "SHA256"):
                next(read_layers(stale, expected_sha256=digest))

    def test_extrusion_and_coordinate_modes(self):
        job = sliced(
            START
            + """M82
G92 E30
G1 X5 E31
G1 Y2 E31
G1 Y3 E30
G92 E0
G1 X8 E.5
G91
M83
G1 X1 Y2 E.1
G90
G1 X0 Y7 E.05
G1 E.8
"""
        )
        (layer,) = read_layers(job)
        np.testing.assert_allclose(
            layer.segments,
            [
                [0, 0, 5, 0, 0.42],
                [5, 3, 8, 3, 0.42],
                [8, 3, 9, 5, 0.42],
                [9, 5, 0, 7, 0.42],
            ],
        )

    def test_exclude_purge_wipe_support_and_skirt(self):
        job = sliced(
            START
            + """G1 X1 E.1
; WIPE_START
G1 X2 E.1
; WIPE_END
; FEATURE: Brim
G1 X3 E.1
; FEATURE: Support interface
G1 X4 E.1
; FEATURE: Custom
G1 X5 E.1
; FEATURE: Prime tower
G1 X6 E.1
; FEATURE: Skirt
G1 X7 E.1
; FEATURE: Bridge
; LAYER_HEIGHT: 0.4
; LINE_WIDTH: 0.31
G1 X8 E.1
; CHANGE_LAYER
; Z_HEIGHT: 0.4
; LAYER_HEIGHT: .2
; FEATURE: Inner wall
G1 X9 E.1
"""
        )
        a, b = read_layers(job)
        self.assertEqual((a.number, a.height_mm, b.number, b.z_mm), (1, 0.2, 2, 0.4))
        self.assertEqual(a.features, ("Outer wall", "Bridge"))
        np.testing.assert_allclose(a.segments, [[0, 0, 1, 0, 0.42], [7, 0, 8, 0, 0.31]])
        np.testing.assert_allclose(b.segments, [[8, 0, 9, 0, 0.31]])

    def test_arcs_follow_sweep_including_major_and_full_circle(self):
        for op, end, quarters in [("G2", "Y-1", 1), ("G3", "Y-1", 3), ("G3", "", 4)]:
            with self.subTest(quarters=quarters):
                cmd = f"{op} X0 {end}" if end else op
                (layer,) = read_layers(sliced(START + "G1 X1\n" + cmd + " I-1 J0 E2\n"))
                p, q = layer.segments[:, :2], layer.segments[:, 2:4]
                np.testing.assert_allclose(p[1:], q[:-1])
                np.testing.assert_allclose(p[0], [1, 0])
                np.testing.assert_allclose(q[-1], [0, -1] if end else [1, 0])
                length = np.linalg.norm(q - p, axis=1).sum()
                self.assertAlmostEqual(length, np.pi * quarters / 2, delta=0.005)
                self.assertGreaterEqual(
                    np.linalg.norm((p + q) / 2, axis=1).min(), 0.998
                )
                self.assertEqual(len(layer.features), len(p))

    def test_unsupported_or_incomplete_paths_do_not_establish_coverage(self):
        empty = START + "; FEATURE: Support\nG1 X1 E1\n"
        for job in (
            sliced("M83\nG1 X1 E1"),
            sliced(empty),
            sliced(START + "G2 X1 R4 E1\n"),
            sliced(START + "G18\nG2 X1 I2 E1\n"),
            sliced(START.replace("Z_HEIGHT", "UNKNOWN") + "G1 X1 E2\n"),
        ):
            with self.assertRaises(ValueError):
                list(read_layers(job))
        (layer,) = read_layers(
            sliced(
                START.replace("; LINE_WIDTH: 0.42", "")
                + "G1 X1 E1\n; FEATURE: Unrecognized\nG1 Y1 E1\n"
            )
        )
        self.assertEqual(len(layer.warnings), 2)
        self.assertEqual(layer.segments.shape, (1, 5))

    def test_coordinate_reset_does_not_move_the_plate_and_modes_carry(self):
        layers = (
            START
            + """G1 X5 Y5 E1
G92 X0 Y0 E0
G1 X2 Y-1 E.1
; CHANGE_LAYER
; Z_HEIGHT: .4
; LAYER_HEIGHT: .2
; FEATURE: Outer wall
G1 Y3 E.1
"""
        )
        a, b = read_layers(sliced(layers))
        np.testing.assert_allclose(a.segments[-1], [5, 5, 7, 4, 0.42])
        np.testing.assert_allclose(b.segments[0], [7, 4, 7, 8, 0.42])
        with self.assertRaisesRegex(ValueError, "count"):
            list(read_layers(sliced("; total layer number: 3\n" + layers)))
