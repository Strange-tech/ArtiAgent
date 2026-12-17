"""Unit-level orientation ranking before independent slicing and support checks."""

import json
import unittest

import numpy as np
import trimesh

from verification.manufacturing.plates import orientations
from verification.manufacturing.route import print_units


def rank(meshes, rotation=None, *, named=True):
    first, *other = meshes
    step = dict(part=first)
    if other:
        step["print_with"] = other
    plan = dict(parts={n: n for n in meshes}, assembly=[step], bed_mm=[100, 100, 100])
    if rotation is not None:
        plan["print_rotation_deg"] = {first: rotation}
    units, plan = print_units(meshes, plan)
    alternatives = {}
    result = orientations(units, plan, members=meshes if named else None, alternatives=alternatives)
    return result[first], alternatives[first]


class OrientationRisk(unittest.TestCase):
    def test_separate_starts_outrank_large_unit_contact(self):
        block = trimesh.creation.box([16, 10, 2])
        parts = {"lower": block, "upper": block.copy().apply_translation([0, 0, 15])}
        before = {name: m.vertices.copy() for name, m in parts.items()}
        _, (upright,) = rank(parts, [0, 0, 0])
        self.assertTrue(upright["stable"])
        self.assertEqual(upright["floating_count"], 1)
        self.assertEqual(upright["member_min_z_mm"], dict(lower=0, upper=15))
        angles, choices = rank(parts)
        self.assertEqual(angles, choices[0]["rotation_xyz_deg"])
        self.assertEqual(choices[0]["floating_count"], 0)
        self.assertTrue(choices[0]["stable"])
        self.assertLess(choices[0]["contact_mm2"], upright["contact_mm2"])
        self.assertEqual(rank(parts, named=False)[0], angles)
        for name, mesh in parts.items():
            np.testing.assert_array_equal(mesh.vertices, before[name])

    def test_fixed_side_records_heights_in_a_single_frame(self):
        block = trimesh.creation.box([2, 2, 3])
        parts = {"left": block, "right": block.copy().apply_translation([8, 0, 0])}
        angle = [0, 90, 13]
        chosen, (row,) = rank(parts, angle)
        self.assertTrue(row["explicit"])
        self.assertEqual(chosen, angle)
        self.assertEqual(row["floating_count"], 1)
        self.assertAlmostEqual(row["member_min_z_mm"]["left"], 8)
        self.assertAlmostEqual(row["member_min_z_mm"]["right"], 0)
        self.assertAlmostEqual(row["overhang_area_mm2"], 6)
        self.assertAlmostEqual(row["overhang_moment_mm3"], 48)

    def test_overhead_faces_are_costed_before_contact_area(self):
        shell = trimesh.creation.box([20, 10, 10])
        hole = trimesh.creation.box([4, 12, 4])
        part = {"solid": shell.difference(hole, engine="manifold")}
        _, (upright,) = rank(part, [0, 0, 0])
        self.assertAlmostEqual(upright["overhang_area_mm2"], 40)
        self.assertAlmostEqual(upright["overhang_moment_mm3"], 280)
        _, choices = rank(part)
        self.assertAlmostEqual(choices[0]["overhang_area_mm2"], 0)
        self.assertLess(choices[0]["contact_mm2"], upright["contact_mm2"])

    def test_stl_noise_does_not_flip_nearly_identical_footprints(self):
        mesh = trimesh.creation.box([20, 10, 5])
        mesh.vertices[mesh.vertices[:, 2] > 0, 0] *= 1.000001
        angle, choices = rank({"body": mesh})
        self.assertEqual(angle, [0, 0, 0])
        self.assertEqual(len(choices), 3)
        axes = [trimesh.transformations.euler_matrix(
            *np.deg2rad(row["rotation_xyz_deg"]))[2, :3] for row in choices]
        self.assertEqual(len(np.unique(np.round(axes, 8), axis=0)), len(choices))
        json.dumps(choices, allow_nan=False)
