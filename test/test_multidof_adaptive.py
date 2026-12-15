"""Full-coordinate clearance certificates are conservative and replayable."""

import unittest

import numpy as np
import trimesh
from trimesh.transformations import rotation_matrix

from synthesis.dof import MULTI, chart
from verification.dof import check_joint, transform
from verification.solids import SurfaceDistances, solid
from verification.sweep_envelopes import adaptive_clearance, _vertex_boxes


def cube(x, y):
    return trimesh.creation.box((0.25,) * 3).apply_translation((x, y, 0))


def slide():
    return dict(name="turn", parent="base", child="tip", **chart(
        dict(type="planar", limits=[[-0.02, 0.02], [-0.2, 0.2], [-0.9, 0.9]]),
        "fixed", None, np.eye(3), [0, 0, 0],
    ))


def sweep(x, y):
    meshes = {"tip": cube(5, 0), "base": cube(x, y)}
    bodies = {name: solid(mesh) for name, mesh in meshes.items()}
    j = slide()
    return check_joint(meshes, {k: k for k in meshes},
                       dict(links={"base": {}, "tip": {}}, joints=[j]), bodies,
                       SurfaceDistances(), j)["sweeps"][0]


class AdaptiveMultiDOF(unittest.TestCase):
    def test_turn_extrema_include_internal_and_wrapped_angles(self):
        points = np.array([[[1., 0., 0.]]])
        axis = np.array([[0., 0., 1.]])
        for lo, hi in ((-2., 3.45), (-5., 2.), (-7., 6.)):
            center, span = _vertex_boxes(points, axis, ["rad"], np.array([[lo, hi]]))
            np.testing.assert_allclose(center + span, [[[1., 1., 0.]]], atol=1e-12)
            np.testing.assert_allclose(center - span, [[[-1., -1., 0.]]], atol=1e-12)

    def test_arbitrary_frame_encloses_rotation_order_and_translation(self):
        rng = np.random.default_rng(91)
        pivot = np.array([2., -3., 1.])
        tri = rng.standard_normal((5, 3, 3))
        frame = rotation_matrix(0.59, [1., -1., 0.3])[:3, :3]
        for kind, units in MULTI.items():
            limits = np.array([[-0.41, 0.27], [-1.1, 0.13], [-0.7, 1.2]])[:len(units)]
            j = chart(dict(type=kind, limits=limits.tolist()), "fixed", None, frame, pivot)
            c, h = _vertex_boxes(tri, np.array(j["axes"]), units, limits)
            for q in rng.uniform(*limits.T, (60, len(units))):
                pose = transform(j, q)
                moved = (tri + pivot) @ pose[:3, :3].T + pose[:3, 3] - pivot
                self.assertTrue((abs(moved - c) <= h + 1e-12).all(), kind)

    def test_adaptive_proof_checked_against_independent_mesh_samples(self):
        result = sweep(4.6, 3)
        self.assertEqual(result["state"], "clear")
        self.assertEqual(result["bound_method"], "adaptive_swept_triangle_intervals")
        self.assertGreater(result["surface_refinement"]["cell_splits"], 0)
        gap = result["certified_gap_lower_mm"]
        self.assertGreater(gap, 0.)
        j = slide()
        tip, base = solid(cube(5, 0)), solid(cube(4.6, 3))
        d = SurfaceDistances()
        for t in np.linspace(-.9, .9, 151):
            self.assertGreaterEqual(d.gap(tip, base, transform(j, [.02, .2, t])), gap)

    def test_broad_phase_exhaustion_and_interior_overlap_never_certify(self):
        j = slide()
        a, b = solid(cube(5, 0)), solid(cube(4, 3))
        margin, trace = adaptive_clearance(j, a, b, np.array(j["limits"]), 0)
        self.assertEqual(margin, 0.)
        self.assertEqual(trace["reason"], "broad_pair_budget")
        result = sweep(4, 3)
        self.assertEqual(result["state"], "blocked")
        self.assertIsNone(result["certified_gap_lower_mm"])
        self.assertGreater(result["overlap_mm3"], 0.)
        self.assertTrue(0. < result["position"][2] < .9)


if __name__ == "__main__":
    unittest.main()
