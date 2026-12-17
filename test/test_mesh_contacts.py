"""C2 external-contact kernel. Analytic geometry with no MuJoCo dependency."""

import json
from pathlib import Path
import shutil
import subprocess
import sys
import unittest

import numpy as np
import trimesh

from verification.physics.mesh_contacts import Surface, pair

IDENTITY = np.eye(3)
ZERO = np.zeros(3)


def surface(mesh, points=None):
    if points is None:
        points = np.vstack((mesh.vertices, mesh.triangles_center))
    return Surface(mesh.vertices, mesh.faces, points)


@unittest.skipUnless(shutil.which("c++"), "Optional C++17 contact kernel unavailable")
class MeshContacts(unittest.TestCase):
    def test_worker_releases_library_and_build_directory_on_exit(self):
        # Keep a live native handle through interpreter shutdown, as in a worker.
        code = """
import json
import numpy as np
from verification.physics.mesh_contacts import Surface, _library
surface = Surface(np.eye(3), [[0, 1, 2]], np.eye(3))
print(json.dumps(_library()._name))
"""
        worker = subprocess.run(
            [sys.executable, "-c", code],
            cwd=Path(__file__).resolve().parents[1],
            capture_output=True, timeout=100,
        )
        self.assertEqual(worker.returncode, 0, worker.stderr)
        self.assertFalse(Path(json.loads(worker.stdout)).parent.exists(), worker.stderr)

    def test_rigid_transform_midpoint_and_direction(self):
        cube = trimesh.creation.box([2, 2, 2])
        a = surface(cube, cube.triangles_center)
        b = surface(cube, cube.triangles_center)
        rot = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        x = np.array([2, 3, 4])
        y = x + [0, 1.9, 0]
        ab = pair(a, rot, x, b, rot, y)
        ba = pair(b, rot, y, a, rot, x)
        self.assertGreater(len(ab), 0)
        for rows, direction in [(ab, 1), (ba, -1)]:
            np.testing.assert_allclose(rows[:, 0], -0.1)
            np.testing.assert_allclose(rows[:, 2], 3.95)
            np.testing.assert_allclose(rows[:, 5], direction)
            np.testing.assert_allclose(rows[:, [4, 6]], 0, atol=1e-12)
        self.assertEqual(len(pair(a, rot, x, b, rot, y, limit=1)), 1)

    def test_tiny_penetration_after_cached_separation(self):
        cube = trimesh.creation.box([2, 2, 2])
        a = surface(cube, np.empty((0, 3)))
        b = surface(cube, [[-1, 0, 0]])
        # A single probe in the second direction. Repeat after a large jump.
        for gap in [1, 0.04, 1e-6, -1e-6, -0.7, -0.2, 0.05]:
            rows = pair(a, IDENTITY, ZERO, b, IDENTITY, [2 + gap, 0, 0])
            self.assertEqual(len(rows), int(-0.6 <= gap <= 0))
            if len(rows):
                self.assertAlmostEqual(rows[0, 0], gap)
        self.assertAlmostEqual(
            pair(a, IDENTITY, ZERO, b, IDENTITY, [2.05, 0, 0], margin=0.1)[0, 0], 0.05
        )

    def test_unreliable_local_normal_does_not_reverse_contact_or_cache(self):
        # Kernel-level fault injection only. Mimic a bad seam normal without
        # changing the boundary or admitting invalid solids to the simulator.
        cube = trimesh.creation.box([2, 2, 2])
        faces = cube.faces.copy()
        flank = cube.face_normals[:, 0] > 0.9
        faces[flank] = faces[flank, ::-1]
        a = Surface(cube.vertices, faces, np.empty((0, 3)))
        b = surface(cube, [[-1, 0, 0]])

        def probe(x, margin=0.15):
            return pair(a, IDENTITY, ZERO, b, IDENTITY, [x + 1, 0.1, 0.2], margin=margin)

        self.assertEqual(len(probe(0.3)), 0)  # Deeper than the contact band.
        for x in (0.5, 1.1):
            hit = probe(x)[0]
            self.assertAlmostEqual(hit[0], x - 1)
            np.testing.assert_allclose(hit[4:], [1, 0, 0], atol=1e-12)
        self.assertEqual(len(probe(1.1, margin=0)), 0)

    def test_folded_seam_on_closed_mesh_does_not_create_a_false_contact(self):
        # A very thin fold next to a convex corner can flip the local sign
        # without breaking the topology, as on the printed spool's axle.
        vertices = [[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]
        vertices.append([1 + 1e-6, 1 - 1e-6, 0])
        faces = [
            [1, 3, 0], [4, 1, 0], [0, 3, 2], [2, 4, 0], [1, 7, 3],
            [5, 1, 4], [5, 7, 1], [3, 7, 2], [6, 4, 2], [6, 5, 4],
            [7, 5, 6], [7, 8, 2], [8, 6, 2], [6, 8, 7],
        ]
        folded = trimesh.Trimesh(vertices, faces, process=False)
        self.assertTrue(folded.is_volume)
        a = surface(folded, np.empty((0, 3)))
        b = surface(trimesh.creation.box([2, 2, 2]), [[-1, -1, 0]])
        gap = pair(a, IDENTITY, ZERO, b, IDENTITY, [2.01, 2.12, 0.25], margin=0.2)
        self.assertAlmostEqual(gap[0, 0], np.hypot(0.01, 0.12), places=5)
        hit = pair(a, IDENTITY, ZERO, b, IDENTITY, [1.99, 1.88, 0.25])
        self.assertAlmostEqual(hit[0, 0], -0.01)

    def test_corner_and_edge_distances(self):
        cube = trimesh.creation.box([2, 2, 2])
        a = surface(cube, np.empty((0, 3)))
        b = surface(cube, [[-1, -1, -1]])
        for d in ([0.2, 0.1, 0], [0.1, 0.3, 0.2]):
            contact = pair(a, IDENTITY, ZERO, b, IDENTITY, np.add(2, d), margin=0.5)[0]
            self.assertAlmostEqual(contact[0], np.linalg.norm(d))
            np.testing.assert_allclose(contact[4:], d / np.linalg.norm(d))

    def test_hole_is_empty_and_inner_wall_contacts_shaft(self):
        ring = surface(trimesh.creation.annulus(2, 4, height=2, sections=64))
        shaft = surface(trimesh.creation.cylinder(1.8, height=6, sections=64))
        self.assertEqual(len(pair(ring, IDENTITY, ZERO, shaft, IDENTITY, ZERO)), 0)
        hits = pair(ring, IDENTITY, ZERO, shaft, IDENTITY, [0.3, 0, 0])
        self.assertLess(hits[0, 0], -0.09)
        self.assertLess(hits[0, 4], -0.95)

    def test_invalid_index_rejected_before_native_call(self):
        with self.assertRaises(ValueError):
            Surface(np.eye(3), [[0, 1, 2**32]], np.eye(3))
