import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image

from verification.refinement.preference_views import render_pair


def assembly(kind="revolute", size=1.0):
    meshes = {
        "body": trimesh.creation.box([3, 2, 1]),
        "tip": trimesh.creation.box([size, 1, 2]).apply_translation([1, 0, 2]),
        "cap": trimesh.creation.box([size, 1, 1]).apply_translation([1, 0, 4]),
    }
    joint = dict(name="pivot", type=kind, parent="body", child="tip",
                 origin_mm=[1, 0, .75], axis=[0, 1, 0], limits=[-1, .5])
    return meshes, dict(parts={n: n for n in meshes}), dict(
        joints=[joint, dict(name="fixed", type="fixed", parent="tip", child="cap")]
    )


class PreferenceViews(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.out = Path(tmp.name) / "view.png"

    def test_shared_cameras_and_exact_swap(self):
        a, b = assembly(), assembly(size=3)
        frozen = a[0]["tip"].vertices.copy()
        result = render_pair(a, b, "pivot", self.out)
        json.dumps(result, allow_nan=False)
        self.assertEqual(result["views"], ["assembly", "joint", "side", "endpoint"])
        endpoint = result["poses"]["endpoint"]
        self.assertEqual((endpoint["position"], endpoint["unit"]), (-1, "rad"))
        pivot = [1, 0, .75, 1]
        np.testing.assert_allclose(np.array(endpoint["child_subtree_matrix"]) @ pivot, pivot)
        np.testing.assert_array_equal(a[0]["tip"].vertices, frozen)
        with Image.open(self.out) as image:
            rows = np.split(np.asarray(image)[48:, 50:], 2)
        self.assertFalse(np.array_equal(*rows))
        self.assertEqual(result, render_pair(b, a, "pivot", self.out))
        with Image.open(self.out) as image:
            swapped = np.split(np.asarray(image)[48:, 50:], 2)
        for row, other in zip(rows, reversed(swapped)):
            self.assertLess(row.min(), 240)
            np.testing.assert_array_equal(row, other)

    def test_prismatic_and_identical_rows(self):
        a = assembly("prismatic")
        view = render_pair(a, a, "pivot", self.out)
        end = view["poses"]["endpoint"]
        self.assertEqual(end["unit"], "mm")
        np.testing.assert_allclose(np.array(end["child_subtree_matrix"])[:3, 3], [0,-1,0])
        with Image.open(self.out) as image:
            np.testing.assert_array_equal(*np.split(np.asarray(image)[48:, 50:], 2))

    def test_no_invented_pose_or_missing_parts(self):
        a = assembly("fixed")
        result = render_pair(a, a, "pivot", self.out)
        self.assertNotIn("endpoint", result["views"])
        self.assertTrue(result["endpoint_omitted"])
        with self.assertRaises(ValueError):
            render_pair(a, a, "unknown", self.out)
        del a[0]["tip"]
        with self.assertRaises(ValueError):
            render_pair(a, a, "pivot", self.out)
