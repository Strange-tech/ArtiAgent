"""Initial FK placement and local drive planning on small analytic solids."""
import json
import math
import unittest

import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

from verification.physics.local_geometry import body_poses, check_start, proximity_profile


def mapped(pose, point):
    q = np.array(pose)
    return Rotation.from_quat(q[[4, 5, 6, 3]]).apply(point) + q[:3]


def slide():
    joint = dict(name="slide", parent="base", child="tab", type="prismatic",
                 limits=[-5, 5], origin_mm=[0, 0, 0], axis=[1, 0, 0])
    return dict(links=dict(base={}, tab={}), joints=[joint]), dict(parts=dict(a="base", b="tab"))


def box(x=0., size=1.):
    return trimesh.creation.box(extents=[size]*3).apply_translation([x, 0., 0.])


class LocalGeometry(unittest.TestCase):
    def test_coupled_tree_off_origin_rotations_unordered_links_and_fused_part(self):
        source, plan = slide()
        source["links"].update(shaft={}, cap={})
        source["joints"][0]["parent"] = "cap"
        source["joints"].extend([
            dict(name="lock", type="fixed", parent="shaft", child="cap"),
            dict(name="wheel", type="revolute", parent="base", child="shaft",
                 axis=[0, 0, 1], origin_mm=[10, 0, 0], limits=[-30, 30]),
        ])
        plan.update(fused={"cap": "thread"})
        plan["parts"].update(thread="shaft", screw="shaft", keeper="tab")
        poses = body_poses(plan, source, {"wheel": 4.5*math.pi, "slide": 2.})
        self.assertEqual(poses["a"], [0., 0., 0., 1., 0., 0., 0.])
        self.assertEqual(poses["screw"], poses["thread"])
        self.assertEqual(poses["keeper"], poses["b"])
        np.testing.assert_allclose(mapped(poses["screw"], [11, 0, 0]), [10, 1, 0], atol=1e-10)
        np.testing.assert_allclose(mapped(poses["b"], [11, 0, 0]), [10, 3, 0], atol=1e-10)
        json.dumps(poses, allow_nan=False)

    def test_intermediate_stage_receives_only_coordinate_prefix(self):
        source, plan = slide()
        source["joints"][0].update(type="cylindrical", axes=[[1, 0, 0], [1, 0, 0]],
                                   limits=[[-5, 5], [-2, 2]], coordinate_units=["mm", "rad"])
        plan["parts"].update(sleeve="tab")
        plan["joint_stages"] = {"slide": {"sleeve": 1}}
        poses = body_poses(plan, source, {"slide": [3., math.pi / 2]})
        np.testing.assert_allclose(mapped(poses["sleeve"], [0, 1, 0]), [3, 1, 0], atol=1e-10)
        np.testing.assert_allclose(mapped(poses["b"], [0, 1, 0]), [3, 0, 1], atol=1e-10)

    def test_clear_touch_and_overlap_are_distinct_and_immutable(self):
        source, plan = slide()
        meshes = dict(a=box(), b=box(2))
        original = meshes["b"].vertices.copy()
        for x, expected in [(0, "clear"), (-1, "unknown"), (-1.5, "blocked")]:
            result = check_start(meshes, plan, source, {"slide":x})
            self.assertEqual(result["status"], expected)
            if expected == "clear":
                self.assertAlmostEqual(result["min_gap_mm"], 1.)
            else:
                self.assertEqual(result["findings"][0]["parts"], ["a", "b"])
            json.dumps(result, allow_nan=False)
        np.testing.assert_array_equal(original, meshes["b"].vertices)

    def test_nested_solid_cannot_pass_on_positive_boundary_separation(self):
        source, plan = slide()
        result = check_start(dict(a=box(size=4), b=box(4)), plan, source, {"slide":-4.})
        self.assertEqual(result["status"], "blocked")
        self.assertAlmostEqual(result["findings"][0]["volume_mm3"], 1.)

    def test_missing_or_invalid_data_withholds_clearance(self):
        source, plan = slide()
        for coord in ({"typo":0}, {"slide":float("nan")}, {"slide":9.}, {"slide":False}):
            self.assertEqual(check_start(dict(a=box(), b=box(2)), plan, source, coord)["status"], "unknown")
        self.assertEqual(check_start(dict(a=box()), plan, source, {})["status"], "unknown")
        with self.assertRaises(ValueError):
            proximity_profile(dict(a=box()), plan, source, [{}])

    def test_fixed_group_exclusion_does_not_suppress_start_check(self):
        source, plan = slide()
        plan["parts"].update(c="base")
        meshes = dict(a=box(), b=box(3), c=box(0.25))
        rows = proximity_profile(meshes, plan, source, [{"slide":1}, {}, {"slide":-1}], radius_mm=2)
        self.assertNotIn(("a", "c"), rows[1])
        self.assertNotIn(("a", "b"), rows[0])
        self.assertAlmostEqual(rows[1]["a", "b"], 2.)
        self.assertAlmostEqual(rows[2]["a", "b"], 1.)
        self.assertEqual(check_start(meshes, plan, source, {})["status"], "blocked")
        rest = proximity_profile(meshes, plan, source, [{}], include_stationary=True)
        self.assertEqual(rest[0], rows[1])
