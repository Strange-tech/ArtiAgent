import unittest

import numpy as np
import trimesh

from verification.finite_motion.multi_paths import MultiScene
from verification.finite_motion.paths import Exhausted, edge

Z = [0., 0., 0.]


def box(x):
    return trimesh.creation.box().apply_translation([x, 0, 0])


def shift(x, y=0):
    return edge(Z, [x, y, 0])


class MultiPathsTest(unittest.TestCase):
    def scene(self):
        return MultiScene(
            {"child": box(-2), "key": box(2), "base": box(10)},
            ["child", "key"], Z, 100, connector="key",
        )

    def test_joint_crossing_is_rejected_despite_safe_endpoints(self):
        s = self.scene()
        # Both can reach the other side in isolation if their paths are
        # evaluated only at the endpoint. Together they pass through each other.
        step = {"child": shift(4), "connector": shift(-4)}
        self.assertNotEqual(s.check(s.rest(), step)["status"], "clear")
        self.assertEqual(s.recheck([step])["status"], "blocked")
        self.assertEqual(s.recheck([step])["parts"], ["child", "key"])

    def test_joint_clear_and_replay(self):
        s = self.scene()
        path = [{"child": shift(3)}, {"child": shift(0, 1), "connector": shift(0, -1)}]
        state = s.rest()
        for step in path:
            self.assertEqual(s.check(state, step)["status"], "clear")
            state = s.move(state, step)
        r = s.recheck(path)
        self.assertEqual(r["status"], "clear")
        for g, T in state.items():
            np.testing.assert_allclose(T, r["pose"][g])
        self.assertEqual(s.moving, ["child"])

    def test_connector_can_hit_ground(self):
        s = self.scene()
        self.assertEqual(s.recheck([{"connector": shift(12)}])["status"], "blocked")

    def test_rotational_intermediate_collision(self):
        s = MultiScene(
            {"child": box(-2), "key": box(2), "base": box(10)},
            ["child"], Z, 1000, connector="key",
        )
        step = {"child": edge([0, 0, np.pi], Z),
                "connector": edge([0, 0, -np.pi], Z)}
        self.assertNotEqual(s.check(s.rest(), step)["status"], "clear")
        self.assertNotEqual(s.recheck([step])["status"], "clear")

    def test_rigid_comotion_and_independent_replay_cache(self):
        s = self.scene()
        turn = edge([0, 0, 0.4], [0, 1, 0])
        step = {"child": turn, "connector": turn}
        self.assertEqual(s.check(s.rest(), step)["status"], "clear")
        first = s.recheck([step])
        self.assertEqual(first["status"], "clear")
        self.assertEqual(first["pairs"], 2)
        self.assertEqual(first, s.recheck([step]))
        self.assertNotEqual(s.recheck([{"child": shift(7)}])["status"], "clear")

    def test_multi_normals_and_budget(self):
        s = MultiScene({"slide": box(0), "rails": trimesh.util.concatenate(
            [box(-1.2), box(1.2)])}, ["slide"], Z, 0)
        with self.assertRaises(Exhausted):
            s.contacts(s.rest())
        s.budget = 20
        hints = s.contacts(s.rest())
        self.assertTrue(any(h.get("normal", [0])[0] > .99 for h in hints))
        self.assertTrue(any(h.get("normal", [0])[0] < -.99 for h in hints))
        old = s.calls
        self.assertEqual(s.contacts(s.rest()), hints)
        self.assertEqual(s.calls, old)

    def test_invalid_rest_and_unknown_group(self):
        s = MultiScene({"a": box(0), "b": box(0)}, ["a"], Z, 1)
        self.assertEqual(s.check(s.rest(), {"child": shift(1)})["status"], "unknown")
        with self.assertRaises(ValueError):
            s.move(s.rest(), {"missing": shift(1)})


if __name__ == "__main__":
    unittest.main()
