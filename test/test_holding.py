import json
import math
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from verification.physics.holding import holding_trials


def fixture(kind="revolute", limits=(0., math.pi / 2)):
    return dict(
        fixture="base", bodies=dict.fromkeys(("base", "arm", "cap")),
        gravity_m_s2=[0., 0., -9.81],
        targets=[dict(name="j", parent="base", child="arm", type=kind, limits=limits,
                      origin_mm=[2., 1., 0.], axis=[0., 0., 1.],
                      monitors={"cap": {"reference": "arm"}})],
    )


def pose(angle, pivot, shift=(0., 0., 0.)):
    r = Rotation.from_euler("z", angle, degrees=True)
    t = pivot - r.apply(pivot) + np.array(shift)
    return [*t.tolist(), *r.as_quat()[[3, 0, 1, 2]].tolist()]


def record(initial, end, duration, error=None):
    return dict(
        outcome="inconclusive" if error else "completed", reason=error,
        trace=[dict(t=0., poses=initial), dict(t=duration, poses=end)],
    )


class HoldingTests(unittest.TestCase):
    def test_no_actuator_and_opposite_torques_with_control(self):
        spec = fixture()
        pivot = spec["targets"][0]["origin_mm"]
        calls = []

        def run(gravity, duration_s, *, initial, effort):
            self.assertEqual(gravity, spec["gravity_m_s2"])
            self.assertEqual(duration_s, .30)
            self.assertEqual(initial["base"], [0, 0, 0, 1, 0, 0, 0])
            self.assertEqual(initial["arm"], initial["cap"])
            np.testing.assert_allclose(initial["arm"], pose(45., pivot))
            calls.append(effort)
            angle = 50. + (effort[1] * 3000 if effort else 0.)
            end = {**initial, "arm": pose(angle, pivot, [3., 4., 2.])}
            return record(initial, end, duration_s)

        rows = holding_trials(spec, run)
        joint = spec["targets"][0]
        self.assertEqual(calls, [None, (joint, .001), (joint, -.001)])
        self.assertEqual([r["case"] for r in rows], ["gravity", "positive", "negative"])
        self.assertEqual([r["outcome"] for r in rows], ["completed"] * 3)
        np.testing.assert_allclose([r["end_drift"] for r in rows], [5., 8., 2.])
        np.testing.assert_allclose([r["delta_vs_gravity"] for r in rows], [0., 3., -3.])
        self.assertAlmostEqual(rows[1]["peak_abs_drift"], 8.)
        self.assertAlmostEqual(rows[1]["peak_off_axis_mm"], 5.)
        self.assertAlmostEqual(rows[1]["peak_pivot_translation_mm"], math.sqrt(29))
        self.assertEqual(rows[1]["load_unit"], "Nm")
        self.assertEqual(rows[1]["unit"], "deg")
        self.assertEqual(rows[1]["target"], [0., 90.])
        self.assertAlmostEqual(rows[1]["trace"][-1]["q"], 53.)
        json.dumps(rows, allow_nan=False)

    def test_owner_and_subtree_initialization_and_moving_parent(self):
        spec = fixture(limits=(-.5, .5))
        spec["targets"].append(dict(
            name="tilt", parent="arm", child="head", type="revolute",
            limits=[0., math.pi / 2], origin_mm=[3., 1., 0.], axis=[0., 0., 1.]
        ))
        spec["bodies"].update(head=None, keeper=None)
        spec["owners"] = dict(keeper="head")

        def run(gravity, seconds, *, initial, effort):
            self.assertEqual(initial["keeper"], initial["head"])
            if initial["head"] == initial["arm"]:
                return record(initial, initial, seconds)
            self.assertNotEqual(initial["arm"], initial["keeper"])
            # The parent and head rotate together by 80 degrees in the world.
            end = dict(initial)
            r = Rotation.from_euler("z", 80., degrees=True)
            for part, angle in (("arm", 80.), ("head", 125.)):
                xyz = r.apply(initial[part][:3]) + [7., 4., 3.]
                end[part] = pose(angle, [0., 0., 0.], xyz)
            return record(initial, end, seconds)

        rows = holding_trials(spec, run)
        self.assertEqual(len(rows), 6)
        self.assertEqual(rows[0]["initial_at"], 0.)
        self.assertEqual(rows[3]["initial_at"], 45.)
        self.assertAlmostEqual(rows[3]["peak_abs_drift"], 0.)
        self.assertAlmostEqual(rows[3]["peak_pivot_translation_mm"], 0.)

    def test_slider_and_partial_records(self):
        spec = fixture("prismatic", (-8., 0.))

        def run(gravity, seconds, *, initial, effort):
            self.assertEqual(initial["arm"][:3], [0., 0., -4.])
            load = effort[1] if effort else 0.
            end = {**initial, "arm": [0., 0., -4. + load * 50., 1., 0., 0., 0.]}
            return record(initial, end, seconds, "guard" if load < 0 else None)

        gravity, pos, neg = holding_trials(spec, run)
        self.assertEqual(pos["load_unit"], "N")
        self.assertEqual(pos["unit"], "mm")
        self.assertEqual(gravity["end_drift"], 0.)
        self.assertEqual(pos["observed"], [-4., 1.])
        self.assertEqual(pos["upper_extra"], 1.)
        self.assertEqual(pos["peak_off_axis_mm"], 0.)
        self.assertEqual(neg["outcome"], "inconclusive")
        self.assertEqual(neg["lower_extra"], 1.)
        self.assertIsNone(neg["delta_vs_gravity"])

    def test_unwrapped_rotation_and_unavailable_control(self):
        spec = fixture("continuous", (0., math.tau))

        def run(gravity, seconds, *, initial, effort):
            if not effort:
                return dict(outcome="inconclusive", reason="guard", trace=[])
            seq = [dict(t=i * seconds / 4, poses={
                **initial, "arm": pose(i * 100., [2., 1., 0.])
            }) for i in range(5)]
            return dict(outcome="completed", reason=None, trace=seq)

        control, pos, neg = holding_trials(spec, run)
        self.assertEqual(control["reason"], "guard")
        self.assertIsNone(pos["target"])
        self.assertIsNone(neg["delta_vs_gravity"])
        self.assertAlmostEqual(pos["end_drift"], 400.)
        self.assertNotIn("upper_extra", pos)

    def test_bad_protocol(self):
        for option in ("duration_s", "force_n", "torque_nm"):
            for bad in (0., -1., math.nan, math.inf, True):
                with self.assertRaises(ValueError):
                    holding_trials(fixture(), None, **{option: bad})
