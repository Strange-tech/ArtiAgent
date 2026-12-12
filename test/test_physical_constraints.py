import math
import unittest

import trimesh as tm

from verification.refinement.counterexample import (
    guard,
    operating_cases,
    operation_regression,
    retention_edits,
)
from verification.finite_motion.bounds import bound
from verification.finite_motion.coverage import coverage
from verification.finite_motion.retention import retention

Z = [0, 0, 1]
src = dict(
    joints=[
        dict(
            name="pivot",
            type="revolute",
            axis=Z,
            origin_mm=[0] * 3,
            parent="base",
            child="arm",
            limits=[0, math.pi / 2],
        )
    ]
)
plan = dict(parts=dict(base="base", arm="arm"))


def box(size, pos):
    return tm.creation.box(size).apply_translation(pos)


class PhysicalConstraints(unittest.TestCase):
    def test_compensation(self):
        m = dict(
            base=box([0.35] * 3, [5 / math.sqrt(2)] * 2 + [0]),
            arm=box([0.35] * 3, [5, 0, 0]),
        )
        self.assertEqual(coverage(m, plan, src, "pivot")["status"], "fail")
        r = coverage(m, plan, src, "pivot", tracking_mm=0.8, offsets_mm=[[0, 0, 0.8]])
        self.assertEqual(r["status"], "pass")
        self.assertGreater(r["max_tracking_mm"], 0)
        self.assertEqual(coverage(m, plan, src, "pivot", budget=1)["status"], "unknown")

    def test_upper_and_budget(self):
        zs = (-6, 6)
        arm = tm.boolean.union(
            [
                tm.creation.icosphere(subdivisions=2, radius=3.1).apply_translation(
                    [0, 0, z]
                )
                for z in zs
            ]
            + [tm.creation.cylinder(radius=0.12, height=12)],
            engine="manifold",
        )
        base = tm.boolean.difference(
            [box([10, 10, 21], [0] * 3), box([0.5, 0.5, 22], [0] * 3)]
            + [box([6.32] * 3, [0, 0, z]) for z in zs],
            engine="manifold",
        )
        balls = [dict(part="arm", height_mm=z, radius_mm=2.99) for z in zs]

        def run(budget, limit=3.0):
            return bound(
                dict(arm=arm, base=base),
                plan,
                src,
                "pivot",
                [[1, 0, -6], [0, 1, 6], [0, 0, 0]],
                limit,
                "guides",
                balls,
                extent_mm=1.3,
                cells=13,
                refine=0,
                budget=budget,
            )

        self.assertEqual(run(30000)["status"], "pass")
        self.assertEqual(run(30000, None)["status"], "measured")
        self.assertIsNone(run(1)["global_upper_mm"])
        balls[0]["radius_mm"] = 4
        with self.assertRaises(ValueError):
            run(30000)

    def test_helix_and_initial_loss(self):
        m = dict(base=box([1, 1, 8], [4, 0, 0]), arm=box([1] * 3, [0] * 3))
        p = dict(
            assembly=[
                dict(
                    part="arm",
                    insert=[0, 0, -1],
                    thread=dict(origin_mm=[0] * 3, lead_mm=1, turns=3, hand="left"),
                )
            ]
        )
        r = retention(m, p, src, "arm", max_unwind_turns=1.5)
        self.assertEqual(r["status"], "unknown")
        self.assertNotIn("witness", r)
        removal = r["disassembly"]
        self.assertEqual(removal["status"], "pass")
        self.assertEqual(removal["witness"]["unwind_turns"], 3)
        self.assertLess(removal["witness"]["path"][0]["rotvec_rad"][2], 0)
        self.assertEqual(
            retention(m, p, src, "arm", mode="locked")["status"], "unknown"
        )
        r = retention(m, p, src, "arm", bands_mm=[[0, 1], [2, 3]], min_overlap_mm=0.2)
        self.assertEqual(r["witness"]["path"], [])
        self.assertEqual(r["status"], "fail")

    def test_reject_new_joint_failure(self):
        def row(state):
            return guard(
                dict(checks=[dict(stage="search", joint="other", status=state)])
            )

        self.assertTrue(row("fail") - row("unknown"))
        self.assertFalse(row("unknown") - row("fail"))


class PassiveTests(unittest.TestCase):
    def setUp(self):
        self.m = dict(pin=box([1] * 3, [0] * 3), base=box([6, 6, 1], [0, 0, -2]))
        self.plan = dict(pins=[dict(part="pin", axis=Z)])

    def check(self, g, **kwargs):
        return retention(
            self.m,
            self.plan,
            src,
            "pin",
            operation_profile=dict(gravity_m_s2=[g], hold_s=1),
            **kwargs,
        )

    def test_same_removable_pin_opposite_gravity(self):
        up = self.check([0, 0, 9.81])
        down = self.check([0, 0, -9.81])
        for r in (up, down):
            self.assertEqual(r["disassembly"]["status"], "pass")
        self.assertEqual(up["status"], "fail")
        self.assertEqual(up["witness"]["actuated_parts"], [])
        self.assertEqual(down["status"], "unknown")
        self.assertNotIn("witness", down)

    def test_functional_loss_before_separation(self):
        self.m["base"] = box([1, 1, 8], [4, 0, 0])
        r = self.check([0, 0, 9.81], bands_mm=[[0, 2], [0, 2]], min_overlap_mm=1)
        self.assertEqual(r["reason"], "axial_engagement")
        self.assertAlmostEqual(r["witness"]["first_boundary_mm"], 1.0)
        self.m["base"] = box([1, 1, 8], [1.05, 0, 0])
        self.assertEqual(self.check([0, 0, 9.81], budget=1)["status"], "unknown")

    def test_no_commanded_connector(self):
        for extra in (dict(torque=1), dict(cycle=dict(connector_angle=5))):
            with self.assertRaises(ValueError):
                retention(
                    self.m,
                    self.plan,
                    src,
                    "pin",
                    operation_profile=dict(gravity_m_s2=[Z], hold_s=1, **extra),
                )

    def test_operation_replay_keeps_directions_and_rejects_missing(self):
        a = operating_cases(dict(checks=[self.check([0, 0, 9.81])]))
        b = operating_cases(dict(checks=[self.check([0, 0, -9.81])]))
        self.assertTrue(operation_regression(a, b))
        self.assertTrue(operation_regression(a, {}))
        self.assertFalse(operation_regression(a, a))

    def test_repair_never_uses_deliberate_rotation(self):
        item = self.check([0, 0, -9.81])
        report = dict(checks=[dict(joint="pivot", stage="physical", retention=[item])])
        out = retention_edits(
            self.m,
            self.plan,
            report,
            "pivot",
            dict(moving=["arm"]),
            "base",
            [],
            1,
            0.2,
            2,
        )
        self.assertEqual(out, ([], []))

    def test_passive_contact_stops_fall(self):
        import numpy as np

        from verification.finite_motion.operation import profile
        from verification.physics.passive import screen

        m = dict(
            pin=box([2] * 3, [0] * 3),
            base=box([12, 12, 1], [0, 0, -2]),
            arm=box([1] * 3, [8, 0, 0]),
        )
        op = dict(
            status="pass",
            tracking_mm=0,
            joint="pivot",
            moving=["arm"],
            required_rad=[0, 0.4],
        )
        config = profile(
            dict(
                gravity_m_s2=[[0, 0, -9.81]],
                hold_s=0.5,
                cycle=dict(period_s=0.25, paired_control=True),
            )
        )
        r = screen(
            m,
            {},
            src,
            "pin",
            np.zeros(3),
            np.array([0, 0, -1]),
            1,
            op,
            config,
            dict(max_withdrawal_mm=0.2),
        )
        t = r["trials"][0]
        self.assertTrue(all(x["angle_rad"] == 0 for x in r["controls"][0]["trace"]))
        self.assertGreater(max(x["angle_rad"] for x in t["trace"]), 0.3)
        self.assertEqual(r["status"], "unknown")
        self.assertEqual(t["outcome"], "candidate_loss")
        self.assertGreater(t["contact_steps"][0], 0)
        self.assertAlmostEqual(t["final_axial_mm"], 0.5, delta=0.1)

    def test_imposed_release_is_only_sensitivity(self):
        from unittest.mock import patch

        from verification.finite_motion.physical import physical

        m = dict(base=self.m["base"], pin=self.m["pin"], arm=box([1] * 3, [6, 0, 0]))
        p = dict(
            parts=dict(base="base", arm="arm", pin="base"),
            assembly=[
                dict(
                    part="pin",
                    insert=Z,
                    thread=dict(origin_mm=[0] * 3, lead_mm=1, turns=2, hand="right"),
                )
            ],
        )
        with (
            patch(
                "verification.finite_motion.physical.displaced_search",
                return_value=dict(status="fail"),
            ),
            patch(
                "verification.finite_motion.physical.search",
                return_value=dict(
                    status="unknown",
                    lower_bound_mm=0,
                    contract=dict(moving=["arm"]),
                    rest_issues=[],
                ),
            ),
        ):
            r = physical(
                m,
                p,
                src,
                "pivot",
                [[6, 0, 0], [6, 1, 0], [6, 0, 1]],
                1,
                connectors=[dict(part="pin")],
                release_fractions=[0.1],
                enclosure={},
            )
        self.assertEqual(r["retention_status"], "unknown")
        self.assertEqual(r["system_play"], "unknown")
        self.assertTrue(r["imposed_release_sensitivity"][0]["diagnostic_only"])

    def test_gravity_witness_guides_local_stop(self):
        m = dict(
            base=box([2, 4, 4], [-1, 0, 0]),
            pin=box([1, 1, 1], [1.5, 0, 0]),
            arm=box([1] * 3, [6, 4, 0]),
        )
        p = dict(
            parts=dict(base="base", pin="base", arm="arm"),
            assembly=[
                dict(part="base"),
                dict(part="pin", insert=[-1, 0, 0]),
                dict(part="arm", insert=[-1, 0, 0]),
            ],
        )
        r = retention(
            m,
            p,
            src,
            "pin",
            outward=[-1, 0, 0],
            max_withdrawal_mm=0.8,
            operation_profile=dict(gravity_m_s2=[[-9.81, 0, 0]], hold_s=1),
        )
        self.assertEqual(r["status"], "fail")
        report = dict(checks=[dict(joint="pivot", stage="physical", retention=[r])])
        c = dict(moving=["arm"], origin_mm=[0] * 3, axis=Z, required_rad=[-0.01, 0.01])
        edits, signals = retention_edits(
            m, p, report, "pivot", c, "base", [[[-3] * 3, [3] * 3]], 0.2, 0.1, 1
        )
        self.assertTrue(edits, signals)
        self.assertEqual(edits[0]["moving"], "pin")
        a, b = edits[0]["box_mm"]
        pad = box([y - x for x, y in zip(a, b)], [(x + y) / 2 for x, y in zip(a, b)])
        m["base"] = tm.boolean.union([m["base"], pad], engine="manifold")
        new = retention(
            m,
            p,
            src,
            "pin",
            outward=[-1, 0, 0],
            max_withdrawal_mm=0.8,
            operation_profile=dict(gravity_m_s2=[[-9.81, 0, 0]], hold_s=1),
        )
        self.assertEqual(new["gravity_trials"][0]["check"]["status"], "blocked")
        self.assertEqual(new["status"], "unknown")
