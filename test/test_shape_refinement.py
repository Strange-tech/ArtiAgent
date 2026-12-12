import unittest
import numpy as np
import manifold3d as md
from verification.refinement.ranking import rank
from verification.refinement.directions import extend, options
from verification.shape_preservation import compare
from verification.finite_motion.tolerance import sensitivity
from verification.finite_motion.paths import edge


class ShapeTests(unittest.TestCase):
    def test_identical_and_recess(self):
        a = md.Manifold.cube([20] * 3, center=True)
        b = a - md.Manifold.cube([8] * 3, center=True).translate([0, 0, 9])
        self.assertEqual(compare(a, a, [0] * 3, 20, 21)["visible_change_pct"], 0)
        q = compare(a, b, [0] * 3, 20, 21)
        self.assertGreater(q["visible_change_pct"], 0)
        self.assertAlmostEqual(q["views"][0]["silhouette_xor_mm2"], 0, places=5)
        self.assertGreater(q["removed_cm3"], 0)

    def test_hidden_and_outside_window(self):
        a = md.Manifold.cube([20] * 3, center=True)
        hollow = a - md.Manifold.cube([6] * 3, center=True)
        q = compare(a, hollow, [0] * 3, 20, 19)
        self.assertEqual(q["visible_change_pct"], 0)
        self.assertGreater(q["edited_cm3"], 0)
        self.assertGreater(
            compare(a, a + a.translate([100, 0, 0]), [0] * 3, 15, 19)[
                "mean_silhouette_xor_mm2"
            ],
            0,
        )

    def test_direction_and_caps(self):
        box = np.array([[-1] * 3, [1] * 3], float)
        new = extend(box, box, 20, {"-x": 2, "+z": 3})
        self.assertEqual(new.tolist(), [[-3, -1, -1], [1, 1, 4]])
        for f in ({"+x": 21}, {"x": 1}, {"-z": float("nan")}, {"-z": -1}, {}):
            with self.assertRaises(ValueError):
                extend(box, box, 20, f)
        ev = dict(
            status="conditionally_infeasible",
            gap_mm=0.2,
            path=[edge([0.02, 0, 0], [0] * 3)],
        )
        directions = options(box, box, 20, np.zeros(3), np.array([0, 0, 1]), ev)
        self.assertEqual({r["face"] for r in directions}, {"-y", "+y", "-z", "+z"})
        self.assertFalse(options(box, box, 20, np.zeros(3), np.array([0, 0, 1]), {}))

    def test_frontier_does_not_gate_at_one(self):
        def item(name, u, change, bad=False):
            return dict(
                snapshot=name,
                family=name,
                regressions=["lost_stop"] if bad else [],
                off_axis="bounded" if u and u <= 1 else "unresolved",
                hard_arc="violated",
                lower_mm=0.5,
                upper_mm=u,
                appearance=dict(
                    visible_change_pct=change,
                    mean_silhouette_xor_mm2=change,
                    edited_cm3=change,
                ),
            )

        results = rank(
            [
                item("large", 0.9, 8),
                item("compact", 1.2, 2),
                item("worse", 1.3, 3),
                item("empirical", None, 5),
                item("lost", 0.4, 1, True),
            ]
        )
        self.assertEqual(
            {v["family"] for v in results if v["observed_frontier"]},
            {"large", "compact", "empirical"},
        )

    def test_sensitivity_is_three_valued(self):
        c = dict(origin_mm=[0] * 3, landmarks_mm=[[500, 0, 0]])
        self.assertEqual(sensitivity(c, 1.01, 2.0)["fixed"], {})
        s = sensitivity(c, 1.01, 2.0, levels=(1., 1.5, 2.))
        self.assertEqual(
            list(s["fixed"].values())[:3],
            ["violation", "unknown", "within_numerical_bound"],
        )
        self.assertAlmostEqual(s["scaled_mm"], 2.18166, places=4)
        self.assertEqual(sensitivity(c, 0.5, None)["scaled_status"], "unknown")
        self.assertEqual(sensitivity(c, 2, 1)["scaled_status"], "inconsistent")

    def test_opposed_faces_tighten_tilt(self):
        from verification.finite_motion.sleeve import sleeve
        import trimesh

        shaft = trimesh.creation.cylinder(6, 114, sections=96)
        rings = [
            trimesh.creation.annulus(6, 90, 6, sections=96).apply_translation(
                [0, 0, s * 53.21]
            )
            for s in [-1, 1]
        ]
        m = dict(
            sleeve=trimesh.creation.annulus(6.21, 89, 100, sections=96),
            shaft=shaft,
            below=rings[0],
            above=rings[1],
        )
        v = sleeve(
            m,
            ["sleeve"],
            [0] * 3,
            [0, 0, 1],
            [[500, 0, 0], [0, 10, 2], [0, 12, 3]],
            [-np.pi, np.pi],
        )
        self.assertLess(v["sin_tilt_upper"], v["shaft_only_sin_tilt_upper"])
        self.assertGreater(v["upper_mm"], 1.0)
