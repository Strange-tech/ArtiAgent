"""Section- and load-dependent checks. No external meshes or printed assumptions."""
import json
import math
import unittest

import numpy as np
import trimesh

from verification.physics.elastic_pawl import evaluate, _equilibrium


def gear():
    # Eight symmetric lobes on a solid prismatic wheel.
    ang = np.arange(16)*math.tau/16
    r = np.tile([10., 11.], 8)
    xy = np.c_[r*np.cos(ang), r*np.sin(ang)]
    faces = [[16, i, (i+1) % 16] for i in range(16)]
    return trimesh.creation.extrude_triangulation(np.vstack((xy, [0, 0])), faces, height=2.)


class PawlTests(unittest.TestCase):
    def setUp(self):
        self.profile = dict(provisional_simulation=dict(youngs_modulus_mpa=1500.,
                            screening_tensile_stress_mpa=10.),
                            fabrication_constraints=dict(minimum_structural_wall_mm=1.6))
        self.spec = dict(outward=[1, 0, 0], toward_root=[0, 1, 0], root_mm=20.,
                         section_z_mm=.84, nose_half_mm=.3, mode="preloaded", steps=64)
        self.wheel = gear()

    def run_scan(self, x, **kw):
        arm = trimesh.creation.box([1.6, 20.3, 3.]).apply_translation([x+.8, 9.85, 1.])
        result = evaluate(self.wheel, arm, [0, 0, 0], [0, 0, 1], 8, "indexing_gear",
                          {**self.spec, **kw}, self.profile)
        json.dumps(result, allow_nan=False)
        return result

    def test_linear_tip_load_and_unilateral_support(self):
        p = _equilibrium(np.array([2.]), np.array([.5]), 2., 1., 8/3, False)
        self.assertAlmostEqual(p["input_n"], 1.)
        self.assertAlmostEqual(p["contact_n"], .5)
        self.assertAlmostEqual(p["moment_nmm"], 1.)
        self.assertAlmostEqual(p["energy_nmm"], .125)
        p = _equilibrium(np.array([2.]), np.array([1.5]), 2., 1., 8/3, False)
        self.assertEqual(p["contact_n"], 0.)
        self.assertEqual(p["energy_nmm"], 0.)

    def test_disabled_follower_cannot_explain_an_index(self):
        r = self.run_scan(11.4)
        self.assertTrue(r["no_load_clear"])
        self.assertIn("no_separating_barrier", r["issues"])
        self.assertEqual(r["forward_peak_nmm"], 0.)
        self.assertEqual(r["reverse_peak_nmm"], 0.)

    def test_preloaded_one_period_and_reversible_energy(self):
        r = self.run_scan(10.5)
        self.assertEqual(r["status"], "conditional")
        self.assertAlmostEqual(r["beam"]["thickness_mm"], 1.6)
        self.assertAlmostEqual(r["beam"]["width_mm"], 3.)
        self.assertGreater(r["forward_barrier_nmm"], 0)
        self.assertAlmostEqual(r["reverse_barrier_nmm"], r["forward_barrier_nmm"])
        self.assertGreater(r["peak_mpa"], 0)
        # An internal crest obstacle does not imply a blocked seating pose.
        self.assertFalse(r["no_load_clear"])
        self.assertFalse(r["calibrated"])
        self.assertGreater(r["tip_travel_mm"], 0.)
        self.assertLess(r["seat_tip_return_error_mm"], 1e-5)

    def test_press_and_keeper_are_distinct_controls(self):
        f = self.run_scan(11.4, mode="finger", stroke_mm=.8)
        k = self.run_scan(11.4, mode="keeper", press_at_mm=10., stroke_mm=.35)
        for r in (f, k):
            self.assertGreater(r["forward_peak_nmm"], 0.)
            self.assertTrue(r["no_load_clear"])
        self.assertEqual(np.ptp([p["input_n"] for p in f["trace"]]), 0.)
        self.assertGreater(np.ptp([p["input_n"] for p in k["trace"]]), 0.)

    def test_invalid_input_is_not_a_clear_sweep(self):
        for bad in (dict(root_mm=0), dict(section_z_mm=40), dict(outward=[1,1,1]),
                    dict(steps=1), dict(stroke_mm=2), dict(mode='fake'), dict(steps=True),
                    dict(press_at_mm=math.nan)):
            self.assertEqual(self.run_scan(11.4, **bad)["status"], "unknown")

    def test_asymmetric_steep_flank_does_not_certify_lock(self):
        from verification.manufacturing.pawl_coupons import fixture
        frame, wheel, spec = fixture("ratchet", [(0., 10.), (.4, 11.8), (2., 11.8), (14., 10.6)])
        r = evaluate(wheel, frame, [0, 0, 0], [0, 0, 1], 16, "ratchet",
                     {**spec, "steps": 64}, self.profile)
        self.assertEqual(r["status"], "conditional")
        self.assertIn("steep_flank_peaks_step_sensitive", r["issues"])
        self.assertGreater(r["reverse_peak_nmm"], r["forward_peak_nmm"])
        self.assertLess(r["first_touch_mm"], 0.)
        self.assertGreater(min(r["seat_gap_mm"]), 0.)


class HostPawlTests(unittest.TestCase):
    def setUp(self):
        from verification.manufacturing.pawl_coupons import fixture
        from pathlib import Path

        root = Path(__file__).resolve().parents[1]
        profile = json.loads((root / "synthesis/snap_profile.example.json").read_text())
        frame, wheel, spec = fixture("indexing_gear", [(0.,11.),(10.,12.4),(12.5,12.4)])
        self.meshes = dict(frame=frame, wheel=wheel)
        self.source = dict(links=["base","tip"], joints=[dict(
            name="pivot",parent="base",child="tip",type="revolute",
            axis=[0,0,1],origin_mm=[0,0,0],limits=[0.,math.pi/8])])
        self.plan = dict(parts={"frame":"base","wheel":"tip"},
                         joint_protocols={"pivot":dict(family="indexing_gear",parameters=dict(teeth=16),
                                                     parts=dict(stator="frame",wheel="wheel"))},
                         joint_operations={"pivot":dict(protocol="positive_lock",operation="turn")})
        self.host = dict(joint_use={"pivot":dict(intent="hold_angle")},
                         pawl_probe=dict(joint="pivot",profile=profile,spec=dict(spec,steps=64)))

    def test_work_and_return_are_separate_from_static_holding(self):
        from verification.physics.operation import evaluate_operations, summary
        from verification.manufacturing.pawl_coupons import _assembly
        assembly = _assembly(self.meshes["frame"], self.meshes["wheel"])
        self.assertEqual(assembly["status"], "pass")
        op = evaluate_operations(self.meshes, self.plan, self.source, self.host)
        row = op["joints"][0]
        self.assertEqual(row["holding_status"], "unknown")
        probe = row["elastic_pawl"]
        self.assertTrue(probe["forward_barrier_nmm"] > 0 and probe["reverse_barrier_nmm"] > 0)
        self.assertEqual(probe["seat_forces_n"], [0.,0.])
        self.assertEqual(len(probe["trace"]),65)
        self.assertNotIn("trace",summary(op)["joints"][0]["elastic_pawl"])

    def test_host_measurement_cannot_switch_family_or_law(self):
        from verification.physics.operation import validate_plan, validate_use
        from verification.physics.elastic_pawl import measured_probe
        self.host["pawl_probe"]["spec"]["calibrated"] = True
        with self.assertRaises(ValueError):
            validate_use(self.host,self.source)
        self.plan["joint_protocols"]["pivot"]["family"] = "hirth"
        with self.assertRaises(ValueError):
            validate_plan(self.plan,self.host)
        self.plan["parts"]["wheel"]="base"
        item = measured_probe(self.meshes,self.plan,self.source,self.host["pawl_probe"],None)
        self.assertEqual(item["status"], "unknown")
