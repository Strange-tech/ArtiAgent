"""The released index, engaged seat, and arbitrary-angle hold are distinct."""
import math
import unittest
from unittest.mock import patch

import numpy as np
import trimesh

from verification.physics.lock_profile import pawl_profile
from verification.physics.operation import evaluate_operations
from verification.physics.positive_lock import axial_profile, stations


class DiscreteLockTests(unittest.TestCase):
    def setUp(self):
        self.origin = np.zeros(3)
        self.axis = np.array([0., 0., 1.])
        self.seats = stations([0., math.pi/2], 4)
        self.src = dict(links=["base", "tip"], joints=[dict(
            name="turn", parent="base", child="tip", type="revolute",
            origin_mm=self.origin.tolist(), axis=self.axis.tolist(), limits=[0., math.pi/2])])
        self.contract = dict(joint_use={"turn":dict(intent="hold_angle")})
        self.plan = dict(parts={"frame":"base", "rotor":"tip"},
                         assembly=[dict(part="frame", print_with=["rotor"])],
                         joint_operations={"turn":dict(protocol="positive_lock", operation="push")},
                         joint_protocols={"turn":dict(family="hirth",
                                                      parts=dict(base="frame", face="rotor"),
                                                      parameters=dict(teeth=4))})
        self.meshes = {"frame":trimesh.creation.box([20,20,1]).apply_translation([0,0,-1.5]),
                       "rotor":trimesh.creation.box([2,2,1]).apply_translation([5,0,.5])}

    def probe(self):
        return evaluate_operations(self.meshes,self.plan,self.src,self.contract)["joints"][0]

    def test_discrete_grid_rejects_fraction_of_tooth(self):
        self.assertEqual(stations([-math.pi/2, math.pi/2], 4), [-math.pi/2, 0., math.pi/2])
        for limits, teeth in [([0.,.6],4), ([0.,0.],16), ([0.,math.pi/2],False)]:
            with self.assertRaises(ValueError):
                stations(limits, teeth)

    def test_flat_faces_do_not_imply_lock(self):
        result = self.probe()
        self.assertEqual(result["status"], "unknown")
        self.assertIsNone(result["discrete_lock"]["axial"]["seat_profile"])
        self.assertIn("seat-to-crest",result["reason"])

    def test_distinct_phase_relief_is_measured_separately(self):
        # Elevated land between successive seats. The tooth-free rotor
        # can descend 1 mm at the ends but only .2 between them.
        land = trimesh.creation.box([2,2,.8]).apply_translation([3.5,3.5,-.6])
        from verification.solids import solid
        body = (solid(self.meshes["frame"]) + solid(land)).to_mesh64()
        self.meshes["frame"] = trimesh.Trimesh(body.vert_properties[:,:3],body.tri_verts)
        r = axial_profile(self.meshes["rotor"],self.meshes["frame"],
                          self.origin,self.axis,self.seats,3)
        self.assertAlmostEqual(r["seat_profile"]["relief_mm"], .8, places=4)
        self.assertEqual(r["seat_profile"]["sign"], -1)
        result = self.probe()
        self.assertEqual(result["status"], "unknown")
        self.assertIn("Full dynamics",result["reason"])

    def test_release_cannot_substitute_for_a_pawl(self):
        self.plan["joint_protocols"]["turn"].update(
            family="ratchet",parts=dict(stator="frame",wheel="rotor"))
        result = self.probe()
        self.assertEqual(result["holding_status"],"unknown")
        self.assertEqual(result["discrete_lock"]["follower_section"]["status"],"unknown")

    def test_protocol_cannot_mask_unbound_roles(self):
        self.plan["joint_protocols"]["turn"]["parts"].update(face="frame")
        self.assertIn("Unbound",self.probe()["reason"])

    def test_section_distinguishes_round_and_toothed_edges(self):
        carrier = trimesh.creation.box([.6,.6,1]).apply_translation([0,6.5,0])
        smooth = trimesh.creation.cylinder(5.,1.,sections=128)
        s = pawl_profile(smooth,carrier,self.origin,self.axis,4)
        self.assertEqual(s["status"],"unknown")
        # Four rectangular corners, with the follower aligned to a recess.
        toothed = trimesh.creation.box([8,8,1])
        s = pawl_profile(toothed,carrier,self.origin,self.axis,4)
        self.assertEqual(s["status"],"conditional")
        self.assertAlmostEqual(s["adjacent_station_touch_mm"][0],2.2,places=3)
        self.assertAlmostEqual(s["relief_mm"],4*math.sqrt(2)-4,places=3)

    def test_result_is_not_implied_by_requested_load(self):
        self.contract["joint_use"]["turn"]["external_torque_nm"] = .003
        with patch("verification.physics.positive_lock.discrete_probe",
                   return_value=dict(status="unknown",reason="probe unavailable")) as probe:
            result = self.probe()
        self.assertAlmostEqual(probe.call_args.args[4], .003)
        self.assertEqual(result["status"],"unknown")

