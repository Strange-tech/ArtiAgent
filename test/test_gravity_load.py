"""Analytic checks of C2's static holding demand in SI units."""
import math
import unittest

import trimesh

from verification.physics.gravity_load import gravity_loads


WEIGHT = 1.26e-3 * 9.81  # 10 mm cube of solid PLA


def cube(x, y=0., z=0.):
    return trimesh.creation.box(extents=[10.] * 3).apply_translation([x, y, z])


def pivot(name, parent, child, x=0.):
    return dict(name=name, type="revolute", parent=parent, child=child,
                origin_mm=[x, 0., 0.], axis=[0., 1., 0.], limits=[0., math.pi / 2])


class GravityLoad(unittest.TestCase):
    def test_tree_with_hardware_fixed_descendant_and_branch(self):
        joints = [pivot("tilt", "arm", "head", 100),
                  dict(name="fixed", type="fixed", parent="head", child="shade"),
                  pivot("other", "base", "sibling"),
                  pivot("shoulder", "base", "arm")]
        src = dict(links=dict.fromkeys(["base", "arm", "head", "shade", "sibling"]), joints=joints)
        meshes = dict(base=cube(0.), arm=cube(50.), head=cube(120.), screw=cube(100.),
                      flange=cube(140.), sibling=cube(-150.))
        plan = dict(parts=dict(base="base", arm="arm", head="head", screw="head",
                               flange="shade", sibling="sibling"),
                    assembly=[dict(part="screw", thread=dict(receiver="head"))])
        loads = gravity_loads(meshes, plan, src)
        self.assertEqual(set(loads), {"shoulder", "tilt", "other"})
        self.assertAlmostEqual(loads["shoulder"]["rest_nm"], WEIGHT * .410)
        self.assertAlmostEqual(loads["tilt"]["rest_nm"], WEIGHT * .060)
        self.assertAlmostEqual(loads["other"]["rest_nm"], -WEIGHT * .150)
        self.assertEqual(loads["tilt"]["carried_parts"], ["flange", "head", "screw"])
        self.assertIn("lower bound", loads["tilt"]["scope"])
        del meshes["flange"], plan["parts"]["flange"]
        plan["fused"] = {"shade": "head"}
        self.assertAlmostEqual(gravity_loads(meshes, plan, src)["tilt"]["rest_nm"], WEIGHT * .020)

    def test_gravity_in_moving_frame_and_prismatic_offset(self):
        # At +90 deg about y the slider points down and the child's originally
        # vertical lever becomes horizontal, aligned with world x.
        slider = dict(pivot("slide", "arm", "rail"), type="prismatic",
                      axis=[1., 0., 0.], limits=[0., 40.])
        src = dict(links=dict.fromkeys(["base", "arm", "rail", "end"]),
                   joints=[pivot("lift", "base", "arm"), slider,
                           dict(pivot("tip", "rail", "end"), limits=[-.2, 0.])])
        plan = dict(parts={k: k for k in src["links"]})
        meshes = dict(base=cube(0.), arm=cube(0., y=20.), rail=cube(0., y=40.),
                      end=cube(0., z=100.))
        loads = gravity_loads(meshes, plan, src)
        self.assertAlmostEqual(loads["slide"]["rest_n"], 0.)
        self.assertAlmostEqual(loads["slide"]["peak_abs_n"], 2 * WEIGHT)
        self.assertIsNone(loads["slide"]["peak_abs_nm"])
        self.assertAlmostEqual(loads["tip"]["peak_abs_nm"], .100 * WEIGHT)
        self.assertAlmostEqual(loads["tip"]["rest_nm"], 0.)
        self.assertEqual(loads["lift"]["pose"]["slide"], 40.)
        self.assertGreater(loads["lift"]["peak_abs_nm"], .120 * WEIGHT)

    def test_invalid_mass_or_owner_does_not_silently_reduce_load(self):
        src = dict(links={"base": {}, "arm": {}}, joints=[pivot("a", "base", "arm")])
        meshes = dict(base=cube(0.), arm=cube(50.), screw=cube(100.))
        plan = dict(parts=dict(base="base", arm="arm", screw="base"),
                    assembly=[dict(part="screw", thread=dict(receiver="arm"))])
        self.assertEqual(gravity_loads(meshes, plan, src)["a"]["status"], "unknown")
        plan["parts"]["screw"] = "arm"
        self.assertEqual(gravity_loads(meshes, plan, src)["a"]["status"], "measured")
        del meshes["screw"]
        self.assertIsNone(gravity_loads(meshes, plan, src)["a"]["peak_abs_nm"])

    def test_large_tree_and_continuous_poses(self):
        src = dict(links={str(i): {} for i in range(10)},
                   joints=[dict(pivot(str(i), "0", str(i)), type="continuous") for i in range(1, 10)])
        plan = dict(parts={k: k for k in src["links"]})
        meshes = {k: cube(float(k) * 10.) for k in src["links"]}
        loads = gravity_loads(meshes, plan, src)
        self.assertLess(loads["1"]["samples"], 3000)
        self.assertAlmostEqual(loads["9"]["peak_abs_nm"], WEIGHT * .09)
