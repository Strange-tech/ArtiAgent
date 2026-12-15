"""Small synthetic specimens isolate the reduced model from restricted designs."""
import unittest
import numpy as np
import trimesh
import manifold3d as md

from synthesis.snap_fit import declaration,validate_profile
from verification.physics.snap_contact import simulate,attach
from tempfile import TemporaryDirectory
from pathlib import Path


def profile(mode="squeeze"):
    return dict(snap_task=mode,snap_profile=dict(
        manufacturing=dict(wall_loops=4,joint_infill_ratio=1,nozzle_temperature_c=220,
            bed_temperature_c=55,layer_height_mm=.2,nozzle_diameter_mm=.4),
        material_reference={"density_kg_m3":1240},
        fabrication_constraints=dict(radial_clearance_mm=.25,axial_clearance_mm=.3,minimum_structural_wall_mm=1.6),
        provisional_simulation=dict(youngs_modulus_mpa=1500,screening_tensile_stress_mpa=10,
            friction_sensitivity_range=[.1,.5],friction_coefficient=.3)))


def specimen(pad=14):
    def mesh(b):
        m=b.to_mesh64()
        return trimesh.Trimesh(m.vert_properties[:,:3],m.tri_verts)
    def block(x,y,z,w,b,h):
        return md.Manifold.cube([w,b,h],True).translate([x,y,z])
    base=block(0,0,-1,15,8,2)
    for side in (-1,1):
        base+=block(side*3.5,0,7.5,1.6,4,15)
        base+=block(side*4.44,0,11.9,.82,4,1)
    socket=block(0,0,10,16,10,2)-block(0,0,10,9.25,6,5)
    return dict(tip=mesh(base),base=mesh(socket)),dict(
        parts=dict(tip="tip",base="base"),
        joint_protocols=dict(joint=dict(family="conical_snap",parts=dict(socket="base",plug="tip"))),
        snap_fit=dict(mode="squeeze",flex_part="tip",press_z_mm=pad,phi_deg=0,petals=2),
        assembly=[dict(part="base"),dict(part="tip",insert=[0,0,1])])


class TestSnapPath(unittest.TestCase):
    def test_press_and_release(self):
        meshes,plan=specimen()
        r=simulate(meshes,plan,profile(),True)
        self.assertEqual(r["rigid_remainder"]["state"],"clear")
        self.assertIn("unresolved_lead_in",r["issues"])
        self.assertEqual(r["status"],"review")
        self.assertAlmostEqual(r["geometry"]["required_deflection_mm"],.225,places=3)
        self.assertGreater(r["press_n_total"],0.)
        self.assertLess(r["press_assisted_extraction_n"]["0.3"],r["unassisted_removal_n"]["0.3"])
        self.assertGreater(r["unassisted_removal_n"]["0.3"],0.)
        self.assertEqual(r["frames"][-1]["tip_mm"],0.)
        self.assertEqual(r["residual_set_mm"],None)
        self.assertFalse(r["calibrated"])
        self.assertGreater(r["insertion_n"]["0.5"],r["insertion_n"]["0.1"])

    def test_edge_probe(self):
        m,p=specimen()
        from verification.solids import solid
        rib=md.Manifold.cube([.35,.4,1.5],True).translate([4.575,1.65,10])
        cut=(solid(m["base"])+rib).to_mesh64()
        m["base"]=trimesh.Trimesh(cut.vert_properties[:,:3],cut.tri_verts)
        r=simulate(m,p,profile(),True)
        self.assertAlmostEqual(r["geometry"]["required_deflection_mm"],.45,places=3)
        self.assertIn("check_radial_fit",r["issues"])
        self.assertIn("force_sensitivity",r)

    def test_no_invented_actuator(self):
        m,p=specimen(pad=10)
        with self.assertRaisesRegex(ValueError,"exposed"):
            simulate(m,p,profile(),False)
        with self.assertRaises(ValueError):
            declaration(p,"pull")

    def test_geometry_first(self):
        m,p=specimen()
        p["snap_fit"]["petals"]=4
        with self.assertRaises(ValueError):
            simulate(m,p,profile(),False)
        p["snap_fit"]["petals"]=2
        p["snap_fit"]["status"]="pass"
        with self.assertRaises(ValueError):
            declaration(p,"squeeze")

    def test_host_and_trace(self):
        import hashlib,json
        m,p=specimen()
        bad=profile()
        bad["snap_profile"]["provisional_simulation"]["friction_sensitivity_range"]=[.1,.2]
        with self.assertRaises(ValueError):
            validate_profile(bad)
        with TemporaryDirectory() as folder:
            report={}
            attach(report,m,p,profile(),False,Path(folder))
            r=report["snap_contact"]
            data=(Path(folder)/r["trace"]).read_bytes()
            self.assertEqual(hashlib.sha256(data).hexdigest(),r["trace_sha256"])
            self.assertEqual(json.loads(data)["geometry"]["flex_part"],"tip")

