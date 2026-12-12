import json
import tempfile
import unittest
import zipfile
from pathlib import Path
from unittest.mock import patch
from xml.etree import ElementTree as ET

import numpy as np
import trimesh

from generation.session import check_plan
from verification.assemblability import check_assembly
from verification.manufacturability import export_plates
from verification.manufacturing.plates import layout
from verification.manufacturing.route import clearance_rows, groups, print_units, route_evidence
from verification.solids import SurfaceDistances, solid


class PrintInPlace(unittest.TestCase):
    def setUp(self):
        self.meshes = {
            "ring": trimesh.creation.annulus(3, 6, 4, sections=48),
            "pin": trimesh.creation.cylinder(radius=2.5, height=4, sections=48),
        }
        self.plan = dict(parts={"ring":"ground", "pin":"spin"},
                         assembly=[dict(part="ring", print_with=["pin"])],
                         bed_mm=[180,180,180], print_in_place_gap_mm=.35)
        self.source = dict(joints=[dict(name="pivot",type="revolute")])

    def test_common_build_frame_and_shells_survive_3mf(self):
        self.meshes["pin"].apply_translation([.06, .08, .4])
        units, plan = print_units(self.meshes,self.plan)
        with tempfile.TemporaryDirectory() as d:
            folder, _ = export_plates(Path(d),units,plan)
            row = layout(folder,units,plan)
            self.assertEqual(row["status"],"pass")
            item, = row["plates"][0]["items"]
            self.assertEqual(item["members"],["ring","pin"])
            with zipfile.ZipFile(folder/row["plates"][0]["file"]) as z:
                xml = ET.fromstring(z.read("3D/3dmodel.model"))
            self.assertEqual(len(xml.findall(".//{*}item")),1)
            vertices = xml.findall(".//{*}vertex")
            xyz = np.array([[float(v.get(k)) for k in "xyz"] for v in vertices])
            np.testing.assert_allclose(xyz,units["ring"].vertices,atol=1e-12)
            stl = trimesh.load(folder/"ring.stl")
            shells = sorted(stl.split(),key=lambda m:m.volume,reverse=True)
            self.assertEqual(len(shells),2)
            np.testing.assert_allclose(shells[1].center_mass-shells[0].center_mass,[.06,.08,.4],atol=1e-5)

    def test_gap_inventory_and_frozen_policy(self):
        self.assertEqual(clearance_rows(self.meshes,self.plan)[0]["status"],"pass")
        self.assertEqual(clearance_rows(self.meshes,dict(self.plan,print_in_place_gap_mm=.6))[0]["status"],"fail")
        for steps in [[dict(part="ring",print_with=["pin"]),dict(part="pin")],
                      [dict(part="ring",print_with=["missing"])]]:
            with self.assertRaises(ValueError):
                groups(dict(self.plan,assembly=steps))
        with self.assertRaisesRegex(ValueError,"shared"):
            print_units(self.meshes,dict(self.plan,print_rotation_deg={"ring":[0,0,0],"pin":[0,90,0]}))
        with self.assertRaisesRegex(ValueError,"separate installation"):
            check_plan(dict(parts=self.plan["parts"],assembly=self.plan["assembly"]),
                       dict(fixed_plan=dict(separate_installation_required=True),gap_mm=[.3,.6]))

    def test_hybrid_sweeps_every_member_and_keeps_prior_members_as_obstacles(self):
        def box(x,z):
            return trimesh.creation.box([1,1,1]).apply_translation([x,0,z])
        meshes={"post":box(3,3),"carrier":box(0,0),"lug":box(3,0)}
        plan=dict(parts={k:k for k in meshes},assembly=[dict(part="post"),
                  dict(part="carrier",print_with=["lug"],insert=[0,0,-1])])
        def run():
            rows=check_assembly(meshes,plan,{n:solid(m) for n,m in meshes.items()},SurfaceDistances())
            return next(r for r in rows if r["stage"]=="assembly")
        self.assertEqual(run()["status"],"fail")
        plan["assembly"][1]["insert"]=[0,1,0]
        self.assertEqual(run()["status"],"pass")
        plan["assembly"]=[dict(part="carrier",print_with=["lug"]), dict(part="post",insert=[0,0,1])]
        self.assertEqual(run()["obstacle"],"lug")

    def test_observation_bound_to_build_and_cannot_override_failure(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            for n,m in self.meshes.items():m.export(root/(n+".stl"))
            report=dict(directory=d, checks=[dict(stage=s,status="pass") for s in
                ("geometry","assembly","plate_layout","print_export","build_volume","co_print_gap")])
            report["checks"] += [dict(stage="motion_range",joint="pivot",coverage="pass"),
                                 dict(stage="slice",status="pass",toolpath_sha256="a"*64)]
            path=root/"trials.json";path.write_text("{}")
            with patch.dict("os.environ",{"ARTIAGENT_PRINT_TRIALS_JSON":str(path)}):
                row=route_evidence(report,self.plan,self.source)
                self.assertEqual(row["status"],"unknown")
                path.write_text(json.dumps({row["trial_key"]:dict(specimen_id="synthetic-test",
                        support_removed=True,first_release=True,full_travel=True)}))
                self.assertEqual(route_evidence(report,self.plan,self.source)["status"],"pass")
                report["checks"][0]["status"]="fail"
                self.assertEqual(route_evidence(report,self.plan,self.source)["status"],"fail")
                report["checks"][0]["status"]="pass"
                report["checks"][-1]["toolpath_sha256"]="b"*64
                self.assertEqual(route_evidence(report,self.plan,self.source)["status"],"unknown")

    def test_compiler_exports_one_unit_and_requires_slice_evidence(self):
        from verification.compiler import compile_design
        from modeling.export import save

        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "inputs").mkdir()
            (root / "design.py").write_text("# geometry fixture")
            source = dict(links={owner:dict(visuals=[dict(module=n)]) for n,owner in self.plan["parts"].items()},
                          digest="coupon",joints=[dict(name="pivot",type="continuous",axis=[0,0,1],
                          origin_mm=[0,0,0],parent="ground",child="spin",limits=[-3.14159,3.14159])])
            save(root/"source.json",source)
            save(root/"plan.json",dict(self.plan,print_rotation_deg={"ring":[0,0,0]},
                 interfaces=[dict(parts=["ring","pin"],gap_mm=[.35,.65])]))
            for n,m in self.meshes.items():
                m.export(root/"inputs"/(n+".stl"))
            def render(work,out,name):
                self.meshes[name].export(out/(name+".stl"))
                return self.meshes[name], 0
            with patch("verification.compiler.render_part",side_effect=render), patch.dict(
                    "os.environ",{"BAMBU_MACHINE_JSON":""}):
                report=compile_design(root)
            route=report["fabrication_route"]
            self.assertEqual(route.get("mode"),"print_in_place",report["checks"][-2:])
            self.assertNotIn("wall_samples", route["gates"])
            self.assertEqual(route["gates"]["assembly"],"pass")
            self.assertEqual(route["gates"]["co_print_gap"],"pass")
            self.assertEqual(route["gates"]["slice"],"unknown")
            self.assertEqual(route["status"],"unknown")
            plate=Path(report["print_directory"])/"plate-01.3mf"
            with zipfile.ZipFile(plate) as z:
                xml=ET.fromstring(z.read("3D/3dmodel.model"))
            self.assertEqual(len(xml.findall(".//{*}item")),1)

    def test_host_can_disable_slicing_and_crash_stops_remaining_plates(self):
        import subprocess
        from verification.manufacturing.printing import slice_plates

        env = {k: "mock" for k in ("BAMBU_STUDIO_BIN","BAMBU_MACHINE_JSON",
                                   "BAMBU_PROCESS_JSON","BAMBU_FILAMENT_JSON")}
        with tempfile.TemporaryDirectory() as d, patch.dict("os.environ", env), patch("subprocess.run") as run:
            root = Path(d)
            with patch.dict("os.environ", {"ARTIAGENT_SKIP_SLICING":"1"}):
                self.assertEqual(slice_plates(root,["a.3mf"])[0]["status"],"unknown")
                run.assert_not_called()
            with patch.dict("os.environ", {"ARTIAGENT_SKIP_SLICING":"0"}):
                run.return_value = subprocess.CompletedProcess([], -6, "", "")
                rows = slice_plates(root,["a.3mf","b.3mf"])
                self.assertEqual([r["status"] for r in rows],["fail","unknown"])
                run.assert_called_once()
