"""Protocol validity and conditional hold evidence across the host boundary."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import trimesh

from generation.session import check_plan
from verification.external import evaluate
from verification.physics.operation import (evaluate_operations, validate_use,
    sensitivity, spring_state, summary)


class OperatingStates(unittest.TestCase):
    def setUp(self):
        self.c = dict(fixed_plan={"min_wall_mm": 1.}, gap_mm=[.15, .8],
                      joint_use={"a": dict(intent="hold_angle", external_torque_nm=.002)})
        self.plan = dict(parts={"base": "base", "arm": "arm"},
                         assembly=[dict(part="base"), dict(part="arm", insert=[1,0,0])],
                         joint_operations={"a":dict(protocol="friction_hold", operation="push to aim")})
        self.src = dict(links=["base","arm"], joints=[
            dict(name="a", type="revolute", parent="base", child="arm",
                 limits=[-.1,.5], axis=[0,1,0], origin_mm=[0,0,0])])
        self.meshes = {"base":trimesh.creation.box([5,5,5]),
                       "arm":trimesh.creation.box([10,4,4]).apply_translation([30,0,0])}

    def test_contract_and_old_plan(self):
        validate_use(self.c, self.src)
        legacy = dict(self.plan)
        legacy.pop("joint_operations")
        self.assertIn("min_wall_mm", check_plan(legacy, {"fixed_plan":self.c["fixed_plan"]}))
        with self.assertRaises(ValueError):
            check_plan(legacy, self.c)
        with self.assertRaises(ValueError):
            validate_use(dict(self.c, preload_screen={"friction":[float("nan")]}), self.src)
        with self.assertRaises(ValueError):
            validate_use(dict(self.c, joint_use={"absent":{"intent":"hold_angle"}}), self.src)

    def test_cannot_override_frozen_use_or_invent_force(self):
        check_plan(self.plan, self.c)
        for fields in [dict(fastener="arm"), dict(preload_n=99.),
                       dict(protocol="free_motion"),dict(operation="")]:
            with self.subTest(fields=fields), self.assertRaises(ValueError):
                check_plan(dict(self.plan, joint_operations={"a":dict(
                    self.plan["joint_operations"]["a"], **fields)}), self.c)

    def test_zero_or_lost_preload(self):
        state = spring_state(500,.04,0,.25,5,.02)
        self.assertAlmostEqual(state["preload_n"],20.)
        self.assertAlmostEqual(state["capacity_nm"],.025)
        self.assertEqual(state["state"],"covers_sampled_demand")
        self.assertEqual(spring_state(500,.04,.03,.25,5,.02)["state"],"below_demand")
        for loss in (.04,.05):
            self.assertEqual(spring_state(500,.04,loss,.25,5,.02)["preload_n"],0.)
        with self.assertRaises(ValueError):
            spring_state(500,.04,-.1,.25,5,.02)

    def test_lead_changes_unload_angle_not_seated_capacity(self):
        grid = dict(stiffness_n_mm=[500.], compression_mm=[.02], friction=[.25])
        first, second = [sensitivity(.01,5.,lead,grid) for lead in (2.,4.)]
        self.assertAlmostEqual(first["required_preload"][0]["required_n"],8.)
        self.assertFalse(first["calibrated"])
        for a,b in zip(first["scenarios"], second["scenarios"]):
            self.assertAlmostEqual(a["rotation_to_unload_deg"],2*b["rotation_to_unload_deg"])
            self.assertEqual(a["sequence"][0]["capacity_nm"], b["sequence"][0]["capacity_nm"])
            self.assertEqual(a["sequence"][-1]["state"], "released")

    def test_use_requires_evidence(self):
        row = evaluate_operations(self.meshes,self.plan,self.src,self.c)["joints"][0]
        self.assertGreater(row["demand_nm"], .002)
        self.assertEqual(row["holding_status"],"unknown")
        self.assertIn("required_normal_radius_n_mm",row)
        self.plan["joint_operations"]["a"]["protocol"]="positive_lock"
        self.assertEqual(evaluate_operations(self.meshes,self.plan,self.src,self.c)["joints"][0]["status"],"unknown")
        self.plan["joint_operations"]["a"]["protocol"]="free_motion"
        self.c["joint_use"]["a"]={"intent":"free_motion"}
        self.assertEqual(evaluate_operations(self.meshes,self.plan,self.src,self.c)["joints"][0]["holding_status"], "not_required")

    def test_saved_build_recheck(self):
        with TemporaryDirectory() as tmp:
            root=Path(tmp)/"build"
            root.mkdir()
            for n, mesh in self.meshes.items():
                mesh.export(root/(n+".stl"))
            for name,data in (("plan",self.plan),("constraints",self.c),("source",self.src),
                              ("report",dict(checks=[],renders=[dict(part=k)for k in self.meshes]))):
                (root/(name+".json")).write_text(json.dumps(data))
            result=evaluate(root,Path(tmp)/"measure",operation=True)
            self.assertIn("constraints.json",result["input_sha256"])
            self.assertEqual(result["categories"]["constraint_integrity"]["operation"],
                             summary(result["operation"]))
            self.assertEqual(result["operation"]["status"],"partial")
            self.assertFalse(result["print_ready"])
