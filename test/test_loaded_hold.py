"""Checks on optional contact release with internal screw stretch."""
import importlib.util
import json
import os
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree as ET

import numpy as np

if __package__:
    from .test_clamp_geometry import fixture
else:
    from test_clamp_geometry import fixture
from verification.physics.operation import evaluate_operations
from verification.physics.loaded import prepare, screen

HAVE_WORKER = shutil.which("c++") and (
    os.environ.get("ARTIAGENT_MUJOCO_PYTHON")
    or (Path(sys.executable).resolve().parents[2]/"mujoco/bin/python").is_file()
    or importlib.util.find_spec("mujoco")
)


def configured():
    meshes, plan, source = fixture()
    source.update(links={"a":{}, "b":{}})
    source["joints"][0]["limits"] = [-.25,.25]
    plan["assembly"][:0] = [dict(part="body"), dict(part="lever",insert=[0,0,1])]
    plan["joint_operations"] = {"axis":dict(protocol="release_adjust_lock",
                                  operation="aim", fastener="screw")}
    evidence = evaluate_operations(meshes, plan, source,
                                   dict(joint_use={"axis":dict(intent="hold_angle")}))
    return meshes, plan, source, evidence


class Loaded(unittest.TestCase):
    def test_split_preserves_body_and_reaction(self):
        args = configured()
        self.assertEqual(args[3]["joints"][0]["status"], "conditional")
        spec, _ = prepare(*args,False)
        self.assertEqual(spec["fixture"], "body")
        self.assertAlmostEqual(spec["shifts"]["lever"][2],.2,places=4)
        head = spec["springs"]["screw"]["head"]
        total = sum(spec["bodies"][n]["mass_kg"] for n in ("screw",head))
        self.assertAlmostEqual(total,args[0]["screw"].volume * 1260e-9, places=10)
        self.assertTrue(np.isfinite(spec["springs"]["screw"]["angle"]))

    def test_no_force_credit_for_missing_or_blocked_stacks(self):
        args = configured()
        args[3]["joints"][0]["geometry"]["status"] = "blocked"
        with self.assertRaisesRegex(ValueError, "direct screw"):
            prepare(*args, False)

    @unittest.skipUnless(HAVE_WORKER, "MuJoCo/C++ unavailable")
    def test_actual_screw_stretch(self):
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)/"hold"
            result=screen(*configured(), folder, duration_s=.002, compressions_mm=(0.,.01))
            self.assertFalse(result["calibrated"])
            self.assertEqual(result["free_part_dofs"], 12)
            self.assertEqual(result["internal_modes"],1)
            xml=ET.parse(folder/"elastic.xml")
            self.assertEqual(len(xml.findall(".//freejoint")),2)
            self.assertEqual(len(xml.findall(".//joint")),1)
            self.assertEqual(xml.find(".//joint").get("type"),"slide")
            self.assertEqual([t["initial_tension_n"] for t in result["trials"]],[0.,5.])
            for i,row in enumerate(result["trials"]):
                trail=json.loads((folder/f"trial-{i}.json").read_text())["trace"]
                self.assertAlmostEqual(trail[0]["extension_mm"]["elastic_head_0"],i*.01)
                self.assertEqual(row["outcome"],"completed",row.get("reason"))
