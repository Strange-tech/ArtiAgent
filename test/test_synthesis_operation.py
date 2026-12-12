import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from synthesis.analysis import analyze, summary
from synthesis.operation import operation_options


class OperationOptions(unittest.TestCase):
    def test_angle_control_preserved_without_access(self):
        row = dict(joint_type="revolute")
        out = operation_options(row, {"intent": "hold_angle"}, {})
        self.assertFalse(out["verified"])
        self.assertFalse(out["sites"])
        self.assertEqual(
            {o["protocol"] for o in out["options"]},
            {"friction_hold", "release_adjust_lock", "positive_lock"},
        )

    def test_conditional_stock_and_access(self):
        def site(name, ends):
            stock = {
                n: dict(local_bounds_mm=[[0, 0, 1], [2, 2, 1 + h]])
                for n, h in (("p", 2), ("c", 3))
            }
            return dict(id=name, evidence=dict(open_ends=ends, anchor_stock=stock))

        row = dict(
            joint_type="revolute", parent="p", child="c",
            placement=dict(sites=[site("inner", []), site("outer", ["-z"])]),
        )
        out = operation_options(row, {"intent": "hold_angle"}, {"material": "PLA"})
        self.assertEqual(out["sites"][0]["site"], "outer")
        self.assertEqual(out["sites"][0]["stock_span_mm"], {"p": 2, "c": 3})
        self.assertEqual(out["material"], "PLA")

    def test_free_guide_needs_no_brake(self):
        for kind in ["continuous", "prismatic"]:
            out = operation_options({"joint_type": kind}, {"intent": "free_motion"}, {})
            self.assertEqual([o["protocol"] for o in out["options"]], ["free_motion"])

    def test_contract_and_summary(self):
        joint = dict(name="pivot", type="revolute", limits=[-1, 1])
        contract = dict(fixed_plan=dict(min_wall_mm=1), gap_mm=[0.2, 0.5])
        with TemporaryDirectory() as temp, patch("synthesis.analysis.analyze_joint") as mock:
            work = Path(temp)
            (work / "source.json").write_text(json.dumps(dict(joints=[joint])))
            for enabled in (False, True):
                mock.return_value = dict(joint="pivot", joint_type="revolute")
                if enabled:
                    contract["joint_use"] = dict(pivot=dict(intent="hold_angle", external_torque_nm=.01))
                (work / "constraints.json").write_text(json.dumps(contract))
                full = analyze(work, region={})
                compact = summary(full)["joints"][0]
                if enabled:
                    self.assertEqual(compact["operation"], full["joints"][0]["operation"])
                    self.assertEqual(compact["operation"]["external_torque_nm"], .01)
                else:
                    self.assertNotIn("operation", compact)
