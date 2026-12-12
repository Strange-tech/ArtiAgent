import math
import unittest
from unittest.mock import patch

from generation.assessment import assessment, function_targets, measurements
from verification.physics.operation import sensitivity, summary
from verification.range_extent import measure


class FunctionalAssessment(unittest.TestCase):
    def setUp(self):
        self.source = dict(joints=[dict(name="arm", type="revolute")])
        self.contract = dict(joint_use={"arm": dict(intent="hold_angle")})
        self.gates = dict(geometry="pass", assembly="pass", slice="pass", build_volume="pass",
                          plate_layout="pass", print_export="pass", first_release="unknown",
                          co_print_gap="pass", wall_samples="fail")
        self.op = dict(joint="arm", status="conditional", preload=sensitivity(.02, 5., 3., {}))
        self.report = dict(
            checks=[dict(stage="motion_range", joint="arm", status="unknown", coverage="pass")],
            operation=dict(joints=[self.op]), fabrication_route=dict(status="fail", gates=self.gates),
            physical_simulation=dict(status="simulated", summary={"arm": "traversed"}))

    def targets(self):
        return function_targets(self.report, self.source, self.contract)

    def test_conditional_evidence_without_specimen_preserves_strict_route(self):
        self.assertTrue(self.targets()["eligible_for_pass"])
        self.assertEqual(self.targets()["wall_screen"], "fail")
        self.assertEqual(self.report["fabrication_route"]["status"], "fail")
        op = summary(self.report["operation"])["joints"][0]
        self.assertEqual(op["uncalibrated_example"]["sequence"][0]["state"], "below_demand")
        self.assertGreater(op["initial_conditions"]["supporting"], 0)
        self.assertFalse(op["initial_conditions"]["calibrated"])
        self.gates["first_release"] = "fail"
        self.assertIn("first_release", self.targets()["physics_blockers"])

    def test_geometry_and_all_required_travel_remain_mandatory(self):
        for key in ("geometry", "assembly", "co_print_gap", "slice"):
            with patch.dict(self.gates, {key: "unknown"}):
                self.assertFalse(self.targets()["eligible_for_pass"])
        self.report["checks"][0]["coverage"] = "fail"
        self.assertIn("arm/travel", self.targets()["geometry_blockers"])

    def test_missing_simulation_or_no_supporting_load_case_blocks_success(self):
        self.report["physical_simulation"]["summary"] = {}
        self.assertIn("arm/drive", self.targets()["physics_blockers"])
        self.op["preload"] = sensitivity(10., 5., 3., {})
        self.assertIn("arm/holding", self.targets()["physics_blockers"])
        self.assertIsNone(summary(self.report["operation"])["joints"][0]["initial_conditions"]["example"])
        self.contract["joint_use"]["arm"]["intent"] = "free_motion"
        self.assertNotIn("arm/holding", self.targets()["physics_blockers"])

    def test_restricted_launcher_uses_current_client_decision(self):
        import tempfile
        from pathlib import Path
        from types import SimpleNamespace
        from generation import launch, session
        from examples.generation import fixture

        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder).resolve()
            virtual = base/"v"
            anchor = session.init(virtual)["anchor"]
            src = session.call(virtual, anchor, "author", fixture("virtual"))["result"]["prepared"]
            root = base/"f"
            anchor = session.init(root, Path(src), fixture("contract"))["anchor"]
            session.call(root, anchor, "submit", fixture("design"))

            def client(*args, **kwargs):
                result = session.call(root, anchor, "verify", {})["result"]
                session.call(root, anchor, "assess_function", dict(report_sha256=result["report_sha256"],
                             decision="pass", rationale="Test client decision", uncertainties=["unprinted"]))
                return SimpleNamespace(returncode=0)

            original_run = launch.subprocess.run
            with patch.object(launch.subprocess,"run") as run:
                # Only replace the external Codex process. Blender and verification run normally.
                def route(cmd,*args,**kwargs):
                    if cmd[:2] == ["codex","--version"]:
                        return SimpleNamespace(stdout="mock", returncode=0)
                    if cmd[0] == "codex":
                        return client()
                    return original_run(cmd,*args,**kwargs)
                run.side_effect=route
                output = launch.launch(root, anchor, "Test")
            self.assertEqual(output["evidence"]["acceptance"], "joint-function")
            self.assertFalse(output["evidence"]["function_targets"]["eligible_for_pass"])
            self.assertEqual(output["exit_code"],2)
            self.assertNotEqual(output["evidence"]["fabrication_route"]["status"],"pass")
            self.assertTrue(output["evidence"]["current_verification"])
            self.assertFalse(output["evidence"]["print_ready"])
            self.assertEqual(output["evidence"]["functional_assessment"]["decision"],"pass")

    def test_observed_bypass_and_axial_bracket_have_separate_units(self):
        end = dict(limit=math.pi/2, clear_extra=0., blocked_extra=.01)
        row = dict(stage="motion_range", joint="lid", unit="rad", mode="bounded",
                   required=[0.,math.pi/2], tolerance=[.01,.01], status="fail", upper=end,
                   escape={"upper":dict(status="fail",travel=math.pi)})
        info, = measurements({"checks":[row]})
        self.assertEqual(info["required"],[0.,90.])
        self.assertEqual(info["ends"]["upper"]["coupled_reachable"],180.)
        self.assertEqual(info["ends"]["upper"]["axial_reachable"],90.)
        self.assertEqual(info["strict_status"],"fail")

    def test_assessment_requires_current_verified_evidence(self):
        verified = dict(current_verification=True, report_sha256="abc", automatic_checks="blocked")
        args = ("abc", "pass", "Assembly and full opening are suitable.", ["Print fit unmeasured"])
        self.assertEqual(assessment(verified,*args)["decision"],"pass")
        self.assertEqual(verified["automatic_checks"],"blocked")
        for change in (dict(current_verification=False), dict(report_sha256="new")):
            with self.assertRaises(ValueError):
                assessment(dict(verified, **change),*args)

    def test_extent_never_treats_unknown_as_collision(self):
        j = dict(name="hinge", type="revolute", axis=[0,0,1], origin_mm=[0,0,0])
        w = dict(kind="detour", joint="hinge",side="upper",
                 path=[dict(child=dict(rotvec_rad=[0,0,math.pi/2],shift_mm=[0,0,0]))])
        with patch("verification.range_extent.current",return_value=({}, {}, {"joints":[j]})), \
             patch("verification.range_extent.group", return_value={"lid"}), \
             patch("verification.range_extent.MultiScene") as scene:
            scene.return_value.recheck.side_effect=[{"status":"clear"},{"status":"unknown"}]
            result=measure(None,w)
        self.assertIsNone(result["blocked_at"])
        self.assertAlmostEqual(result["reachable"],90.)
