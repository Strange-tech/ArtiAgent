"""The operator drives a mechanism. An unrelated independent axis still needs its own trial."""
import unittest

from generation.assessment import function_targets, measurements
from synthesis.mechanisms import resolve_mechanisms
from verification.mechanism import drive_settings


class LinkageAcceptanceTest(unittest.TestCase):
    def setUp(self):
        self.source = dict(joints=[
            dict(name=k, type="prismatic", limits=[-2., 2.]) for k in ("input", "output", "other")])
        self.host = dict(
            tests=[dict(op="coupled", args=dict(waypoints=[dict(input=x, output=x) for x in (-2., 0., 2.)]))],
            mechanisms=[dict(name="slide", topology="closed_loop", coupled_test=0,
                             driver="input", outputs=["output"])])
        gates = dict.fromkeys(["geometry", "assembly", "plate_layout", "print_export", "slice", "build_volume"], "pass")
        self.checks = [
            dict(stage="motion_range", status="unknown", coverage="pass", required=[-2., 2.],
                 unit="mm", mode="bounded", joint=k, tolerance=[0.,0.],
                 **(dict(mechanism="slide", driver="input",
                         role="driver" if k=="input" else "follower") if k != "other" else {}))
            for k in ("input", "output", "other")
        ]
        self.checks.append(dict(stage="coupled", mechanism="slide", driver="input", coupled_test=0, status="pass"))
        self.tracking = dict(driver="input", status="pass")
        self.sim = dict(status="simulated", cycles=1, bidirectional=True,
                        summary={"input":"traversed", "other":"traversed"},
                        drive_targets=["input","other"], mechanism_tracking={"slide": self.tracking})
        self.report = dict(checks=self.checks, fabrication_route=dict(gates=gates),
                           physical_simulation=self.sim)

    def targets(self):
        return function_targets(self.report, self.source, self.host)

    def test_only_the_actuator_and_unrelated_axis_need_a_direct_drive(self):
        groups = resolve_mechanisms(self.source, self.host)
        control = drive_settings(groups, self.source, bidirectional=True, timeout_s=200)
        self.assertEqual(control["drive_targets"], ["input", "other"])
        self.assertTrue(self.targets()["eligible_for_pass"])
        self.assertEqual(measurements(self.report)[1]["role"], "follower")
        del self.sim["summary"]["other"]
        self.assertEqual(self.targets()["physics_blockers"], ["other/drive"])

    def test_missing_sweep_or_wrong_follower_evidence_blocks_coverage(self):
        self.checks[-1]["coupled_test"] = 4
        self.checks[1].pop("mechanism")
        self.assertEqual(self.targets()["geometry_blockers"], ["output/travel", "slide/coupled"])

    def test_unverified_track_and_explicit_conflict_are_distinct(self):
        self.tracking.update(status="unknown", findings=[
            dict(joint="input", status="unknown", reason="Trial time budget exhausted")])
        verdict = self.targets()
        self.assertEqual(verdict["diagnostics"]["kinds"], ["budget_exhausted"])
        self.assertEqual(verdict["missing_digital_evidence"], ["slide/tracking"])
        self.assertFalse(verdict["observed_conflicts"])
        self.tracking.update(status="fail", findings=[
            dict(joint="output", status="fail", reason="Reversed follower", frame=20)])
        self.assertEqual(self.targets()["observed_conflicts"], ["slide/tracking"])
        self.assertEqual(self.targets()["diagnostics"]["findings"][0]["frame"], 20)

    def test_no_missing_track_or_unidirectional_pass(self):
        self.sim["bidirectional"] = False
        self.assertFalse(self.targets()["eligible_for_pass"])
        self.sim["bidirectional"] = True
        self.sim.pop("mechanism_tracking")
        self.assertEqual(self.targets()["physics_blockers"], ["slide/tracking"])

    def test_no_implicit_promotion_of_legacy_coupled_test(self):
        self.host.pop("mechanisms")
        self.assertEqual(self.targets()["physics_blockers"], ["output/drive"])
