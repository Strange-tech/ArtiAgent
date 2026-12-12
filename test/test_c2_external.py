import importlib.util
import json
import math
import os
import shutil
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path
from unittest.mock import patch

import trimesh

from verification.external import evaluate
from verification.manufacturing.printing import inspect_slice
from verification.physics import full_evidence
from verification.physics.cycles import (
    connector_readings, schedules, cross_joint_readings, coupling_summary, monitor_specs,
)
from verification.physics.free import describe, screen

HAVE_WORKER = shutil.which("c++") and (
    os.getenv("ARTIAGENT_MUJOCO_PYTHON")
    or (Path(sys.executable).resolve().parents[2] / "mujoco/bin/python").is_file()
    or importlib.util.find_spec("mujoco")
)


class ExternalEvidence(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.meshes = dict(
            table=trimesh.creation.box(extents=[70, 30, 4]),
            slide=trimesh.creation.box(extents=[6, 6, 6]).apply_translation(
                [0, 0, 5.2]
            ),
        )
        self.plan = dict(
            parts={"table": "base", "slide": "moving"},
            assembly=[dict(part="table", print_with=["slide"])],
        )
        self.source = dict(
            links={"base": {}, "moving": {}},
            joints=[
                dict(
                    name="slide",
                    parent="base",
                    child="moving",
                    axis=[1, 0, 0],
                    type="prismatic",
                    origin_mm=[0, 0, 5.2],
                    limits=[0, 5],
                )
            ],
        )

    def test_cycles_keep_the_sign_and_only_use_feasible_starts(self):
        joint = self.source["joints"][0]
        self.assertEqual(schedules(joint, 3, True), [[5, 0] * 3])
        joint["limits"] = [-2, 3]
        self.assertEqual(schedules(joint, 2, True), [[-2, 3, 0] * 2, [3, -2, 0] * 2])
        self.assertEqual(schedules(joint, 1, False), [[-2, 3]])
        joint["type"] = "continuous"
        self.assertEqual(schedules(joint, 2, True),
                         [[math.tau, 2 * math.tau], [-math.tau, -2 * math.tau]])
        for n in (True, 0, -1, 1.5):
            with self.assertRaises(ValueError):
                schedules(joint, n, True)

    def test_remote_keeper_can_lift_without_axial_play(self):
        c = math.sqrt(0.5)
        start = [0, 0, 0, 1, 0, 0, 0]
        hub = [3, 4, 5, c, 0, 0, c]
        trace = [
            dict(t=0., poses=dict(hub=start, cap=start)),
            dict(t=.1, poses=dict(hub=hub, cap=[1, 4, 5, c, 0, 0, c])),
            dict(t=.2, poses=dict(hub=hub, cap=hub)),
        ]
        plan = dict(parts=dict(cap="hub", hub="hub"),
                    assembly=[dict(part="cap", insert=[0, -3, 0])])
        joint = dict(parent="arm", child="hub", origin_mm=[0, 0, 0], axis=[1, 0, 0])
        bodies = dict(cap=dict(com_mm=[1, 2, 3]))
        specs = monitor_specs(plan, {"hub": "hub"}, joint, bodies)
        ends = [dict(frame=2, connectors={})]
        stats = connector_readings(trace, specs, ends)["cap"]
        self.assertAlmostEqual(stats["sampled_axial_range_mm"][1], 0)
        self.assertAlmostEqual(stats["reverse_insert_range_mm"][1], 2)
        self.assertEqual(stats["reverse_insert_peak"]["frame"], 1)
        self.assertAlmostEqual(ends[0]["connectors"]["cap"]["reverse_insert_mm"], 0)
        plan["assembly"][0]["insert"] = [0, 0, 0]
        with self.assertRaises(ValueError):
            monitor_specs(plan, {"hub": "hub"}, joint, bodies)

    def test_connector_motion_is_relative_to_rotating_receiver(self):
        # A local X axis rotates into world Y. Ignore common translation and rotation.
        c = math.sqrt(0.5)
        trace = [
            dict(poses=dict(hub=[0, 0, 0, 1, 0, 0, 0], cap=[0, 0, 0, 1, 0, 0, 0])),
            dict(poses=dict(hub=[3, 4, 5, c, 0, 0, c], cap=[3, 6, 5, c, 0, 0, c])),
        ]
        monitors = dict(cap=dict(reference="hub", origin_mm=[0, 0, 2], axis=[1, 0, 0]))
        ends = [dict(frame=1, connectors={})]
        stats = connector_readings(trace, monitors, ends)
        self.assertAlmostEqual(stats["cap"]["end_axial_mm"], 2)
        self.assertAlmostEqual(ends[0]["connectors"]["cap"]["relative_twist_deg"], 0)
        # A tiny negative rotation can come back from SciPy as a positive
        # 2*pi branch. Only the relative change since rest should be counted.
        trace[0]["poses"]["cap"][3:] = [-1, 1e-17, 0, 0]
        self.assertAlmostEqual(connector_readings(trace, monitors, ends)["cap"]["end_relative_twist_deg"], 0)

    def test_passive_joint_and_remote_hardware_use_moving_reference(self):
        # A parent turns through 90 degrees while the head turns another 30.
        def rz(angle):
            return [math.cos(angle / 2), 0, 0, math.sin(angle / 2)]
        initial = [0, 0, 0, 1, 0, 0, 0]
        p = math.pi
        trace = [
            dict(t=0., poses=dict.fromkeys(("arm","head","bolt"), initial)),
            dict(t=.1, poses=dict(arm=[2, 1, 0, *rz(p / 2)],
                                  head=[2, 1, 0, *rz(2*p / 3)],
                                  bolt=[1, 1 + math.sqrt(3), 0, *rz(2*p / 3)])),
        ]
        upper = dict(name="tilt", type="revolute", limits=[-.1, p/18], parent="arm",
                     child="head", origin_mm=[0, 0, 0], axis=[0, 0, 1],
                     monitors=dict(bolt=dict(reference="head", basis="thread_outward",
                                             origin_mm=[0, 0, 0], axis=[1, 0, 0])))
        ends = [dict(frame=1, connectors={})]
        data = cross_joint_readings(trace, [dict(name="drive"), upper], "drive", ends, .045)
        self.assertTrue(data["connectors"]["bolt"]["remote"])
        self.assertAlmostEqual(ends[0]["connectors"]["bolt"]["axial_mm"], 2)
        self.assertAlmostEqual(ends[0]["passive_joints"]["tilt"]["at"], 30)
        self.assertAlmostEqual(data["passive_joints"]["tilt"]["upper_extra"], 20)
        self.assertEqual(data["passive_joints"]["tilt"]["maximum"]["frame"], 1)
        self.assertEqual(data["settled_frame"], 0)
        upper.update(type="continuous")
        data = cross_joint_readings(trace, [upper], "drive", [], .045)
        self.assertIsNone(data["passive_joints"]["tilt"]["target"])
        self.assertNotIn("upper_extra", data["passive_joints"]["tilt"])
        upper.update(type="prismatic", axis=[1, 0, 0], limits=[0., 1.])
        trace[-1]["poses"]["head"] = [2, 3, 0, *rz(p/2)]
        data = cross_joint_readings(trace, [upper], "drive", [], .045)
        self.assertAlmostEqual(data["passive_joints"]["tilt"]["upper_extra"], 1)
        self.assertAlmostEqual(data["passive_joints"]["tilt"]["peak_drift_mm"], 0)
        summary = coupling_summary([dict(**data, joint="drive", direction="positive",
                                         outcome="partial", reason=None, cycle_ends=[],
                                         cycles_requested=10)])
        self.assertEqual(summary[0]["hardware"]["bolt"]["cycle_end_mm"], [])
        self.assertEqual(summary[0]["cycles_completed"], 0)

    def test_cycle_override_for_full_verification(self):
        with (
            patch.dict(os.environ, {"ARTIAGENT_FREE_DYNAMICS": "1",
                                    "ARTIAGENT_DYNAMICS_CYCLES": "10"}),
            patch("verification.physics.free.screen", return_value=dict(trials=[])) as solve,
        ):
            full_evidence(self.meshes, self.plan, self.source, self.root, {})
            self.assertEqual(solve.call_args.kwargs["cycles"], 10)
            os.environ["ARTIAGENT_DYNAMICS_CYCLES"] = "0"
            self.assertEqual(full_evidence(self.meshes, self.plan, self.source, self.root, {})["status"], "unknown")

    def test_full_verify_requests_both_directions_and_keeps_cycle_readings(self):
        mock_result = dict(trials=[dict(trace=[{}], cycle_ends=[dict(at=360)])])
        with (
            patch.dict(os.environ, {"ARTIAGENT_FREE_DYNAMICS": "1", "ARTIAGENT_DYNAMICS_CYCLES": "3"}),
            patch("verification.physics.free.screen", return_value=mock_result) as solve,
        ):
            r = full_evidence(self.meshes, self.plan, self.source, self.root, {})
        self.assertTrue(solve.call_args.kwargs["bidirectional"])
        self.assertEqual(solve.call_args.kwargs["cycles"], 3)
        self.assertEqual(r["trials"], [dict(cycle_ends=[dict(at=360)])])

    @unittest.skipUnless(HAVE_WORKER, "MuJoCo/C++ unavailable")
    def test_two_real_round_trips_from_each_start(self):
        self.source["joints"][0]["limits"] = [-2, 3]
        result = screen(self.meshes, self.plan, self.source, self.root / "cycles",
                        cycles=2, bidirectional=True)
        self.assertEqual(result["summary"], {"slide": "traversed"})
        self.assertEqual({r["direction"] for r in result["trials"]}, {"positive", "negative"})
        for row in result["trials"]:
            self.assertEqual(row["cycles_completed"], 2)
            self.assertTrue(row["returned"])
            self.assertEqual(len(row["legs"]), 6)
            for end in row["cycle_ends"]:
                self.assertEqual(end["t"], row["trace"][end["frame"]]["t"])

    def test_missing_solid_blocks_both_even_if_partial_plate_exists(self):
        p = self.root / "build"
        p.mkdir()
        for k, r in [
            ("plan", self.plan),
            ("source", self.source),
            ("report", dict(renders=[{"part": "table"}])),
        ]:
            (p / (k + ".json")).write_text(json.dumps(r))
        self.meshes["table"].export(p / "table.stl")
        with (
            patch("verification.external.slice_plates") as sl,
            patch("verification.physics.free.screen") as solver,
        ):
            result = evaluate(p, self.root / "measure", slicing=True, dynamics=True)
        sl.assert_not_called()
        solver.assert_not_called()
        self.assertEqual(result["missing"], ["slide"])
        self.assertEqual(result["dynamics"]["status"], "unknown")
        self.assertEqual(result["slice"]["status"], "unknown")
        self.assertFalse(result["print_ready"])

    def test_unrealizable_initial_state(self):
        self.meshes["slide"].apply_translation([0, 0, -0.3])
        with self.assertRaisesRegex(ValueError, "penetration"):
            describe(self.meshes, self.plan, self.source)

    def test_slicing_detects_dropped_object(self):
        path = self.root / "part.3mf"
        with zipfile.ZipFile(path, "w") as z:
            z.writestr("Metadata/plate_1.gcode", "; FEATURE: Inner wall\nG1 X1 E0.1\n")
            z.writestr("Metadata/project_settings.config", "{}")
            z.writestr("Metadata/slice_info.config", "<config><plate/></config>")
            z.writestr("Metadata/plate_1.json", '{"bbox_objects":[{"name":"slide"}]}')
        with self.assertRaisesRegex(ValueError, "inventory"):
            inspect_slice(path, expected_units=["table", "slide"])

    def test_unthreaded_collar_is_a_free_body_and_not_the_drive(self):
        self.meshes["collar"] = trimesh.creation.box([2, 2, 1]).apply_translation(
            [0, 0, 10]
        )
        self.plan["parts"]["collar"] = "moving"
        self.plan["assembly"].append(dict(part="collar", insert=[0, 0, -1]))
        self.source["links"]["moving"]["visuals"] = [{}]
        with self.assertRaisesRegex(ValueError, "Ambiguous physical body"):
            describe(self.meshes, self.plan, self.source)
        self.source["links"]["moving"]["visuals"] = [
            dict(bounds_mm=self.meshes["slide"].bounds.tolist())
        ]
        spec, arrays = describe(self.meshes, self.plan, self.source)
        self.assertEqual(spec["targets"][0]["child"], "slide")
        self.assertEqual(set(spec["bodies"]), set(self.meshes))
        self.assertEqual(len(arrays), 9)
        self.meshes["collar"] = self.meshes["slide"].copy()
        with self.assertRaisesRegex(ValueError, "Ambiguous physical body"):
            describe(self.meshes, self.plan, self.source)

    def test_declared_pin_is_not_a_fixture_candidate(self):
        self.meshes["pin"] = trimesh.creation.box([3, 3, 2]).apply_translation(
            [12, 0, 5]
        )
        self.plan["parts"]["pin"] = "base"
        self.plan["pins"] = [dict(part="pin")]
        spec, _ = describe(self.meshes, self.plan, self.source)
        self.assertEqual(spec["fixture"], "table")
        self.assertIn("pin", spec["bodies"])

    def test_connector_has_own_body(self):
        self.meshes["bolt"] = trimesh.creation.box(extents=[4, 4, 4]).apply_translation(
            [12, 0, 5]
        )
        self.plan["parts"]["bolt"] = "base"
        self.plan["assembly"].append(dict(part="bolt", thread=dict(receiver="table")))
        spec, arrays = describe(self.meshes, self.plan, self.source)
        self.assertEqual(spec["fixture"], "table")
        self.assertEqual(len(spec["bodies"]), 3)
        self.assertEqual(len(arrays), 9)
        self.assertEqual(spec["targets"][0]["child"], "slide")

    @unittest.skipUnless(HAVE_WORKER, "MuJoCo/C++ unavailable")
    def test_free_body_has_no_rail_and_can_exceed_target(self):
        result = screen(
            self.meshes, self.plan, self.source, self.root / "run", drive_past_s=0.06
        )
        xml = ET.parse(self.root / "run/bodies.xml")
        self.assertEqual(len(xml.findall(".//freejoint")), 1)
        self.assertFalse(xml.findall(".//joint"))
        self.assertEqual(result["free_dofs"], 6)
        row = result["trials"][0]
        self.assertEqual(row["outcome"], "traversed", row["reason"])
        self.assertGreater(row["observed"][1], 6.0)
        self.assertGreater(row["driven_contact_steps"], 0)
        self.assertGreater(
            row["peak_drift_mm"], 0.15
        )  # Falls under gravity onto the table.
        self.assertTrue(row["returned"])

    @unittest.skipUnless(HAVE_WORKER, "MuJoCo/C++ unavailable")
    def test_unattached_object_not_scored_by_projection_alone(self):
        self.meshes["table"].apply_translation([100, 0, 0])
        row = screen(self.meshes, self.plan, self.source, self.root / "run")["trials"][
            0
        ]
        self.assertEqual(row["outcome"], "inconclusive")
        self.assertEqual(row["driven_contact_steps"], 0)

    def test_optional_trial_failure_does_not_erase_other_evidence(self):
        with (
            patch.dict(os.environ, {"ARTIAGENT_FREE_DYNAMICS": "1"}),
            patch(
                "verification.physics.free.screen",
                side_effect=RuntimeError("no solver"),
            ),
        ):
            r = full_evidence(
                self.meshes,
                self.plan,
                self.source,
                self.root,
                {"screens": [{"part": "pin"}]},
            )
        self.assertEqual(
            r, dict(status="unknown", reason="no solver", screens=[{"part": "pin"}])
        )
