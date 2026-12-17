"""C2 feedback and comparisons with generic build units and fixed process settings."""

import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import trimesh

from generation.assessment import function_targets
from generation.cli import summarize
from verification.manufacturing.fidelity import thread_checks
from verification.manufacturing.route import route_evidence
from verification.manufacturing.support import support_checks
from verification.refinement import print_strategy
from verification.refinement.priority import advice, protected_losses


class PrintStrategy(unittest.TestCase):
    def test_slice_warning_reaches_client_and_cannot_pass_as_a_supported_route(self):
        plan = dict(parts=dict(body="a", leaf="b"), assembly=[dict(part="body", print_with=["leaf"])])
        meshes = {"body": trimesh.creation.box(), "leaf": trimesh.creation.box().apply_translation([2, 0, 1])}
        src = dict(joints=[])
        warning = "It seems object body has floating regions. Please re-orient the object or enable support generation."
        checks = [dict(stage=s, status="pass") for s in ("geometry", "assembly", "build_volume", "print_export")]
        checks.extend([
            dict(stage="plate_layout", status="pass", plates=[dict(file="plate-01.3mf", items=[dict(
                 part="body", members=["body", "leaf"], rotation_xyz_deg=[0, 0, 0])])]),
            dict(stage="slice", status="pass", support_used="false", plate="plate-01",
                 profile=dict(layer_height=.2, enable_support="0"),
                 diagnostics=dict(file="plate-01.slice.json", messages=[dict(message=warning)])),
            dict(stage="co_print_gap", status="pass", surface_gap_mm=1., parts=["body","leaf"])
        ])
        checks.extend(support_checks(meshes, plan, checks))
        report = dict(checks=checks, renders=[{}, {}], directory=".", status="failure")
        report["fabrication_route"] = route_evidence(report, plan, src)
        result = summarize(report, True)
        goals = function_targets(report, src, {})
        self.assertFalse(goals["eligible_for_pass"])
        self.assertEqual(result["fabrication_route"]["gates"]["slice"], "pass")
        self.assertEqual(result["fabrication_route"]["status"], "fail")
        self.assertIn("floating_components", goals["observed_conflicts"])
        self.assertIn("support_feasibility", goals["missing_digital_evidence"])
        self.assertIn(warning, json.dumps(result["print_review"]))
        self.assertIn("member_min_z_mm", json.dumps(goals["diagnostics"]))
        self.assertIn("review_print_strategy", [x["action"] for x in advice(report)])
        previous = dict(checks=[], fabrication_route=dict(gates=dict(floating_components="pass")))
        self.assertIn("floating_components", protected_losses(previous, report))

    def test_search_preserves_locked_pose_and_requires_registered_slices(self):
        def pose(degrees, locked=False):
            return dict(rotation_xyz_deg=[degrees, 0, 0], fits=True, stable=True, explicit=locked)
        choices = dict(a=[pose(0), pose(90), pose(-90)], b=[pose(30, True)])
        def trial(out, index, units, unit_plan, meshes, plan, angles, cuts, profile):
            self.assertEqual(angles["b"], [30, 0, 0])
            return dict(index=index, angles=angles, layout="pass", complete=True, floating_parts=[],
                        unresolved=[], support_alerts=[], failures=["risk"] if index == 1 else [],
                        fidelity="unknown" if index == 3 else "pass",
                        repeated_regions=None if index == 3 else 0)
        with (patch.dict(os.environ, ARTIAGENT_BAMBU_PRESET="a1-pla", ARTIAGENT_SKIP_SLICING="0"),
              patch.object(print_strategy, "_trial", side_effect=trial) as probe):
            chosen = print_strategy.compare_poses(Path("."), {}, {}, {}, {}, choices, {}, None, lambda _: None)
            self.assertEqual(chosen["selected"], 2)
            self.assertEqual(probe.call_count, 3)
            self.assertFalse(chosen["all_measured_poses_blocked"])
            with patch.dict(os.environ, ARTIAGENT_SKIP_SLICING="1"):
                disabled = print_strategy.compare_poses(Path("."), {}, {}, {}, {}, choices, {}, None, lambda _: None)
            self.assertFalse(disabled["trials"])
            self.assertEqual(probe.call_count, 3)

    def test_registered_contours_only_for_declared_interfaces(self):
        event = dict(kind="missing_contour", parts=["p"], affected_layers=3, layer_range=[2,4],
                     bounds_mm=[[0,0,0],[1,1,1]], evidence="review")
        data = dict(plates=[dict(plate="plate-01", findings=[event])])
        self.assertEqual(list(thread_checks({"assembly":[]}, data)), [])
        plan = dict(assembly=[dict(part="p", thread=dict(receiver="q"))])
        row, = thread_checks(plan, data)
        self.assertEqual(row["status"], "unknown")
        self.assertEqual(row["findings"][0]["layer_range"], [2,4])
        event["evidence"] = "missing_cut_stock"
        self.assertEqual(next(thread_checks(plan, data))["status"], "fail")
        self.assertEqual(next(thread_checks(plan, {}))["status"], "unknown")

    def test_matched_specimen_is_scoped_to_removal(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            for name in ("p", "q"):
                (root / (name + ".stl")).write_bytes(name.encode())
            plan = dict(parts=dict(p="a", q="b"), assembly=[dict(part="p", print_with=["q"])])
            checks = [dict(stage="slice", status="pass", toolpath_sha256="a"*64),
                      dict(stage="support_removal", status="unknown"),
                      dict(stage="floating_components", status="fail")]
            report = dict(checks=checks, directory=folder)
            src = dict(joints=[])
            key = route_evidence(report, plan, src)["trial_key"]
            record = root/"evidence.json"
            record.write_text(json.dumps({key: dict(specimen_id="example", support_removed=True)}))
            with patch.dict(os.environ, ARTIAGENT_PRINT_TRIALS_JSON=str(record)):
                route = route_evidence(report, plan, src)
                self.assertEqual(route["gates"]["support_removal"], "pass")
                self.assertEqual(route["gates"]["floating_components"], "fail")
                self.assertEqual(route["status"], "fail")
                checks[0]["toolpath_sha256"] = "b"*64
                self.assertEqual(route_evidence(report, plan, src)["gates"]["support_removal"], "unknown")
