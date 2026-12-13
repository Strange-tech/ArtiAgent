"""C1 drawings, C2 observations and frozen specimen evidence remain distinct."""

import io
import json
import math
import unittest

import numpy as np
import trimesh

from modeling.joint_builders import build_joint
from synthesis.joint_catalog import FAMILIES, parameters
from verification.joint_protocols import (
    describe,
    evaluate,
    holding_evidence,
    mesh_digest,
    screen,
    validate_evidence,
    validate_plan,
    verified_evidence,
)
from verification.physics.operation import evaluate_operations


def observation(report, key):
    return next(row for row in report["checks"] if row["check"] == key)


def specimen(meshes, **data):
    return dict(mesh_sha256=mesh_digest(meshes), specimen_id="coupon-002", **data)


class FamilyProtocols(unittest.TestCase):
    def test_all_catalog_stl_round_trips(self):
        self.assertEqual(len(FAMILIES), 24)
        for name in FAMILIES:
            with self.subTest(name=name):
                meshes = build_joint(name)
                loaded = {
                    k: trimesh.load(io.BytesIO(m.export(file_type="stl")), file_type="stl")
                    for k, m in meshes.items()
                }
                report = screen(name, parameters(name), meshes=loaded)
                json.dumps(report, allow_nan=False)
                self.assertEqual(report["status"], "conditional")
                self.assertEqual(report["digital_blockers"], [])
                self.assertTrue(report["specimen_pending"])
                self.assertEqual(describe(name)["parts"], list(loaded))
                self.assertTrue(observation(report, "drawing_binding")["matches_local_stl"])
                self.assertNotIn("pass", {r["status"] for r in report["checks"]})

    def test_real_overlap_and_missing_geometry(self):
        self.assertEqual(screen("living_hinge", {})["status"], "unknown")
        meshes = build_joint("print_in_place_hinge")
        meshes["leaf"].apply_translation([0.0, 0.0, 2.0])
        report = screen("print_in_place_hinge", {}, meshes=meshes)
        self.assertFalse(observation(report, "drawing_binding")["exact_local_match"])
        self.assertGreater(observation(report, "rest_fit")["overlap_mm3"], 0)
        self.assertEqual(report["digital_blockers"], ["rest_fit"])
        broken = trimesh.creation.box()
        broken.update_faces([0, 1])
        row = screen("living_hinge", {}, meshes={"flexure": broken})
        self.assertEqual(row["digital_blockers"], ["role_solid"])

    def test_keeper_is_not_proven_by_axle(self):
        family = "knuckle_hinge"
        report = screen(family, {}, meshes=build_joint(family))
        probes = observation(report, "local_pull")["probes"]
        self.assertEqual([p["state"] for p in probes if p["part"] == "pin"], ["blocked"] * 2)
        self.assertEqual([p["state"] for p in probes if p["part"] == "keeper"], ["clear"])
        self.assertIn("keeper_retention", report["specimen_pending"])

    def test_bore_and_frozen_wire_size(self):
        m = build_joint("hollow_ball", bore_radius_mm=1.1)
        # Input drawing remains at the default 1.2. Measure the narrower actual mesh.
        data = specimen(m, wire_radius_mm=1.15)
        report = screen("hollow_ball", {}, meshes=m, evidence=data)
        bore = observation(report, "axial_bore")
        self.assertAlmostEqual(bore["free_radius_mm"], 1.1 * math.cos(math.pi / 64))
        self.assertLess(bore["straight_wire_margin_mm"], 0)
        self.assertEqual(report["digital_blockers"], ["axial_bore"])
        m["socket"].apply_translation([0.0, 0.0, 0.01])
        report = screen("hollow_ball", {}, meshes=m, evidence=data)
        self.assertIsNone(report["specimen_id"])
        self.assertNotIn("straight_wire_margin_mm", observation(report, "axial_bore"))
        self.assertEqual(observation(report, "specimen_binding")["status"], "unknown")

    def test_index_pitch_and_release(self):
        for family in ("ratchet", "indexing_gear", "hirth"):
            with self.subTest(family=family):
                meshes = build_joint(family, teeth=19)
                host = specimen(
                    meshes,
                    positions_deg=[0.0, 9.0],
                    position_tolerance_deg=0.5,
                    release_stroke_mm=2.0,
                )
                report = screen(family, {"teeth": 19}, meshes=meshes, evidence=host)
                measured = observation(report, "tooth_profile")
                self.assertEqual(measured["observed_teeth"], 19)
                self.assertGreater(measured["half_step_overlap_mm3"], 0.0)
                self.assertLess(measured["next_seat_overlap_mm3"], 1e-7)
                self.assertFalse(observation(report, "index_grid")["within_tolerance"])
                if family == "hirth":
                    self.assertLess(measured["released_half_step_overlap_mm3"], 1e-7)

    def test_snap_and_flexure_predictions_are_conditional(self):
        snap = screen("conical_snap", {})
        beam = observation(snap, "insertion_splay")
        self.assertAlmostEqual(beam["root_strain"], 1.5 * 1.7 * 1.3 / (11 * 11))
        self.assertIsNone(beam["strain_margin"])
        limits = dict(type="revolute", limits=[-math.pi / 2, 0.0])
        bend = observation(screen("living_hinge", {}, joint=limits), "bend_strain")
        self.assertAlmostEqual(bend["single_axis_strains"][0], math.pi / 40)
        self.assertEqual(bend["basis"], "nominal")
        chart = dict(
            type="cylindrical", coordinate_units=["mm", "rad"], limits=[[0.0, 2.0], [0.0, 0.5]]
        )
        states = observation(screen("kresling", {}, joint=chart), "fold_compatibility")["samples"]
        self.assertEqual(states[0]["edge_strains"], [0.0, 0.0])
        self.assertNotEqual(*states[1]["edge_strains"])
        self.assertGreater(min(states[2]["edge_strains"]), 0.0)

    def test_measured_flexures_and_cross(self):
        for name, expected in [
            ("living_hinge", [0.6]),
            ("flex_universal", [1.0, 1.0]),
            ("spherical_flexure", [0.7 / math.cos(math.pi / 6)] * 3),
        ]:
            report = screen(name, {}, meshes=build_joint(name))
            sections = observation(report, "flexure_sections")["sections"]
            widths = [p["rectangle_mm"][0] for s in sections for p in s["profiles"]]
            np.testing.assert_allclose(widths, expected, atol=1.0e-6)
        cross = screen("cross_universal", {}, meshes=build_joint("cross_universal"))
        radii = observation(cross, "cross_bores")["free_radii_mm"]
        np.testing.assert_allclose(list(radii.values()), [2.3 * math.cos(math.pi / 64)] * 2)

    def test_gimbal_singularity_and_slider_projection(self):
        chart = dict(
            type="spherical",
            coordinate_units=["rad"] * 3,
            limits=[[-0.4, 0.4], [-1.0, math.pi / 2], [-0.1, 0.3]],
        )
        row = observation(screen("spherical_wrist", {}, joint=chart), "gimbal_rank")
        self.assertTrue(row["singularity_in_box"])
        self.assertEqual(row["min_abs_determinant"], 0.0)
        report = screen(
            "dovetail",
            {},
            meshes=build_joint("dovetail"),
            joint=dict(type="prismatic", limits=[-1.0, 30.0]),
        )
        samples = observation(report, "projected_engagement")["samples"]
        self.assertAlmostEqual(samples[0]["overlap_mm"], 12.5)
        self.assertEqual(samples[-1]["overlap_mm"], 0.0)

    def test_role_map_and_assembly_binding(self):
        plan = dict(
            parts={"A": "a", "B": "b", "C": "b"},
            joint_protocols={"j": dict(family="magnetic", parts={"base": "A", "cap": "B"})},
        )
        m = build_joint("magnetic")
        meshes = dict(A=m["base"], B=m["cap"], C=trimesh.creation.box())
        source = dict(joints=[dict(name="j", type="fixed")])
        host = dict(
            joint_evidence={
                "j": specimen(
                    meshes,
                    pull_capacity_n=8.0,
                    service_pull_n=2.0,
                    friction=0.5,
                    service_shear_n=5.0,
                )
            }
        )
        matched = evaluate(meshes, plan, source, host)["joints"]["j"]
        self.assertEqual(observation(matched, "magnetic_shear")["shear_margin_n"], -2.0)
        self.assertEqual(observation(matched, "axial_capacity")["margin_n"], 6.0)
        meshes["C"].apply_translation([2.0, 0.0, 0.0])
        changed = evaluate(meshes, plan, source, host)["joints"]["j"]
        self.assertIsNone(observation(changed, "axial_capacity")["margin_n"])

    def test_only_bound_pull_capacity_can_conflict_with_service_demand(self):
        for family in ("magnetic", "rod_connector", "conical_snap", "snap_ball"):
            with self.subTest(family=family):
                meshes = build_joint(family)
                evidence = specimen(meshes, pull_capacity_n=0.1, service_pull_n=10.0)
                failed = screen(family, {}, meshes=meshes, evidence=evidence)
                self.assertEqual(failed["status"], "fail")
                self.assertIn("axial_capacity", failed["digital_blockers"])
                self.assertAlmostEqual(observation(failed, "axial_capacity")["margin_n"], -9.9)
                for record in ({}, dict(evidence, mesh_sha256="a" * 64)):
                    pending = screen(family, {}, meshes=meshes, evidence=record)
                    self.assertNotIn("axial_capacity", pending["digital_blockers"])
                    self.assertEqual(observation(pending, "axial_capacity")["status"], "unknown")

    def test_cannot_write_host_claims_in_plan(self):
        for bad in (
            dict(evidence={"specimen_id": "manual"}),
            dict(parts={"frame": "x", "leaf": "x"}),
            dict(parameters={"friction": 0.5}),
            dict(parameters={"clearance_mm": True}),
            dict(parameters={"bore_radius_mm": 12.0}),
        ):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                validate_plan(
                    dict(joint_protocols={"j": dict(family="print_in_place_hinge", **bad)})
                )
        with self.assertRaises(ValueError):
            validate_plan(
                dict(joint_protocols={"unknown": dict(family="ratchet")}), source=dict(joints=[])
            )


class SpecimenBinding(unittest.TestCase):
    def setUp(self):
        self.meshes = {
            "a": trimesh.creation.box([8.0, 8.0, 8.0]),
            "b": trimesh.creation.box([4.0, 8.0, 5.0]).apply_translation([18.0, 0.0, 0.0]),
        }
        self.holding = dict(
            protocol="friction_hold",
            continuous=True,
            limits_rad=[-0.2, 1.0],
            lower_torque_nm=0.012,
            upper_torque_nm=0.016,
        )
        self.record = specimen(self.meshes, holding=self.holding)
        self.contract = dict(
            joint_evidence={"j": self.record},
            joint_use={"j": dict(intent="hold_angle", external_torque_nm=0.01)},
        )

    def test_triangle_order_and_exact_geometry(self):
        reordered = {}
        for k, m in reversed(self.meshes.items()):
            vertices = m.vertices[::-1].copy()
            faces = len(vertices) - 1 - m.faces[::-1, ::-1]
            reordered[k] = trimesh.Trimesh(vertices, faces, process=False)
        self.assertEqual(mesh_digest(self.meshes), mesh_digest(reordered))
        self.assertEqual(verified_evidence(reordered, self.contract, "j"), self.record)
        reordered["b"].vertices += [0.0, 1e-9, 0.0]
        self.assertEqual(verified_evidence(reordered, self.contract, "j"), {})

    def test_input_validation(self):
        for fields in [
            dict(mesh_sha256="a" * 63),
            dict(specimen_id=" "),
            dict(friction=np.nan),
            dict(lower_torque_nm=0.1),
            dict(holding=dict(self.holding, continuous=1)),
            dict(holding=dict(self.holding, upper_torque_nm=0.01)),
        ]:
            with self.subTest(fields=fields), self.assertRaises(ValueError):
                validate_evidence(dict(joint_evidence={"j": dict(self.record, **fields)}))

    def test_nonthreaded_hold_with_host_measurement(self):
        plan = dict(
            parts={"a": "base", "b": "child"},
            joint_operations={"j": dict(protocol="friction_hold", operation="adjust under drag")},
        )
        source = dict(
            links=["base", "child"],
            joints=[
                dict(
                    name="j",
                    type="revolute",
                    parent="base",
                    child="child",
                    limits=[-0.1, 0.8],
                    axis=[0, 1, 0],
                    origin_mm=[0, 0, 0],
                )
            ],
        )

        def result():
            return evaluate_operations(self.meshes, plan, source, self.contract)["joints"][0]

        self.assertEqual(result()["holding_status"], "supported")
        self.holding["continuous"] = False
        self.assertEqual(result()["holding_status"], "unknown")
        self.holding["continuous"] = True
        self.contract["joint_use"]["j"]["external_torque_nm"] = 0.02
        self.assertEqual(result()["holding_status"], "fail")
        self.holding.pop("upper_torque_nm")
        self.assertEqual(result()["holding_status"], "unknown")

    def test_limits_and_protocol_must_match(self):
        for limits, protocol in [
            ([-0.5, 1.0], "friction_hold"),
            ([-0.1, 0.2], "release_adjust_lock"),
            (None, "friction_hold"),
        ]:
            with self.subTest(limits=limits, protocol=protocol):
                row = holding_evidence(self.record, 0.01, protocol, limits)
                self.assertEqual(row["status"], "unknown")
