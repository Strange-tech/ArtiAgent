"""Exercise the actual hand-off from the trusted catalog to isolated bpy and C2."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from generation.assessment import function_targets, measurements
from generation.session import check_plan, store_design
from modeling.blender import render_part
from modeling.sandbox import supported
from modeling.export import save
from modeling.joint_assets import definition, extend_assets
from verification.incremental import Cache
from verification.joint_protocols import evaluate, mesh_digest
from verification.physics.operation import evaluate_operations


class JointHost(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.w = Path(temp.name)
        self.source = dict(
            joints=[
                dict(
                    name="fold",
                    type="revolute",
                    limits=[0.0, 1.0],
                    parent="fixed",
                    child="moving",
                    axis=[0.0, 0.0, 1.0],
                    origin_mm=[0.0, 0.0, 0.0],
                )
            ]
        )
        self.c = dict(fixed_plan={}, gap_mm=[0.2, 0.5])
        self.plan = dict(
            parts={"base": "fixed", "arm": "moving"},
            assembly=[dict(part="base", print_with=["arm"])],
            joint_protocols={
                "fold": dict(family="print_in_place_hinge", parts=dict(frame="base", leaf="arm"))
            },
        )
        self.code = 'def build(part):\n    return asset("joint_0_frame" if part=="base" else "joint_0_leaf")\n'
        save(self.w / "source.json", self.source)
        self.out = self.w / "build"
        self.out.mkdir()
        store_design(self.w, self.code, check_plan(self.plan, self.c))

    def test_roles_host_rejects_unsafe_and_unknown_parameters(self):
        entry = self.plan["joint_protocols"]["fold"]
        self.assertEqual(definition(entry["family"])["parts"], ["frame", "leaf"])
        for extras in (
            dict(status="pass"),
            dict(parameters={"scale_mm": False}),
            dict(parts=dict(frame="base", leaf="base")),
            dict(parameters={"clearance_mm": 0.3, "preload": 1}),
        ):
            with patch.dict(entry, extras), self.assertRaises(ValueError):
                check_plan(self.plan, self.c)
        with self.assertRaises(ValueError):
            check_plan(self.plan, dict(self.c, guidance="c2_only"))
        with self.assertRaises(ValueError):
            extend_assets(self.w, self.out, {"joint_0_frame": self.w})
        with self.assertRaises(ValueError):
            store_design(self.w, self.code, dict(self.plan, joint_protocols={"typo": entry}))

    def test_cache_invalidates_after_dimension_edit(self):
        key = Cache(self.w, self.out, False).fingerprint("base")
        self.plan["joint_protocols"]["fold"]["parameters"] = {"scale_mm": 12}
        save(self.w / "plan.json", self.plan)
        self.assertIsNotNone(key)
        self.assertNotEqual(key, Cache(self.w, self.out, False).fingerprint("base"))

    @unittest.skipUnless(supported(), "Native OS sandbox required")
    def test_isolated_build_and_screen_real_stls(self):
        meshes = {
            part: render_part(self.w, self.out, part, draft=False)[0] for part in self.plan["parts"]
        }
        result = evaluate(meshes, self.plan, self.source, self.c)
        self.assertEqual(result["status"], "conditional", result)
        self.assertEqual(result["mesh_sha256"], mesh_digest(meshes))
        self.assertEqual(result["digital_blockers"], [])
        self.assertIn("fold/first_release", result["specimen_pending"])

    def test_mixed_coordinates_keep_units_and_no_scalar_ends(self):
        row = dict(
            stage="motion_range",
            mode="multi_dof",
            joint="c",
            required=[[-1, 1], [-2, 2]],
            coordinate_units=["mm", "rad"],
            status="unknown",
            coverage="pass",
            tolerance=None,
        )
        out = measurements(dict(checks=[row]))[0]
        self.assertEqual(out["coordinate_units"], ["mm", "rad"])
        self.assertFalse(out["ends"])

    def test_nonthreaded_host_holding_bound(self):
        import trimesh

        parts = {
            "base": trimesh.creation.box(),
            "arm": trimesh.creation.box().apply_translation([3, 0, 0]),
        }
        plan = dict(
            self.plan,
            joint_operations={"fold": dict(protocol="friction_hold", operation="push to adjust")},
        )
        trial = dict(
            mesh_sha256=mesh_digest(parts),
            specimen_id="unit test",
            holding=dict(
                protocol="friction_hold",
                lower_torque_nm=0.12,
                limits_rad=[0.0, 1.0],
                continuous=True,
            ),
        )
        contract = dict(
            self.c, joint_evidence={"fold": trial}, joint_use={"fold": dict(intent="hold_angle")}
        )
        with patch(
            "verification.physics.gravity_load.gravity_loads",
            return_value={"fold": dict(status="measured", peak_abs_nm=0.10)},
        ):
            op = evaluate_operations(parts, plan, self.source, contract)
            self.assertEqual(op["joints"][0]["status"], "supported", op)
            parts["arm"].apply_translation([0.1, 0, 0])
            self.assertEqual(
                evaluate_operations(parts, plan, self.source, contract)["joints"][0]["status"],
                "unknown",
            )
        report = dict(
            checks=[dict(stage="motion_range", joint="fold", status="unknown", coverage="pass")],
            operation=op,
            physical_simulation=dict(status="simulated", summary=dict(fold="traversed")),
        )
        self.assertNotIn(
            "fold/holding", function_targets(report, self.source, contract)["physics_blockers"]
        )
