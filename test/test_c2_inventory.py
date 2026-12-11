import json
import unittest

import trimesh

from verification.compiler import checks_status
from verification.inventory import inventory, resolve_retention


def box(center, extents):
    return trimesh.creation.box(extents).apply_translation(center)


def fixture():
    meshes = {
        "p": box([-2.5, 0, 0], [2, 10, 3]),
        "q": box([2.5, 0, 0], [2, 10, 3]),
        "unlabelled": trimesh.creation.cylinder(radius=1.25, height=7, sections=24),
    }
    plan = dict(parts={"p": "a", "q": "b", "unlabelled": "b"})
    source = dict(
        links={
            owner: dict(visuals=[dict(bounds_mm=meshes[name].bounds.tolist())])
            for owner, name in [("a", "p"), ("b", "q")]
        },
        joints=[
            dict(
                name="hinge",
                parent="a",
                child="b",
                type="revolute",
                origin_mm=[0, 0, 0],
                axis=[0, 0, 1],
            )
        ],
    )
    return meshes, plan, source


class IndependentHardware(unittest.TestCase):
    def test_unlabelled_pin_found_without_declared_assembly(self):
        inv = inventory(*fixture(), "hinge")
        json.dumps(inv, allow_nan=False)
        self.assertEqual(inv["main_parts"], {"a": "p", "b": "q"})
        pin, = inv["candidates"]
        self.assertEqual(pin["kind"], "pin_candidate")
        self.assertEqual(pin["confidence"], "high")
        self.assertEqual([p["state"] for p in pin["probes"]], ["clear", "clear"])
        # Deliberate extraction alone does not establish operating loss.
        self.assertEqual(inv["retention"]["status"], "not_run")

    def test_slider_stop_uses_independent_insertion_axis(self):
        meshes, plan, source = fixture()
        source["joints"][0]["type"] = "prismatic"
        plan["assembly"] = [dict(part="unlabelled", insert=[0, 1, 0])]
        inv = inventory(meshes, plan, source, "hinge")
        part, = inv["candidates"]
        self.assertEqual(part["axis"], [0, 1, 0])
        self.assertEqual(part["kind"], "auxiliary_candidate")

    def test_invalid_start_or_missing_part_cannot_establish_blocked_pull(self):
        meshes, plan, source = fixture()
        meshes["unlabelled"].apply_translation([0.5, 0, 0])
        inv = inventory(meshes, plan, source, "hinge")
        self.assertEqual(inv["retention"]["status"], "unknown")
        self.assertFalse(inv["candidates"][0]["probes"])
        del meshes["unlabelled"]
        self.assertEqual(inventory(meshes, plan, source, "hinge")["retention"]["status"], "unknown")

    def test_integral_only_marks_separate_hardware_inapplicable(self):
        meshes, plan, source = fixture()
        del meshes["unlabelled"], plan["parts"]["unlabelled"]
        inv = inventory(meshes, plan, source, "hinge")
        self.assertEqual(resolve_retention(inv, [])["status"], "not_applicable")

    def test_per_part_operating_evidence_required(self):
        inv = inventory(*fixture(), "hinge", probes=False)
        checks = [dict(stage="physical", joint="other", retention=[
            dict(part="unlabelled", status="pass")
        ])]
        self.assertEqual(resolve_retention(inv, checks)["status"], "not_run")
        checks[0]["joint"] = "hinge"
        self.assertEqual(resolve_retention(inv, checks)["status"], "pass")
        inv["candidates"].append(dict(part="second"))
        self.assertEqual(resolve_retention(inv, checks)["status"], "unknown")
        checks.append(dict(stage="retention_path", part="second", status="fail"))
        self.assertEqual(resolve_retention(inv, checks)["status"], "fail")

    def test_required_unrun_is_incomplete_and_failed_render_remains_failure(self):
        checks = [dict(status="pass"), dict(status="not_applicable")]
        self.assertEqual(checks_status(checks), "success")
        checks.append(dict(status="not_run"))
        self.assertEqual(checks_status(checks), "incomplete")
        checks.append(dict(status="fail", diagnostic_only="rejected/part.stl"))
        self.assertEqual(checks_status(checks), "failure")
