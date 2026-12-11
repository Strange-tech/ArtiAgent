"""Host policy, range priority and replay evidence across C2 entry points."""

import copy
import csv
import math
import tempfile
import unittest
from pathlib import Path

import trimesh

from verification.contract import data, digest, freeze
from verification.finite_motion.paths import edge
from verification.independent import save
from verification.motion_coverage import check_motion
from verification.motion_range import (
    evaluate_ranges, frozen_policies, host_policies, include_replayed_travel, policies,
)
from verification.range_audit import run
from verification.solids import SurfaceDistances, solid
from verification.validation import blockers


def slider():
    return dict(name="slide", type="prismatic", parent="base", child="tray",
                axis=[1, 0, 0], origin_mm=[0, 0, 0], limits=[-1, 1])


def assembly():
    # At each end a small stop blocks the axis after 0.05 mm.
    # A sideways displacement lets the tray pass either stop.
    meshes = {"tray": trimesh.creation.box([1, .25, .25])}
    for sign, name in [(-1, "left"), (1, "right")]:
        meshes[name] = trimesh.creation.box([.1, .25, .25]).apply_translation(
            [1.6 * sign, 0, 0]
        )
    owners = {"tray": "tray", "left": "base", "right": "base"}
    source = dict(links={"tray": {"visuals": [{"module": "tray"}]}, "base": {}},
                  joints=[slider()])
    return meshes, owners, source


def save_assembly(root):
    meshes, owners, source = assembly()
    save(root / "source.json", source)
    save(root / "plan.json", {"parts": owners})
    (root / "inputs").mkdir()
    meshes["tray"].export(root / "inputs/tray.stl")
    for name, mesh in meshes.items():
        mesh.export(root / (name + ".stl"))
    return source


class RangePolicyTests(unittest.TestCase):
    def test_units_and_play_tolerance_are_independent(self):
        source = {"joints": [
            slider(), dict(slider(), name="tilt", type="revolute"),
            dict(slider(), name="wheel", type="continuous"),
            {"name": "fixed", "type": "fixed"},
        ]}
        override = {
            "slide": {"tolerance_mm": 12, "range": {"tolerance_mm": [.1, .25]}},
            "tilt": {"range": {"tolerance_deg": [5, 10]}},
        }
        rules = policies(source, override)
        self.assertEqual(rules["slide"]["tolerance"], [.1, .25])
        self.assertEqual(rules["tilt"]["tolerance"], list(map(math.radians, [5, 10])))
        self.assertEqual(rules["wheel"]["mode"], "continuous")
        self.assertNotIn("fixed", rules)
        self.assertEqual(policies(source)["slide"]["tolerance"], [0, 0])
        special = policies(source, {"slide": {"range": {"mode": "coverage_only"}}})
        self.assertEqual(special["slide"]["mode"], "coverage_only")

    def test_bad_inputs(self):
        source = {"joints": [slider()]}
        for cfg in (
            {"typo": {}}, {"slide": None}, {"slide": {"range": []}},
            {"slide": {"range": {"tolerance_deg": [1, 2]}}},
            {"slide": {"range": {"mode": "continuous"}}},
            {"slide": {"range": {"mode": "coverage_only", "tolerance_mm": [1, 2]}}},
        ):
            with self.subTest(cfg=cfg), self.assertRaises(ValueError):
                policies(source, cfg)
        for tol in (1, [1], [1, 2, 3], [-1, 0], [True, 0], [0, math.inf], [math.nan, 0]):
            with self.subTest(tol=tol), self.assertRaises(ValueError):
                policies(source, {"slide": {"range": {"tolerance_mm": tol}}})
        for limits in ([2, 1], [0, math.inf], [False, 1], 1):
            with self.subTest(limits=limits), self.assertRaises(ValueError):
                policies({"joints": [dict(slider(), limits=limits)]})

    def test_frozen_and_legacy_contracts(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            source = save_assembly(root)
            override = {"slide": {"tolerance_mm": 4, "range": {"tolerance_mm": [.1, .2]}}}
            save(root / "constraints.json", {"independent_c2": {"overrides": override}})
            frozen = freeze(root)
            self.assertEqual(frozen["version"], 2)
            target = frozen["targets"][0]
            self.assertEqual(target["tolerance_mm"], 4)
            self.assertIsNone(target["allowed"])
            self.assertEqual(target["range"]["tolerance"], [.1, .2])
            save(root / "c2_contract.json", frozen)
            self.assertEqual(host_policies(root, source), policies(source, override))
            changed = copy.deepcopy(frozen)
            changed["targets"][0]["range"]["tolerance"][0] = 100
            with self.assertRaises(ValueError):
                frozen_policies(source, changed)
            save(root / "constraints.json", {})
            with self.assertRaises(ValueError):
                host_policies(root, source)
            # Unrestricted legacy play scoring did not declare optional stops.
            legacy = copy.deepcopy(frozen)
            legacy["version"] = 1
            legacy["targets"][0].pop("range")
            legacy.pop("sha256")
            legacy["sha256"] = digest(legacy)
            self.assertEqual(frozen_policies(source, legacy), policies(source))


class RangeEvidenceTests(unittest.TestCase):
    def test_axial_pass_cannot_clear_coupled_motion(self):
        meshes, owners, source = assembly()
        bodies = {k: solid(m) for k, m in meshes.items()}
        distances = SurfaceDistances()
        motions = check_motion(meshes, owners, source, bodies, distances)
        self.assertEqual(motions[0]["status"], "pass")
        rules = policies(source, {"slide": {"range": {"tolerance_mm": [.1, .1]}}})

        def evaluate(full, budget, geometry="pass"):
            return evaluate_ranges(
                meshes, owners, source, bodies, distances, motions, rules,
                geometry=geometry, full=full, escape_budget=budget,
            )[0]

        for full in (False, True):
            row = evaluate(full, 0)
            self.assertEqual(row["coverage"], "pass")
            self.assertEqual(row["nominal_status"], "pass")
            self.assertEqual(row["status"], "unknown")
        row = evaluate(True, 20)
        self.assertEqual(row["nominal_status"], "pass")
        self.assertEqual(row["status"], "fail")
        self.assertEqual(row["escape"]["upper"]["replay"]["status"], "clear")
        invalid = evaluate(True, 20, "fail")
        self.assertEqual(invalid["status"], "unknown")
        self.assertIsNone(invalid["escape"])

    def test_tree_witness_uses_intermediate_extrema_and_group_scope(self):
        joint = dict(slider(), type="revolute")
        row = dict(mode="bounded", status="unknown", required=[-1, 1],
                   tolerance=[.1, .1], unit="rad", coverage="pass")
        path = [{"child": edge([x, 0, 0], [0, 0, 0])}
                for x in (2 * math.pi, -2 * math.pi)]
        witness = dict(path=path, replay={"status": "clear"})

        def include(connector, item):
            result = {"scopes": [dict(connector=connector, witness=item)]}
            include_replayed_travel(row, joint, result, "trial.json")

        include(None, dict(witness, replay={"status": "unknown"}))
        self.assertNotIn("tree_overtravel", row)
        include("pin", witness)
        self.assertEqual(row["status"], "unknown")
        self.assertEqual(row["free_connector_overtravel"]["upper"]["connector"], "pin")
        include(None, witness)
        self.assertEqual(row["status"], "fail")
        hit = row["tree_overtravel"]["upper"]
        self.assertEqual(hit["vertex"], 1)
        self.assertAlmostEqual(hit["travel"], 2 * math.pi)
        self.assertNotIn("lower", row["tree_overtravel"])

    def test_coverage_and_limits_precede_secondary_failures(self):
        checks = [
            dict(stage="play", status="fail"),
            dict(stage="motion_range", status="unknown"),
            dict(stage="motion", status="fail"),
            dict(stage="geometry", status="fail"),
            dict(stage="motion_range", status="fail", diagnostic_only=True),
        ]
        report = dict(status="failure", renders=[{}, {}], checks=checks)
        self.assertEqual([r["stage"] for r in blockers(report)],
                         ["geometry", "motion", "motion_range", "play"])

    def test_single_build_report_and_frozen_rerun(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            build, out = root / "build", root / "audit"
            save_assembly(build)
            rows = run(build, out, 1, seed=build, slide_mm=[.1, .1])
            row = rows[0]["ranges"][0]
            self.assertEqual(row["status"], "fail")
            self.assertEqual(row["nominal_status"], "pass")
            self.assertEqual(data(out / "ranges.json"), rows)
            self.assertTrue((out / "index.html").is_file())
            with (out / "ranges.csv").open(encoding="utf-8-sig") as f:
                exported = list(csv.DictReader(f))
            self.assertEqual(exported[0]["status"], "fail")
            self.assertEqual(exported[0]["unit"], "mm")
            with self.assertRaises(ValueError):
                run(build, out, 1, seed=build, slide_mm=[.5, .5])


if __name__ == "__main__":
    unittest.main()
