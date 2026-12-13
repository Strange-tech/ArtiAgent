"""Offline C2 must compare the original archives, including incomplete exports."""

import json
import tempfile
import unittest
from pathlib import Path

import trimesh

from generation.session import tree
from modeling.export import save
from synthesis.preprocess import sha
from verification.replay_motion import frozen_inputs, main, read_manifest, replay


class ReplayMotionTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        self.seed, self.build = self.root / "seed", self.root / "build"
        self.seed.mkdir()
        self.build.mkdir()
        self.manifest = self.root / "manifest.json"
        self.output = self.root / "output"
        joint = dict(
            name="slide",
            type="prismatic",
            parent="a",
            child="b",
            limits=[0, 1],
            axis=[1, 0, 0],
            origin_mm=[0, 0, 0],
        )
        save(
            self.seed / "source.json",
            dict(digest="scene", links={"a": {}, "b": {}}, joints=[joint]),
        )
        plan = dict(
            parts={"body": "a", "tray": "b"}, assembly=[dict(part="body", print_with=["tray"])]
        )
        save(self.build / "plan.json", plan)
        (self.build / "design.py").write_text("raise RuntimeError('must not run')")
        for i, part in enumerate(plan["parts"]):
            mesh = trimesh.creation.box()
            mesh.apply_translation([2 * i, 0, 0])
            mesh.export(self.build / (part + ".stl"))
        self.row = dict(
            id="native-01",
            case="01",
            method="native",
            seed="seed",
            build="build",
            source_digest="scene",
            seed_sha256=tree(self.seed),
            plan_sha256=sha(self.build / "plan.json"),
            stl_sha256={n: sha(self.build / (n + ".stl")) for n in plan["parts"]},
        )

    def test_geometry_coverage_and_coprint_are_separate(self):
        save(self.manifest, [self.row])
        main([str(self.manifest), str(self.output), "--cases", "01"])
        report = json.loads((self.output / "native-01.json").read_text())
        stage = {item["stage"]: item for item in report["checks"]}
        self.assertEqual(stage["geometry"]["status"], "pass")
        self.assertEqual(stage["motion_range"]["coverage"], "pass")
        self.assertEqual(stage["assembly"]["status"], "pass")
        self.assertEqual(stage["co_print_gap"]["status"], "unknown")
        self.assertFalse(report["missing_parts"])
        self.assertEqual(sha(self.build / "plan.json"), self.row["plan_sha256"])

    def test_archived_missing_or_broken_mesh_keeps_partial_report(self):
        path = self.build / "tray.stl"
        for kind in ("missing", "broken"):
            with self.subTest(kind=kind):
                if kind == "missing":
                    path.unlink()
                    self.row["stl_sha256"]["tray"] = None
                else:
                    mesh = trimesh.creation.box()
                    mesh.update_faces([0, 1])
                    mesh.export(path)
                    self.row["stl_sha256"]["tray"] = sha(path)
                save(self.manifest, [self.row])
                report = replay(read_manifest(self.manifest)[0])
                self.assertEqual(report["missing_parts"], ["tray"])
                stage = {item["stage"]: item for item in report["checks"]}
                self.assertEqual(stage["geometry"]["checked_parts"], ["body"])
                self.assertEqual(stage["motion_range"]["coverage"], "unknown")

    def test_mismatched_pair_rejected_before_filtering(self):
        save(self.manifest, [self.row, dict(self.row, id="ours-01", seed_sha256="other")])
        with self.assertRaisesRegex(ValueError, "Mismatched"):
            read_manifest(self.manifest, ["native-01"])

    def test_no_override_or_modified_mesh(self):
        save(self.manifest, [self.row])
        row = read_manifest(self.manifest)[0]
        with self.assertRaisesRegex(ValueError, "fixed_plan"):
            frozen_inputs(dict(row, fixed_plan={"assembly": []}))
        (self.build / "body.stl").write_bytes(b"replaced")
        with self.assertRaisesRegex(ValueError, "Changed STL"):
            replay(row)
