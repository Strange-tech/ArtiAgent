"""Host exports are derived from the last audited build and never count as verification."""

import io
import json
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from unittest.mock import patch

import numpy as np
import trimesh

from generation import artifacts, cli, session
from modeling.export import save
from modeling.presentation import _separate


class ExperimentExports(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.run_dir = Path(temp.name).resolve() / "lift run"
        self.session = self.run_dir / "session"
        self.candidate = self.session / "candidate-example"
        self.build = self.candidate / "runs" / "build-sample"
        self.build.mkdir(parents=True)
        (self.session / "current").write_text(self.candidate.name)
        save(self.build / "plan.json", dict(parts={"base": "base"}))
        save(self.build / "source.json", dict(links={"base": {}}, joints=[]))
        save(self.build / "constraints.json", {})
        save(self.build / "report.json", dict(status="incomplete"))
        trimesh.creation.box().export(self.build / "base.stl")
        self.record()

    def record(self):
        report = self.build / "report.json"
        result = dict(candidate=self.candidate.name, revision=session.revision(self.candidate),
                      report=str(report), report_sha256=session.digest(report.read_bytes()),
                      build_sha256=session.tree(self.build))
        event = dict(op="verify", previous=None, result=result)
        head = session.key(event)
        (self.session / "audit.jsonl").write_text(json.dumps(dict(event, hash=head)) + "\n")
        self.evidence = dict(mode="fabrication", audit_head=head, current_verification=True,
                             report=str(report), report_sha256=result["report_sha256"],
                             automatic_checks="blocked")

    def invoke(self, *args):
        out, err = io.StringIO(), io.StringIO()
        with redirect_stdout(out), redirect_stderr(err):
            code = cli.main(list(args))
        return code, json.loads(out.getvalue()), err.getvalue()

    def test_generate_exports_even_when_inconclusive_and_keeps_verdict(self):
        self.add_plates(["pass"])
        before = session.tree(self.session)
        with (patch("generation.launch.launch", return_value=dict(exit_code=2, evidence=self.evidence)),
              patch("modeling.blender.assembly_scene", side_effect=RuntimeError("no Blender")),
              patch("modeling.presentation.still", side_effect=lambda m, p, **kw: p.write_bytes(b"png"))):
            code, result, log = self.invoke("generate", str(self.session), "anchor", "--progress", "lift")
        self.assertEqual(code, 2)
        self.assertEqual(result["evidence"], self.evidence)
        self.assertEqual(set(result["exports"]["files"]), {
            "preview.html", "assembly.png", "exploded.png", "plate-01.3mf", "plate-01.sliced.3mf"})
        self.assertEqual(set(result["exports"]["errors"]), {"model.blend", "simulation.mp4", "verification.html"})
        self.assertIn("no Blender", log)
        self.assertIn("No recorded MuJoCo", log)
        self.assertEqual(session.tree(self.session), before)
        self.assertFalse((self.run_dir / "simulation.mp4").exists())

    def add_plates(self, statuses):
        folder = self.build / "print"
        folder.mkdir()
        plates = []
        checks = [dict(stage="plate_layout", plates=plates)]
        for i, status in enumerate(statuses, 1):
            key = f"plate-{i:02d}"
            name, sliced = key + ".3mf", key + ".sliced.3mf"
            plates.append(dict(file=name))
            (folder / name).write_bytes(name.encode())
            # A slicer may leave an incomplete file even if it failed.
            (folder / sliced).write_bytes(sliced.encode())
            if status == "unknown":
                checks.append(dict(stage="slice", status=status, reason="Slicing disabled"))
            else:
                checks.append(dict(stage="slice", status=status, plate=key, file=sliced))
        save(self.build / "report.json", dict(status="incomplete", checks=checks))
        self.record()

    def test_backfill_preserves_edits_and_skips_failed_or_disabled_slices(self):
        self.add_plates(["pass", "fail", "unknown", "pass"])
        save(self.run_dir / "result.json", dict(evidence=self.evidence))
        for name in ("model.blend", "preview.html", "assembly.png", "exploded.png",
                     "simulation.mp4", "verification.html", "plate-01.3mf"):
            (self.run_dir / name).write_bytes(b"edited")
        before = session.tree(self.session)
        code, exported, log = self.invoke("export-results", str(self.run_dir))
        self.assertEqual(code, 0)
        self.assertIn("Slicing disabled", log)
        self.assertEqual(set(exported["skipped"]), {"plate-02.sliced.3mf", "plate-03.sliced.3mf"})
        self.assertEqual(set(exported["files"]), {"plate-01.sliced.3mf", "plate-02.3mf",
                         "plate-03.3mf", "plate-04.3mf", "plate-04.sliced.3mf"})
        for name in exported["files"]:
            self.assertEqual((self.run_dir / name).read_bytes(), name.encode())
        for name in exported["skipped"]:
            self.assertFalse((self.run_dir / name).exists())
        self.assertEqual((self.run_dir / "plate-01.3mf").read_bytes(), b"edited")
        self.assertEqual(session.tree(self.session), before)

    def test_offline_export_preserves_existing_files_and_partial_failures(self):
        result = self.run_dir / "result.json"
        result.write_text(json.dumps(dict(evidence=self.evidence)), encoding="utf-8-sig")
        (self.run_dir / "model.blend").write_bytes(b"edited by user")

        def broken(meshes, output, **kwargs):
            output.write_bytes(b"partial")
            raise RuntimeError("interrupted")

        before = session.tree(self.session)
        with (patch("generation.launch.launch") as client,
              patch("modeling.presentation.still", side_effect=broken)):
            code, exported, _ = self.invoke("export-results", str(self.run_dir))
        client.assert_not_called()
        self.assertEqual(code, 2)
        self.assertEqual(exported["preserved"], ["model.blend"])
        self.assertEqual((self.run_dir / "model.blend").read_bytes(), b"edited by user")
        self.assertFalse((self.run_dir / "assembly.png").exists())
        self.assertFalse(list(self.run_dir.glob(".export-*")))
        self.assertEqual(session.tree(self.session), before)
        self.assertIn("Prescribed motion", (self.run_dir / "preview.html").read_text(encoding="utf-8"))

    def test_stale_or_tampered_build_is_never_exported(self):
        for path in (self.build / "extra", self.candidate / "design.py"):
            with self.subTest(path=path):
                path.write_bytes(b"changed")
                with self.assertRaises(ValueError):
                    artifacts._current_build(self.session, self.evidence)
                path.unlink()
        with self.assertRaisesRegex(ValueError, "audit"):
            artifacts._current_build(self.session, dict(self.evidence, audit_head="changed"))

    def test_c2_downloads_are_embedded_outside_the_build(self):
        out = self.build / "independent"
        out.mkdir()
        path = "joint-0-seed-0.json"
        save(out / "contract.json", dict(targets=[dict(origin_mm=[0, 0, 0], axis=[0, 0, 1])]))
        save(out / "summary.json", dict(geometry="pass", assembly="pass", joints=[
            dict(joint="pivot", runs=[dict(path=path)], motion="pass", reason=None)]))
        save(out / path, dict(seed=0, contract=dict(moving=["base"]), scopes=[
            dict(witness=dict(replay=dict(status="clear"), path=[{}], original_path=[{}],
                              error=dict(lower_mm=0.1)))]))
        self.record()
        before = session.tree(self.build)
        page = self.run_dir / "verification.html"
        with patch("verification.witness_view.frames", return_value=[]):
            artifacts._gallery(self.build, self.evidence, page)
        content = page.read_text(encoding="utf-8")
        payload, _ = json.JSONDecoder().raw_decode(content.split("const DATA=", 1)[1])
        group, = payload["groups"].values()
        self.assertEqual(group[0]["tracks"]["0-0"]["record"], session.read(out / path))
        self.assertEqual(session.tree(self.build), before)

    def test_exploded_projection_separates_coincident_parts(self):
        boxes = np.repeat(np.array([[[-3., -4.], [3., 4.]]]), 8, axis=0)
        shifted = boxes + _separate(boxes)[:, None, :]
        for i, (lo, hi) in enumerate(shifted):
            for low, high in shifted[i+1:]:
                self.assertTrue(np.any((lo > high) | (low > hi)))
