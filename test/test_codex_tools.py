import io
import json
import os
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import trimesh

from generation.cli import emit, main, payload, summarize
from synthesis.source import prepare
from modeling.blender import executable


class JsonPipes(unittest.TestCase):
    def test_utf8_input_and_lossless_output_on_legacy_code_page(self):
        message = {"name": "滑轨 ⚙"}
        raw = json.dumps(message, ensure_ascii=False).encode("utf-8")
        with (
            io.TextIOWrapper(io.BytesIO(raw), encoding="gbk") as source,
            io.TextIOWrapper(io.BytesIO(), encoding="gbk") as target,
            patch("sys.stdin", source),
            redirect_stdout(target),
        ):
            emit(payload("-"))
            target.flush()
            self.assertEqual(json.loads(target.buffer.getvalue()), message)


class CodexToolsTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        trimesh.creation.box(extents=[0.02] * 3).export(root / "box.stl")
        urdf = root / "model.urdf"
        urdf.write_text(
            '<robot><link name="box"><visual><geometry><mesh filename="box.stl"/></geometry></visual></link></robot>'
        )
        self.w = root / "work"
        prepare(urdf, self.w)

    def call(self, *args):
        out = io.StringIO()
        with redirect_stdout(out):
            code = main([str(x) for x in args])
        return code, [json.loads(line) for line in out.getvalue().splitlines()]

    def test_batch_reuses_solids_and_reports_independent_errors(self):
        from verification.geometry import load_volume

        ray = dict(
            domain="source",
            op="ray",
            parts=["body_0_0"],
            origin_mm=[-20, 0, 0],
            end_mm=[20, 0, 0],
        )
        with (
            patch("verification.geometry.load_volume", wraps=load_volume) as load,
            patch("sys.stdin", io.StringIO(json.dumps([ray, {}, ray]))),
        ):
            code, rows = self.call("query", self.w, "-")
            self.assertEqual(load.call_count, 1)
        self.assertEqual(code, 1)
        self.assertIn("error", rows[1])
        self.assertEqual(rows[0]["result"], rows[2]["result"])
        self.assertEqual(rows[2]["result"]["result"]["body_0_0"]["count"], 2)

    @patch.dict(os.environ, {"BAMBU_STUDIO_BIN": ""})
    def test_verification_is_uncached_and_never_certifies_printing(self):
        try:
            executable()
        except FileNotFoundError:
            self.skipTest("Blender unavailable")
        code, [summary] = self.call("compile", self.w)
        self.assertEqual(code, 2, summary)
        self.assertEqual(summary["automatic_checks"], "incomplete")
        self.assertTrue(Path(summary["views"][0]).is_file())
        code, [summary] = self.call("verify", self.w, "--no-views")
        self.assertEqual(code, 2, summary)
        self.assertEqual(summary["cache"]["mode"], "full")
        self.assertEqual(summary["automatic_checks"], "incomplete")
        self.assertFalse(summary["print_ready"])
        self.assertEqual(
            self.call("status", self.w)[1][0]["automatic_checks"], "historical_only"
        )
        (self.w / "design.py").write_text("def build(part): raise ValueError(part)")
        code, [summary] = self.call("verify", self.w)
        self.assertEqual(code, 1)
        self.assertEqual(summary["automatic_checks"], "blocked")

    def test_unknown_manufacturing_route_still_blocks_a_mechanism(self):
        report = dict(directory=str(self.w), status="incomplete", renders=["arm", "base"],
                      checks=[dict(stage="motion", status="pass"),
                              dict(stage="fabrication_route", status="unknown")])
        result = summarize(report, True)
        self.assertEqual(result["automatic_checks"], "blocked")
        self.assertEqual(result["blockers"], [{"stage": "fabrication_route"}])

    def test_only_complete_uncached_checks_can_be_validated(self):
        report = dict(
            directory=str(self.w),
            status="success",
            renders=["box"],
            checks=[dict(stage="geometry", status="pass")],
        )
        self.assertEqual(
            summarize(report, False)["automatic_checks"], "needs_full_verification"
        )
        result = summarize(report, True)
        self.assertEqual(result["automatic_checks"], "validated")
        self.assertFalse(result["print_ready"])
        self.assertEqual(result["physical_simulation"]["status"], "unknown")

    def test_prepare_cli_preserves_an_existing_design(self):
        target = self.w.parent / "cli"
        args = ("prepare", self.w.parent / "model.urdf", "--work", target)
        code, [info] = self.call(*args)
        self.assertEqual(code, 0, info)
        self.assertEqual(info["joints"], [])
        self.assertTrue((target / "design.py").is_file())
        design = target / "design.py"
        design.write_text("# user edits")
        code, _ = self.call(*args)
        self.assertEqual(code, 0)
        self.assertEqual(design.read_text(), "# user edits")
        mesh = self.w.parent / "box.stl"
        trimesh.creation.box(extents=[0.03] * 3).export(mesh)
        code, [err] = self.call(*args)
        self.assertEqual(code, 1)
        self.assertIn("Inputs changed", err["error"])
        self.assertEqual(design.read_text(), "# user edits")
