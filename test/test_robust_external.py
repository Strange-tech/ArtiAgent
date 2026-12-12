"""Host dispatch and diagnostic provenance for the optional C2 probes."""

import importlib.util
import io
import json
import os
import shutil
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch

import trimesh

from generation.cli import main, summarize
from verification.external import categories, evaluate, robustness_probes

HAVE_WORKER = shutil.which("c++") and (
    os.getenv("ARTIAGENT_MUJOCO_PYTHON")
    or (Path(sys.executable).resolve().parents[2] / "mujoco/bin/python").is_file()
    or importlib.util.find_spec("mujoco")
)


class RobustExternal(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.work = Path(tmp.name)
        self.build = self.work / "frozen"
        self.build.mkdir()
        self.plan = dict(parts={"base": "base", "slider": "slider"},
                         assembly=[dict(part="base", print_with=["slider"])])
        self.source = dict(
            links={"base": {}, "slider": {}},
            joints=[dict(name="slide", parent="base", child="slider",
                         axis=[1, 0, 0], type="prismatic", origin_mm=[0, 0, 0],
                         limits=[0, 2])],
        )
        self.report = dict(
            renders=[dict(part="base"), dict(part="slider")],
            status="incomplete", directory=str(self.build),
            checks=[dict(stage=s, status="pass") for s in ("geometry", "assembly", "motion")],
            fabrication_route=dict(mode="print_in_place", status="unknown"),
        )
        for name in ("plan", "source", "report"):
            (self.build / (name + ".json")).write_text(json.dumps(getattr(self, name)))
        for name, z in [("base", 0.), ("slider", 2.2)]:
            mesh = trimesh.creation.box(extents=[10, 10, 2])
            mesh.apply_translation([0, 0, z])
            mesh.export(self.build / (name + ".stl"))
        self.env = dict(
            status="measured",
            gravity=[dict(orientation="inverted", outcome="completed", detached=["cap"],
                          trace=[{"t": 0.}], hardware={"cap": {"detached": True}})],
            holding=[dict(joint="slide", case="positive", unit="mm", end_drift=2.8,
                          trace=[{"t": 0.}], outcome="completed")],
        )

    def call(self, *flags):
        stream = io.StringIO()
        with redirect_stdout(stream):
            code = main(["c2-evaluate", str(self.build), "--output", str(self.work / "probe"), *flags])
        return code, json.loads(stream.getvalue())

    def test_cli_real_gap_and_provenance(self):
        original = (self.build / "report.json").read_bytes()
        with patch("verification.physics.environment.screen_environment", return_value=self.env) as solver:
            code, data = self.call("--robustness", "--fine", "--offsets-mm", "0.05", "0.15")
        self.assertEqual(code, 0)
        self.assertTrue(solver.call_args.kwargs["fine"])
        self.assertNotIn("dynamics", data)
        self.assertNotIn("slice", data)
        self.assertEqual(data["environment"]["gravity"][0]["trace"], [{"t": 0.}])
        groups = data["categories"]
        self.assertEqual(set(groups), {"geometry_validity", "motion_range_fidelity",
                                      "constraint_integrity", "assemblability", "manufacturability"})
        self.assertEqual(groups["assemblability"]["check_source"], "saved_build")
        obs = groups["constraint_integrity"]["environment"]
        self.assertEqual(obs["gravity"][0]["detached"], ["cap"])
        self.assertNotIn("trace", obs["gravity"][0])
        self.assertEqual(obs["holding"][0]["end_drift"], 2.8)
        tol = groups["manufacturability"]["tolerance"]
        self.assertAlmostEqual(tol["critical_offset_mm"], 0.1, places=5)
        self.assertEqual({v["outcome"] for v in tol["scenarios"] if v["bias"] == "tight"},
                         {"interference", "sampled_clear"})
        self.assertEqual((self.build / "report.json").read_bytes(), original)
        self.assertFalse(data["print_ready"])

    def test_missing_mesh_blocks_without_fake_pass(self):
        (self.build / "slider.stl").unlink()
        with patch("verification.physics.environment.screen_environment") as solver:
            code, data = self.call("--robustness")
        self.assertEqual(code, 2)
        solver.assert_not_called()
        for key in ("environment", "tolerance"):
            self.assertEqual(data[key]["status"], "unknown")
            self.assertIn("slider", data[key]["reason"])

    def test_unavailable_engine_does_not_hide_tolerance(self):
        with patch("verification.physics.environment.screen_environment",
                   side_effect=RuntimeError("offline")):
            code, data = self.call("--holding", "--tolerance")
        self.assertEqual(code, 2)
        self.assertEqual(data["environment"]["requested"], dict(holding=True, inversion=False))
        self.assertEqual(data["environment"]["reason"], "offline")
        self.assertEqual(data["tolerance"]["status"], "measured")

    @unittest.skipUnless(HAVE_WORKER, "MuJoCo/C++ unavailable")
    def test_real_unretained_slider_escapes_when_inverted(self):
        # A loose block sits just above a plate with no geometric retention.
        code, data = self.call("--robustness")
        env = data["environment"]
        self.assertIn(code, (0, 2))
        self.assertEqual(env.get("free_dofs"), 6, env.get("reason"))
        self.assertEqual(len(env["gravity"]), 6)
        self.assertEqual(len(env["holding"]), 3)
        inverted = next(t for t in env["gravity"] if t["orientation"] == "inverted")
        self.assertEqual(inverted["outcome"], "completed")
        self.assertGreater(inverted["trace"][-1]["poses"]["slider"][2], 0.)
        self.assertTrue((self.work / "probe/environment/trials.json").is_file())

    def test_invalid_settings_rejected_before_output(self):
        for opts in [dict(holding=True, cycles=2), dict(tolerance=True, fine=True),
                     dict(inversion=True, offsets_mm=[.1]), dict(tolerance=True, offsets_mm=[0.]),
                     dict(robustness=True, offsets_mm=[float("inf")])]:
            with self.assertRaises(ValueError):
                evaluate(self.build, self.work / "probe", **opts)
        self.assertFalse((self.work / "probe").exists())

    def test_agent_summary_keeps_observations_separate(self):
        with patch("verification.physics.environment.screen_environment", return_value=self.env):
            result = robustness_probes(lambda: {}, self.plan, self.source, self.work,
                                       tolerance=False, compact=True)
        self.assertNotIn("trace", result["environment"]["holding"][0])
        report = dict(self.report, **result)
        report["categories"] = categories(report)
        summary = summarize(report, True)
        self.assertEqual(summary["automatic_checks"], "incomplete")
        self.assertNotIn("trace", json.dumps(summary))
        self.assertEqual(summary["categories"]["geometry_validity"]["check_source"], "current_build")
        self.assertEqual(report["checks"], self.report["checks"])
