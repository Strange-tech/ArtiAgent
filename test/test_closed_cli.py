"""Exercise real archived sweep and trace decoding with an analytic worker stub."""

from contextlib import redirect_stdout
import hashlib
import io
import json
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch

import trimesh

from generation.cli import main
from verification.external import evaluate


class ClosedLoopCLI(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        self.build = root / "build"
        self.build.mkdir()
        self.out = root / "evaluation"
        self.sidecar = root / "selection.json"
        parts = dict(base="base", driver="driver", follower="follower", aux="aux")
        positions = dict(driver=[0, 1.25, 0], follower=[1.25, 1.25, 0], aux=[0, -1.25, 0])
        trimesh.creation.box(extents=[12, 1, 1]).export(self.build / "base.stl")
        for n, p in positions.items():
            trimesh.creation.box().apply_translation(p).export(self.build / (n + ".stl"))
        source = dict(links={k: {} for k in parts}, joints=[
            dict(name=n, type="prismatic", parent="base", child=n, origin_mm=[0, 0, 0],
                 axis=[1, 0, 0], limits=[-2, 2]) for n in positions
        ])
        plan = dict(parts=parts, assembly=[dict(part="base", print_with=list(positions))],
                    interfaces=[dict(parts=["base", n], gap_mm=[.1, .4]) for n in positions])
        old = dict(renders=[dict(part=k) for k in parts], checks=[
            dict(stage="motion_range", joint="driver", status="fail", coverage="fail")
        ])
        self.group = dict(name="linked", topology="closed_loop", driver="driver",
                          outputs=["follower"], coupled_test=0)
        self.host = dict(tests=[dict(op="coupled", args=dict(waypoints=[
            dict(driver=q, follower=q) for q in (-2, 0, 2)
        ]))], independent_c2=dict(overrides={"aux": dict(range=dict(mode="coverage_only"))}))
        for name, data in (("plan", plan), ("source", source), ("report", old), ("constraints", self.host)):
            (self.build / (name + ".json")).write_text(json.dumps(data))
        self.sidecar.write_text(json.dumps(dict(mechanisms=[self.group])))

    def call(self, *args):
        stream = io.StringIO()
        with redirect_stdout(stream):
            code = main(["c2-evaluate", str(self.build), "--output", str(self.out), *args])
        return code, json.loads(stream.getvalue())

    @staticmethod
    def worker(command, **kwargs):
        path = Path(command[-1])
        trials = []
        for joint in ("driver", "aux"):
            for sign in (-1, 1):
                trace = []
                for i, q in enumerate([0, 2 * sign, -2 * sign, 0]):
                    moving = {"driver", "follower"} if joint == "driver" else {"aux"}
                    poses = {n: [q if n in moving else 0, 0, 0, 1, 0, 0, 0]
                             for n in ("base", "driver", "follower", "aux")}
                    trace.append(dict(q=q, t=i * .01, poses=poses))
                trials.append(dict(joint=joint, outcome="traversed", driven_contact_steps=3,
                                   peak_load=.1, direction="positive" if sign > 0 else "negative",
                                   unit="mm", cycles_completed=1, trace=trace))
        (path / "trials.json").write_text(json.dumps(dict(
            status="simulated", trials=trials, bidirectional=True,
            summary={"driver": "traversed", "aux": "traversed"},
        )))
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    def test_declared_replay_drives_only_input_and_unrelated_joint(self):
        before = {p.name: p.read_bytes() for p in self.build.iterdir()}
        with patch("verification.physics.free.subprocess.run", side_effect=self.worker):
            code, result = self.call("--mechanisms", str(self.sidecar), "--dynamics",
                                     "--bidirectional", "--cycles", "1")
        self.assertEqual(code, 0, result)
        self.assertEqual(result["mechanism_status"], "pass")
        self.assertFalse(result["print_ready"])
        self.assertNotIn("trace", json.dumps(result))
        self.assertEqual(result["mechanism_file_sha256"], hashlib.sha256(self.sidecar.read_bytes()).hexdigest())
        self.assertIn("constraints.json", result["input_sha256"])
        spec = json.loads((self.out / "dynamics/inputs.json").read_text())
        self.assertEqual(spec["drive_targets"], ["driver", "aux"])
        self.assertEqual(len(spec["targets"]), 3)
        tracked = result["dynamics"]["mechanism_tracking"]["linked"]
        self.assertEqual([t["crossed"] for t in tracked["trials"]], [3, 3])
        self.assertEqual(tracked["trials"][0]["joints"]["follower"]["driven_range"], [-2, 2])
        self.assertEqual(before, {p.name: p.read_bytes() for p in self.build.iterdir()})
        self.assertTrue((self.out / "dynamics/tracking.json").exists())

    def test_geometry_alone_does_not_replace_tracking(self):
        code, result = self.call("--mechanisms", str(self.sidecar))
        self.assertEqual(code, 2, result)
        self.assertEqual(result["mechanism_status"], "unknown")
        self.assertEqual(result["prescribed_motion"]["status"], "pass")
        motion = result["categories"]["motion_range_fidelity"]
        self.assertEqual(motion["check_source"], "fresh_meshes")
        self.assertEqual(motion["checks"]["coupled"], {"pass": 1})
        self.assertEqual(motion["checks"]["mechanism_tracking"], {"unknown": 1})
        rows = {r["joint"]: r for r in motion["by_joint"]}
        self.assertEqual(rows["driver"]["coverage"], "pass")
        self.assertEqual(rows["follower"]["role"], "follower")
        self.assertEqual(rows["follower"]["containment"], "unknown")
        self.assertNotIn("role", rows["aux"])

    def test_archived_group_still_requires_measured_follower(self):
        (self.build / "constraints.json").write_text(json.dumps(dict(self.host, mechanisms=[self.group])))
        with patch("verification.physics.free.screen", return_value=dict(
                status="simulated", trials=[dict(joint="driver", outcome="traversed")])) as screen:
            code, result = self.call("--dynamics")
        self.assertEqual(screen.call_args.kwargs["mechanisms"][0]["followers"], ["follower"])
        self.assertEqual(result["mechanism_status"], "unknown")
        self.assertEqual(code, 2)

    def test_reject_override_or_test_injection(self):
        (self.build / "constraints.json").write_text(json.dumps(dict(self.host, mechanisms=[self.group])))
        for patchfile in [dict(mechanisms=[dict(self.group, driver="follower", outputs=["driver"])]),
                          dict(mechanisms=[self.group], tests=[]), dict(mechanisms=[])]:
            self.sidecar.write_text(json.dumps(patchfile))
            with self.assertRaises(ValueError):
                evaluate(self.build, self.out, mechanism_file=self.sidecar)
            self.assertFalse(self.out.exists())

    def test_missing_part_hides_stale_archive_results(self):
        (self.build / "driver.stl").unlink()
        code, result = self.call("--mechanisms", str(self.sidecar), "--dynamics")
        self.assertEqual(code, 2, result)
        self.assertEqual(result["mechanism_status"], "unknown")
        self.assertEqual(result["categories"]["motion_range_fidelity"]["by_joint"], [])

    def test_one_way_drive_remains_partial(self):
        sim = dict(status="simulated", drive_targets=["driver", "aux"],
                   summary={"driver": "traversed", "aux": "traversed"}, bidirectional=False,
                   mechanism_tracking={"linked": dict(status="pass", driver="driver")})
        with patch("verification.physics.free.screen", return_value=sim):
            code, result = self.call("--mechanisms", str(self.sidecar), "--dynamics")
        self.assertEqual(code, 2, result)
        self.assertEqual(result["mechanism_status"], "unknown")
