"""Real C2 worker trials starting away from the original rest pose."""
import json
import math
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

import numpy as np
from scipy.spatial.transform import Rotation
import trimesh

from verification.physics.free import describe
from test_contact_stability import PHYSICS, WORKER


def local(name, axis, start, goals, timeout=4., angle=0.):
    zero = [0., 0., 0., 1., 0., 0., 0.]
    if axis == "turn":
        angle = start
    rot = Rotation.from_rotvec([0., 0., angle])
    pivot = np.array([3., 9., 5.2])
    poses = dict(base=zero, slider=zero.copy(), drop=zero.copy(),
                 wheel=(pivot - rot.apply(pivot)).tolist() + rot.as_quat()[[3, 0, 1, 2]].tolist())
    if axis == "move":
        poses["slider"][0] = start
    return dict(id=name, joint=axis, start=start, goals=goals, timeout_s=timeout,
                poses=poses, coordinates={"move": poses["slider"][0], "turn": angle})


@unittest.skipUnless(WORKER and shutil.which("c++"), "MuJoCo/C++ worker unavailable")
class LocalDriveTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        meshes = dict(base=trimesh.creation.box([70, 70, 4]))
        joints = []
        for name, axis, y, x, kind, vector, limits in [
            ("slider", "move", -11., 0., "prismatic", [1, 0, 0], [-6., 6.]),
            ("wheel", "turn", 9., 3., "revolute", [0, 0, 1], [-8*math.pi, 8*math.pi]),
            ("drop", "sink", 20., 0., "prismatic", [0, 0, 1], [-2., 2.]),
        ]:
            meshes[name] = trimesh.creation.box([6]*3).apply_translation([0., y, 5.2])
            joints.append(dict(name=axis, parent="base", child=name, axis=vector, type=kind,
                               origin_mm=[x, y, 5.2], limits=limits))
        plan = dict(parts={k:k for k in meshes}, assembly=[dict(part="base", print_with=list(meshes)[1:])])
        spec, arrays = describe(meshes, plan, dict(links={k:{} for k in meshes}, joints=joints))
        angle = 4*math.pi + .4
        spec.update(cycles=9, bidirectional=True, drive_targets=["move", "turn", "sink"],
                    drive_limits={"move": dict(max_effort=.01, speed=50.)},
                    local_trials=[
                        local("reverse", "move", 3., [1., 3.], angle=angle),
                        local("forward", "move", -3., [-1., -3.]),
                        local("winding", "turn", -angle, [-angle-.5, -angle], timeout=1e-9),
                        local("settling", "sink", 0., [-.1, 0.]),
                        local("contact", "sink", 0., [-1., 0.]),
                        dict(local("gravity", "move", 3., [1., 3.], angle=angle),
                             control_times_s=[.24, .2604, .3028, .5892]),
                        dict(local("passive", "sink", 0., []), control_times_s=[.24, .25]),
                        dict(local("cutoff", "move", 0., [], timeout=1e-9),
                             control_times_s=[.24, .29]),
                    ])
        with tempfile.TemporaryDirectory() as home:
            path = Path(home)
            (path/"inputs.json").write_text(json.dumps(spec))
            np.savez(path/"mesh_samples.npz", **arrays)
            sub = subprocess.run([WORKER, "-I", str(PHYSICS/"free_trial.py"), str(path)],
                                 capture_output=True, text=True, timeout=60)
            if sub.returncode:
                raise AssertionError(sub.stderr)
            cls.data = json.loads((path/"trials.json").read_text())
        cls.trials = {r["local_id"]: r for r in cls.data["trials"]}
        cls.initial = {r["id"]: r for r in spec["local_trials"]}

    def test_reverse_is_driven_and_never_becomes_a_complete_cycle(self):
        self.assertEqual(self.data["free_dofs"], 18)
        self.assertEqual(self.data["status"], "sampled")
        self.assertNotIn("summary", self.data)
        for name, direction in [("forward", "positive"), ("reverse", "negative")]:
            row = self.trials[name]
            self.assertEqual(row["outcome"], "sampled", row["reason"])
            self.assertEqual(row["direction"], direction)
            self.assertEqual(row["cycles_completed"], 0)
            self.assertEqual(row["cycle_ends"], [])
            self.assertEqual(len(row["legs"]), 2)
            self.assertAlmostEqual(row["trace"][0]["q"], self.initial[name]["start"])
            frame = row["settled_frame"]
            self.assertEqual(row["trace"][frame]["t"], row["drive_start_s"])
            for leg in row["legs"]:
                self.assertTrue(leg["directed_effort"])
                self.assertGreater(leg["driven_contact_steps"], 0)
                self.assertEqual(leg["start_frame"], frame)
                frame = leg["crossing_frame"]
                self.assertEqual(leg["first_crossing_s"], row["trace"][frame]["t"])
                self.assertEqual(leg["at"], row["trace"][frame]["q"])
            self.assertLess(row["trace"][row["settled_frame"]]["poses"]["slider"][2], -.1)

    def test_rotation_about_offset_pivot_and_absolute_turns(self):
        row, requested = self.trials["winding"], self.initial["winding"]
        self.assertEqual(row["outcome"], "inconclusive")
        self.assertEqual(row["termination"]["kind"], "timeout")
        self.assertFalse(row["drive_started"])
        self.assertAlmostEqual(row["trace"][0]["q"], math.degrees(requested["start"]))
        self.assertLess(row["trace"][0]["q"], -720.)
        self.assertEqual(row["direction"], "negative")
        for body, pose in requested["poses"].items():
            np.testing.assert_allclose(row["trace"][0]["poses"][body], pose, atol=1e-10)
        passive = self.trials["reverse"]["passive_joints"]["turn"]
        self.assertGreater(passive["settled_at"], 720.)

    def test_gravity_and_blockage_do_not_credit_a_goal_or_trigger_reversal(self):
        row = self.trials["settling"]
        self.assertEqual(row["termination"]["kind"], "unpowered_crossing")
        self.assertFalse(row["drive_started"])
        self.assertFalse(row["legs"][0]["reached"])
        self.assertEqual(len(row["legs"]), 1)
        row = self.trials["contact"]
        self.assertTrue(row["drive_started"])
        self.assertFalse(row["legs"][0]["reached"])
        self.assertNotEqual(row["outcome"], "sampled")
        self.assertEqual(len(row["legs"]), 1)

    def test_gravity_controls_match_the_grid_without_a_drive(self):
        for key in ("gravity", "passive", "cutoff"):
            control = self.trials[key]
            self.assertFalse(control["drive_started"])
            self.assertEqual(control["phase"], "control")
            self.assertIsNone(control["drive_start_s"])
            self.assertEqual(control["peak_load"], 0.)
            self.assertEqual(control["driven_contact_steps"], 0)
            self.assertEqual(control["cycles_completed"], 0)
            self.assertEqual(control["legs"], [])
            self.assertEqual(len(control["integration"]["attempts"]), 1)
            if key == "cutoff":
                self.assertEqual(control["outcome"], "inconclusive")
                self.assertEqual(control["termination"]["kind"], "timeout")
            else:
                self.assertEqual(control["outcome"], "control", control.get("reason"))
                times = [f["t"] for f in control["trace"]]
                for requested in self.initial[key]["control_times_s"]:
                    self.assertLess(min(abs(t-requested) for t in times), 1e-10)
                self.assertAlmostEqual(times[-1], self.initial[key]["control_times_s"][-1])
        gravity = self.trials["gravity"]
        run = self.trials["reverse"]
        self.assertEqual(gravity["trace"][:gravity["settled_frame"]+1],
                         run["trace"][:run["settled_frame"]+1])
        self.assertGreater(gravity["trace"][-1]["q"], 2.9)
        self.assertLess(self.trials["passive"]["trace"][-1]["q"], -.1)

    def test_fixture_cannot_move_and_solids_cannot_be_omitted(self):
        code = """
import sys
sys.path.insert(0, sys.argv[1])
from free_trial import _start_pose
centers = {'root': [1, 2, 3]}
for poses in ({}, {'root':[1,0,0,1,0,0,0]}, {'root':[0,0,0,0,1,0,0]}):
    try:
        _start_pose(None, None, centers, 'root', poses)
    except ValueError:
        continue
    raise AssertionError('invalid fixture accepted')
"""
        proc = subprocess.run([WORKER, "-I", "-c", code, str(PHYSICS)], timeout=30,
                              text=True, capture_output=True)
        self.assertEqual(proc.returncode, 0, proc.stderr)
