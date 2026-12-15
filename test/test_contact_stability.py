"""Physical C2. Exercise the native broad phase and the real isolated worker."""

import importlib.util
from itertools import combinations
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

import numpy as np
import trimesh

from verification.physics.free import describe
from verification.physics.mesh_contacts import ContactScene, Surface, pair


PHYSICS = Path(__file__).resolve().parents[1] / "verification" / "physics"
WORKER = os.getenv("ARTIAGENT_MUJOCO_PYTHON")
if not WORKER:
    sibling = Path(sys.executable).resolve().parents[2] / "mujoco/bin/python"
    if sibling.is_file():
        WORKER = str(sibling)
    elif importlib.util.find_spec("mujoco"):
        WORKER = sys.executable


@unittest.skipUnless(shutil.which("c++"), "Optional C++17 contact kernel unavailable")
class SceneContactTests(unittest.TestCase):
    def test_same_contacts_as_all_pairs_through_rotation_separation_and_reentry(self):
        box = trimesh.creation.box([5, 5, 3])
        samples = np.vstack([box.vertices, box.triangles_center])
        surfaces = {n: Surface(box.vertices, box.faces, samples) for n in "abcdef"}
        scene = ContactScene(surfaces)
        scene.capacity = 12  # exercise buffer growth without dropping contacts
        for gap in (0.2, 0.0, -0.05, 80.0, -0.15):
            poses = {
                n: (trimesh.transformations.rotation_matrix(i*.15, [0, 0, 1])[:3, :3],
                    np.array([.1*i, .1, (i % 2)*(3 + gap)]))
                for i, n in enumerate(surfaces)
            }
            batched = {(a, b): rows for a, b, rows in scene.contacts(poses)}
            for a, b in combinations(surfaces, 2):
                rows = pair(surfaces[a], *poses[a], surfaces[b], *poses[b])
                self.assertEqual(bool(len(rows)), (a, b) in batched)
                if len(rows):
                    np.testing.assert_allclose(rows, batched[a, b], atol=1e-10)

    def test_invalid_transform_rejected_before_native_call(self):
        box = trimesh.creation.box()
        surf = Surface(box.vertices, box.faces, box.vertices)
        scene = ContactScene({"a": surf})
        with self.assertRaises(ValueError):
            list(scene.contacts({"a": (np.eye(3), np.array([0, np.nan, 0]))}))


@unittest.skipUnless(WORKER and shutil.which("c++"), "MuJoCo/C++ worker unavailable")
class DrivenContactTests(unittest.TestCase):
    def invoke(self, **settings):
        with tempfile.TemporaryDirectory() as home:
            path = Path(home)
            meshes = {"base": trimesh.creation.box([70, 30, 4])}
            for name, y in [("driver", -6), ("other", 6)]:
                meshes[name] = trimesh.creation.box([6]*3).apply_translation([0, y, 5.2])
            plan = dict(parts={name: name for name in meshes},
                        assembly=[dict(part="base", print_with=["driver", "other"])])
            source = dict(links={name: {} for name in meshes}, joints=[
                dict(name=name, parent="base", child=name, axis=[1, 0, 0],
                     type="prismatic", origin_mm=[0, y, 5.2], limits=[0, 2])
                for name, y in [("driver", -6), ("other", 6)]])
            spec, arrays = describe(meshes, plan, source)
            spec.update(drive_targets=["driver"], cycles=1, bidirectional=True)
            spec.update(settings)
            (path/"inputs.json").write_text(json.dumps(spec))
            np.savez(path/"mesh_samples.npz", **arrays)
            sub = subprocess.run([WORKER, "-I", str(PHYSICS/"free_trial.py"), str(path)],
                                 capture_output=True, text=True, timeout=60)
            self.assertEqual(sub.returncode, 0, sub.stderr)
            return json.loads((path/"trials.json").read_text())

    def test_single_actuator_keeps_passive_coordinate_free_and_observed(self):
        data = self.invoke(drive_limits={"driver": {"max_effort": .01, "speed": 50}})
        self.assertEqual(data["free_dofs"], 12)
        self.assertEqual(set(data["summary"]), {"driver"})
        t, = data["trials"]
        self.assertTrue(t["drive_started"])
        self.assertGreater(t["driven_contact_steps"], 0)
        self.assertLessEqual(t["peak_load"], .01)
        self.assertEqual(t["speed_request"], 50)
        self.assertEqual(t["phase"], "drive")
        self.assertAlmostEqual(t["gravity_ramp_s"], .12)
        self.assertAlmostEqual(t["settled_time_s"], t["drive_start_s"])
        self.assertEqual(t["passive_joints"]["other"]["status"], "sampled")
        self.assertLess(t["trace"][t["settled_frame"]]["poses"]["other"][2], -.1)

    def test_preload_timeout_keeps_evidence_and_is_not_a_travel_failure(self):
        data = self.invoke(trial_timeout_s=1e-9)
        row, = data["trials"]
        self.assertFalse(row["drive_started"])
        self.assertEqual(row["termination"]["kind"], "timeout")
        self.assertEqual(row["termination"]["phase"], "settling")
        self.assertEqual(row["driven_contact_steps"], 0)
        self.assertEqual(row["outcome"], "inconclusive")
        self.assertEqual(row["trace"][-1]["t"], row["termination"]["t_s"])
        self.assertEqual(len(row["integration"]["attempts"]), 1)

    def test_guard_checks_actual_motion_of_long_pin_and_preserves_limit(self):
        # The MuJoCo module lives in the isolated worker environment.
        code = """
from types import SimpleNamespace
import sys
sys.path.insert(0, sys.argv[1])
import numpy as np
from scipy.spatial.transform import Rotation
from free_trial import displacement_guard
p = np.array([[50., 2., 0.], [-50., -2., 0.]])
surf = {"pin": SimpleNamespace(vertices=p)}
prev = {"pin": (np.eye(3), np.zeros(3))}
for axis, expected in [([.02, 0, 0], False), ([0, .02, 0], True)]:
    current = {"pin": (Rotation.from_rotvec(axis).as_matrix(), np.zeros(3))}
    hit = displacement_guard(current, prev, {"pin": {"radius_mm": 51}}, surf)
    assert bool(hit) == expected
    if hit:
        assert hit["part"] == "pin" and hit["displacement_mm"] > hit["limit_mm"] == .55
"""
        sub = subprocess.run([WORKER, "-I", "-c", code, str(PHYSICS)],
                             capture_output=True, text=True, timeout=30)
        self.assertEqual(sub.returncode, 0, sub.stderr)


if __name__ == "__main__":
    unittest.main()
