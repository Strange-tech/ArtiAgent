"""Physical C2. Exercise the native broad phase and the real isolated worker."""

from itertools import combinations
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
import trimesh

from verification.physics import mujoco_python
from verification.physics.free import _edge_probes, describe
from verification.physics.mesh_contacts import ContactScene, Surface, pair


PHYSICS = Path(__file__).resolve().parents[1] / "verification" / "physics"
WORKER = mujoco_python(available_only=True)


class WorkerSelection(unittest.TestCase):
    def test_conda_worker_paths_and_priority(self):
        for platform, relative in [("win32", "python.exe"), ("linux", "bin/python")]:
            with self.subTest(platform=platform), tempfile.TemporaryDirectory() as tmp:
                worker = Path(tmp) / "mujoco" / relative
                worker.parent.mkdir(parents=True)
                with (
                    patch.object(sys, "platform", platform),
                    patch.object(sys, "prefix", str(Path(tmp) / "artiagent")),
                    patch.dict(os.environ, ARTIAGENT_MUJOCO_PYTHON=""),
                    patch("importlib.util.find_spec", return_value=None),
                ):
                    self.assertIsNone(mujoco_python(available_only=True))
                    self.assertEqual(mujoco_python(), sys.executable)
                    worker.touch()
                    self.assertEqual(mujoco_python(available_only=True), str(worker))
                    self.assertEqual(mujoco_python(), str(worker))
                    os.environ["ARTIAGENT_MUJOCO_PYTHON"] = "explicit-worker"
                    self.assertEqual(mujoco_python(), "explicit-worker")


@unittest.skipUnless(shutil.which("c++"), "Optional C++17 contact kernel unavailable")
class SceneContactTests(unittest.TestCase):
    def test_long_crossing_lips_are_seen_between_vertices(self):
        # Both bars have all eight corners outside the other solid, while
        # the exposed edges cross in a small patch between the corners.
        a = trimesh.creation.box([20, 1, 1])
        b = trimesh.creation.box([1, 20, 1])
        left = Surface(a.vertices, a.faces, a.vertices)
        right = Surface(b.vertices, b.faces, b.vertices)
        pose = (np.eye(3), np.zeros(3), right, np.eye(3), [0, 0, .96])
        self.assertFalse(len(pair(left, *pose)))
        for pitch in (.2, .1):
            points = _edge_probes(a, pitch)
            # Only the 12 physical edges, no coplanar triangle diagonals.
            self.assertEqual(len(points), 4 * (20 / pitch - 1) + 8 * (1 / pitch - 1))
            ridge = Surface(a.vertices, a.faces, np.vstack([a.vertices, points]))
            contacts = pair(ridge, *pose)
            self.assertAlmostEqual(contacts[0, 0], -.04)
            np.testing.assert_allclose(contacts[0, 4:], [0, 0, 1], atol=1e-10)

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
    def invoke(self, heights=(5.2, 5.2), **settings):
        with tempfile.TemporaryDirectory() as home:
            path = Path(home)
            meshes = {"base": trimesh.creation.box([70, 30, 4])}
            blocks = [("driver", -6, heights[0]), ("other", 6, heights[1])]
            for name, y, z in blocks:
                meshes[name] = trimesh.creation.box([6]*3).apply_translation([0, y, z])
            plan = dict(parts={name: name for name in meshes},
                        assembly=[dict(part="base", print_with=["driver", "other"])])
            source = dict(links={name: {} for name in meshes}, joints=[
                dict(name=name, parent="base", child=name, axis=[1, 0, 0],
                     type="prismatic", origin_mm=[0, y, z], limits=[0, 2])
                for name, y, z in blocks])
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

    def test_fast_fall_refines_from_rest_without_relaxing_the_small_gap(self):
        from verification.external import drive_readout

        # The gap under the driver sets the guard. The independent falling
        # block first hits the base at much higher speed than the driver.
        result = self.invoke(heights=(5.052, 9.985))
        row, = result["trials"]
        integration = row["integration"]
        attempts = integration["attempts"]
        self.assertGreater(len(attempts), 2, attempts)
        self.assertEqual(integration["nominal_dt_s"], .0004)
        for i, a in enumerate(attempts):
            self.assertEqual(a["dt_s"], .0004 / 2**i)
            self.assertEqual(a["contact_time_s"], 2.5 * a["dt_s"])
            self.assertAlmostEqual(a["numerical_guard_mm"], .026)
            if not a["drive_started"]:
                self.assertEqual(a["phase"], "settling")
                self.assertEqual(a["termination"]["kind"], "penetration")
                self.assertEqual(a["peak_contact"]["parts"], ["base", "other"])
                self.assertGreater(a["peak_penetration_mm"], a["numerical_guard_mm"])
        self.assertTrue(row["drive_started"], attempts)
        self.assertEqual(row["settled_time_s"], row["drive_start_s"])
        self.assertAlmostEqual(row["drive_start_s"], .24)
        self.assertLessEqual(row["settling_peak_penetration_mm"], row["numerical_guard_mm"])
        self.assertLess(row["settling_peak_contact"]["t"], row["drive_start_s"])
        self.assertEqual(row["trace"][0]["poses"]["other"][:3], [0., 0., 0.])
        summary, = drive_readout(result)["integration"]
        self.assertEqual(summary["dt_s"], attempts[-1]["dt_s"])
        self.assertEqual(summary["attempted_dt_s"], [a["dt_s"] for a in attempts])

    def test_unresolved_impact_stops_at_resolution_floor(self):
        row, = self.invoke(heights=(5.0001, 9.985))["trials"]
        self.assertEqual(row["outcome"], "inconclusive")
        self.assertFalse(row["drive_started"])
        self.assertEqual(row["termination"]["kind"], "penetration")
        self.assertEqual([a["dt_s"] for a in row["integration"]["attempts"]],
                         [.0002, .0001, .00005, .000025])
        self.assertAlmostEqual(row["numerical_guard_mm"], .00005)

    def test_driven_band_violation_is_preserved_without_retry(self):
        result = self.invoke(drive_limits={"driver": {"max_effort": 2., "speed": 10000.}})
        row, = result["trials"]
        attempt, = row["integration"]["attempts"]
        self.assertEqual(attempt["phase"], "drive")
        self.assertTrue(attempt["drive_started"])
        self.assertEqual(attempt["termination"]["kind"], "displacement")
        self.assertEqual(row["outcome"], "inconclusive")
        self.assertEqual(row["termination"], attempt["termination"])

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
