"""A linked branch has one geometric sweep and still needs transmission evidence."""

import json
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np
import trimesh

from synthesis.mechanisms import resolve_mechanisms
from verification.explore import _sweep_bounds, pose
from verification.geometry import check_geometry
from verification.mechanism import interface_evidence, operating_paths
from verification.motion_coverage import check_motion
from verification.motion_range import evaluate_ranges, policies
from verification.preflight import screen
from verification.solids import SurfaceDistances, solid


def cube(x, y=0):
    return trimesh.creation.box().apply_translation([x, y, 0])


def slider(name, child):
    return dict(name=name, type="prismatic", parent="base", child=child,
                limits=[0, 4], axis=[1, 0, 0], origin_mm=[0, 0, 0])


class LinkedMotion(unittest.TestCase):
    def setUp(self):
        # Two unit slides start 0.25 mm apart. The trailing slide can only
        # run its 4 mm forward stroke if the leading slide advances.
        self.meshes = dict(base=cube(-1.25), car=cube(0), deck=cube(1.25))
        links = {name: dict(visuals=[dict(module=name, bounds_mm=m.bounds.tolist())])
                 for name, m in self.meshes.items()}
        self.source = dict(links=links, joints=[slider("feed", "car"), slider("lift", "deck")])
        self.owners = {n: n for n in self.meshes}
        self.host = dict(
            gap_mm=[0.1, 0.6],
            tests=[dict(op="coupled", args=dict(waypoints=[{}, dict(feed=4, lift=4)]))],
            mechanisms=[dict(name="pair", topology="closed_loop", driver="feed",
                             outputs=["lift"], virtual_outputs=["lift"], coupled_test=0)],
        )
        self.groups = resolve_mechanisms(self.source, self.host)

    def motions(self, *, linked=True):
        self.bodies = {n: solid(m) for n, m in self.meshes.items()}
        self.distances = SurfaceDistances()
        return check_motion(self.meshes, self.owners, self.source, self.bodies, self.distances,
                            mechanisms=self.groups if linked else ())

    def test_declared_path_replaces_an_isolated_conflict_without_claiming_stops(self):
        old = {row["joint"]: row for row in self.motions(linked=False)}
        self.assertEqual(old["feed"]["status"], "fail")
        self.assertCountEqual(old["feed"]["findings"][0]["parts"], ["car", "deck"])
        results = self.motions()
        sweep, = [row for row in results if row["stage"] == "coupled"]
        self.assertEqual((sweep["status"], sweep["segments"]), ("pass", 1))
        rows = evaluate_ranges(self.meshes, self.owners, self.source, self.bodies,
                               self.distances, results, policies(self.source),
                               geometry="pass", full=True)
        self.assertEqual({r["joint"]: r["role"] for r in rows}, {"feed": "driver", "lift": "follower"})
        for row in rows:
            self.assertEqual(row["coverage"], "pass")
            self.assertEqual(row["containment"], "unknown")
            self.assertIsNone(row["escape"])

    def test_linked_sweep_detects_blockage_between_clear_endpoints(self):
        # x=2.75 clears both slides at rest and after the entire 4 mm stroke.
        self.meshes["stop"] = cube(2.75)
        self.owners["stop"] = "base"
        results = self.motions()
        sweep, = [row for row in results if row["stage"] == "coupled"]
        self.assertEqual(sweep["status"], "fail")
        self.assertTrue(all(row["status"] == "fail" for row in results))
        self.assertTrue(sweep["findings"])
        for hit in sweep["findings"]:
            self.assertIn("stop", hit["parts"])
            self.assertEqual(hit["state"], "blocked")
            self.assertLess(0, hit["fraction"])
            self.assertLess(hit["fraction"], 1)
            q = hit["coordinates"]
            self.assertAlmostEqual(q["feed"], 4 * hit["fraction"])
            self.assertAlmostEqual(q["lift"], q["feed"])

    def test_unrelated_axis_still_runs_independently(self):
        self.source["links"]["handle"] = {}
        self.source["joints"].append(slider("open", "handle"))
        self.meshes.update(handle=cube(0, 7), stop=cube(2, 7))
        self.owners.update(handle="handle", stop="base")
        rows = {r["joint"]: r for r in self.motions() if r["stage"] == "motion"}
        self.assertEqual(rows["feed"]["status"], "pass")
        self.assertEqual(rows["lift"]["status"], "pass")
        self.assertEqual(rows["open"]["status"], "fail")
        self.assertNotIn("mechanism", rows["open"])
        self.assertEqual(rows["open"]["findings"][0]["parts"], ["handle", "stop"])

    def test_blocked_path_serializes_with_an_unrelated_multiaxis_joint(self):
        self.source["links"]["handle"] = {}
        self.source["joints"].append(dict(
            name="gimbal", type="universal", parent="base", child="handle",
            axes=[[1, 0, 0], [0, 1, 0]], origin_mm=[0, 7, 0],
            limits=[[-1, 1], [-1, 1]], coordinate_units=["rad", "rad"],
        ))
        self.meshes.update(stop=cube(2.75), handle=cube(0, 7))
        self.owners.update(stop="base", handle="handle")
        result, = operating_paths(self.meshes, dict(parts=self.owners), self.source, self.groups)
        stored = json.loads(json.dumps(result, allow_nan=False))
        self.assertEqual(stored["status"], "fail")
        hit = stored["findings"][0]
        self.assertAlmostEqual(hit["coordinates"]["feed"], hit["fraction"] * 4)
        self.assertEqual(hit["coordinates"]["gimbal"], [0, 0])

    def test_remote_output_requires_passing_interface_chain(self):
        plan = dict(parts=self.owners, interfaces=[
            dict(parts=["base", "car"], gap_mm=self.host["gap_mm"]),
            dict(parts=["car", "deck"], gap_mm=self.host["gap_mm"]),
        ])
        for offset, expected in [(0, "pass"), (0.5, "unknown")]:
            with self.subTest(offset=offset):
                self.meshes["deck"] = cube(1.25 + offset)
                bodies = {n: solid(m) for n, m in self.meshes.items()}
                checks = check_geometry(bodies, SurfaceDistances(), plan)
                linkage, = interface_evidence(checks, plan, self.source, self.groups, self.meshes)
                self.assertEqual(linkage["joint"], "lift")
                self.assertEqual(linkage["status"], expected)
                if expected == "pass":
                    self.assertEqual(linkage["part_path"], ["base", "car", "deck"])

    def test_shared_owner_cannot_bridge_disconnected_parts(self):
        # Each endpoint fits a different part of the same owner. There is
        # no physical interface between those two intermediate parts.
        self.meshes.update(second=cube(3.75), deck=cube(5))
        self.owners["second"] = "car"
        plan = dict(parts=self.owners, interfaces=[
            dict(parts=["base", "car"], gap_mm=self.host["gap_mm"]),
            dict(parts=["second", "deck"], gap_mm=self.host["gap_mm"]),
        ])
        bodies = {n: solid(m) for n, m in self.meshes.items()}
        checks = check_geometry(bodies, SurfaceDistances(), plan)
        self.assertEqual([row["status"] for row in checks], ["pass"] * 3)
        linkage, = interface_evidence(checks, plan, self.source, self.groups, self.meshes)
        self.assertEqual(linkage["status"], "unknown")
        self.assertFalse(linkage["part_path"])

    def test_preflight_samples_joint_poses_and_preserves_rest_check(self):
        with tempfile.TemporaryDirectory() as directory:
            work = Path(directory)
            (work / "inputs").mkdir()
            (work / "edit_region.json").write_text(json.dumps(dict(boxes_mm=[])))
            (work / "source.json").write_text(json.dumps(self.source))
            for name, mesh in self.meshes.items():
                mesh.export(work / "inputs" / (name + ".stl"))
            old = screen(work)
            self.assertIn("feed", {hit["joint"] for hit in old["protected_conflicts"]})
            (work / "constraints.json").write_text(json.dumps(self.host))
            checked = screen(work)
            self.assertEqual(checked["status"], "pass")
            self.assertEqual(checked["coupled_samples"], {"pair": 2})
            cube(0.75).export(work / "inputs" / "deck.stl")
            overlap = screen(work)
            self.assertEqual(overlap["status"], "fail")
            self.assertTrue(any(hit["joint"] is None for hit in overlap["protected_conflicts"]))


class SweepBounds(unittest.TestCase):
    def test_spindle_speed_only_depends_on_perpendicular_radius(self):
        shaft = trimesh.creation.box(extents=[1000, 2, 2])
        path = [dict(name="turn", type="revolute", origin_mm=[0, 0, 0], axis=[1, 0, 0])]
        speed, _, _ = _sweep_bounds(path, shaft, {}, {"turn": math.tau})
        self.assertAlmostEqual(speed, math.sqrt(2) * math.tau)

    def test_rotating_parent_and_translating_child_share_a_conservative_envelope(self):
        path = [dict(name="turn", type="revolute", origin_mm=[3, 0, 1], axis=[1, 3, 0]),
                slider("feed", "car"),
                dict(name="wrist", type="revolute", origin_mm=[1, 0, 0], axis=[1, 0, 2])]
        mesh = cube(7, 3)
        a = dict(turn=-1, feed=0, wrist=2)
        b = dict(turn=1, feed=4, wrist=-1)
        speed, lower, upper = _sweep_bounds(path, mesh, a, b)
        frames = []
        for t in np.linspace(0, 1, 101):
            q = {n: (1-t) * a[n] + t * b[n] for n in a}
            frames.append(trimesh.transform_points(mesh.vertices, pose(path, q)))
        self.assertTrue((np.asarray(frames) >= lower - 1e-10).all())
        self.assertTrue((np.asarray(frames) <= upper + 1e-10).all())
        self.assertLessEqual(np.linalg.norm(np.diff(frames, axis=0), axis=-1).max() * 100,
                             speed + 1e-10)
