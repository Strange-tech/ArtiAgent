import io
import json
import math
import tarfile
import tempfile
import unittest
from pathlib import Path

import numpy as np
import trimesh

from generation.session import call, init, work
from synthesis.source import prepare
from verification.analysis import required
from verification.finite_motion.dataset import link_meshes, unpack
from verification.finite_motion.paths import Scene, edge, recheck, transform
from verification.finite_motion.pose_error import contains_travel, pose_error
from verification.finite_motion.search import search

Z = [0.0, 0.0, 1.0]
O = [0.0, 0.0, 0.0]
P = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
J = dict(
    name="pivot",
    type="revolute",
    axis=Z,
    origin_mm=O,
    parent="base",
    child="arm",
    limits=[-0.25, 0.25],
)
SOURCE = dict(joints=[J])
PLAN = dict(parts={"base": "base", "arm": "arm"})


def box(size, center):
    return trimesh.creation.box(size).apply_translation(center)


def pose(rot=O, shift=O):
    return transform(np.eye(4), np.zeros(3), edge(rot, shift))


class Metric(unittest.TestCase):
    def test_wrap_stop_axis_and_tilt(self):
        t = pose([0, 0, -3.0])
        self.assertLess(pose_error(P, O, Z, t, [3.0, 3.4])["upper_mm"], 2e-6)
        self.assertTrue(contains_travel([-3.0, -2.9], [3.0, 3.5]))
        self.assertFalse(contains_travel([-0.3, 0.3], [-0.2, 0.2]))
        self.assertAlmostEqual(
            pose_error(P, O, Z, pose([0, 0, 0.6]), [-0.4, 0.4])["upper_mm"],
            2 * math.sin(0.1),
            places=5,
        )
        self.assertAlmostEqual(
            pose_error(P, O, Z, pose(shift=[0, 0, 2]))["lower_mm"], 2, places=5
        )
        self.assertGreater(pose_error(P, O, Z, pose([0.2, 0, 0]))["lower_mm"], 0.19)
        self.assertAlmostEqual(
            pose_error(P, O, Z, pose(), [1.0, 1.0])["upper_mm"],
            2 * math.sin(0.5),
            places=5,
        )
        with self.assertRaises(ValueError):
            pose_error([O, Z, [0, 0, 2]], O, Z, pose())

    def test_one_angle_for_all_points(self):
        # Half turn about X preserves each radius and height in this plane.
        # The X landmark wants angle 0 and Y wants pi.
        r = pose_error([O, P[0], P[1]], O, Z, pose([math.pi, 0, 0]))
        self.assertAlmostEqual(r["lower_mm"], math.sqrt(2), places=5)

    def test_random_dense_reference(self):
        from scipy.spatial.transform import Rotation

        rng = np.random.default_rng(3)
        for _ in range(24):
            pts = rng.normal(size=(8, 3))
            axis = rng.normal(size=3)
            axis /= np.linalg.norm(axis)
            t = pose(rng.normal(size=3), rng.normal(size=3))
            a, b = sorted(rng.uniform(-7, 7, size=2))
            r = pose_error(pts, O, axis, t, [a, b])
            rot = Rotation.from_rotvec(
                np.linspace(a, b, 4001)[:, None] * axis
            ).as_matrix()
            y = pts @ t[:3, :3].T + t[:3, 3]
            grid = (
                np.linalg.norm(pts @ rot.transpose(0, 2, 1) - y, axis=2)
                .max(axis=1)
                .min()
            )
            self.assertLessEqual(r["lower_mm"], grid + 1e-8)
            self.assertLessEqual(
                grid,
                r["upper_mm"]
                + np.linalg.norm(pts, axis=1).max() * (b - a) / 8000
                + 1e-8,
            )


class Paths(unittest.TestCase):
    def test_search_measurement_without_a_limit(self):
        from verification.finite_motion.search import replay_path

        meshes = dict(base=box([2, 2, 2], O), arm=box([1, 1, 1], [5, 0, 0]))
        result = search(meshes, PLAN, SOURCE, "pivot", attempts=40)
        self.assertEqual(result["status"], "measured")
        self.assertIsNone(result["first_failure"])
        self.assertGreater(result["lower_bound_mm"], 1.0)
        replay = replay_path(meshes, PLAN, SOURCE, "pivot", result["witness"]["path"],
                             result["contract"]["landmarks_mm"])
        self.assertEqual(replay["status"], "clear")
        self.assertIsNone(replay["endpoint_exceeds"])
        self.assertAlmostEqual(replay["error"]["lower_mm"], result["lower_bound_mm"])

    def test_touch_slide_and_between_endpoint_obstacle(self):
        m = dict(base=box([2, 2, 2], O), arm=box([1, 1, 1], [1.5, 0, 0]))
        slide = [edge(O, [0, 3, 0])]
        self.assertEqual(recheck(m, ["arm"], O, slide)["status"], "clear")
        self.assertEqual(
            recheck(m, ["arm"], O, [edge(O, [-4, 0, 0])])["status"], "blocked"
        )
        self.assertNotEqual(
            Scene(m, ["arm"], O, 200).check(np.eye(4), edge(O, [-4, 0, 0]))["status"],
            "clear",
        )

    def test_no_proof_from_budget_or_containment(self):
        m = dict(base=box([4, 4, 4], O), arm=box([1, 1, 1], O))
        r = search(m, PLAN, SOURCE, "pivot", 1.0)
        self.assertEqual(r["reason"], "invalid_rest")
        m["arm"].apply_translation([5, 0, 0])
        r = search(m, PLAN, SOURCE, "pivot", 100.0, budget=1)
        self.assertEqual(r["status"], "unknown")
        self.assertIsNone(r["global_upper_mm"])
        self.assertEqual(r["distance_queries"], 1)
        tests = dict(
            tests=[
                dict(
                    op="search",
                    args=dict(joint="pivot", tolerance_mm=1.0, allowed_rad=[0, 0]),
                )
            ]
        )
        self.assertEqual(required(m, PLAN, SOURCE, tests)[0]["status"], "unknown")

    def test_lift_then_turn(self):
        # The tip sits between two raised lips. Lifting along Y frees it
        # to tilt around Y, away from the intended X axis.
        # A close guide at the pivot and end walls limit simple translations.
        walls = (
            [box([1, 0.1, 4], [9, s * 0.62, 0]) for s in (-1, 1)]
            + [box([1, 0.48, 0.12], [9, 0, s * 0.25]) for s in (-1, 1)]
            + [box([0.18, 1.3, 0.12], [0.1, 0, s * 0.34]) for s in (-1, 1)]
            + [box([0.18, 0.1, 0.5], [0.1, s * 0.62, 0]) for s in (-1, 1)]
            + [box([0.1, 1.4, 1], [-0.25, 0, 0]), box([0.1, 1.4, 4], [10.25, 0, 0])]
        )
        m = dict(
            base=trimesh.util.concatenate(walls), arm=box([10, 0.1, 0.1], [5, 0, 0])
        )
        src = dict(joints=[dict(J, axis=[1, 0, 0])])
        r = search(m, PLAN, src, "pivot", 1.0, attempts=140, budget=60000)
        self.assertEqual(r["status"], "fail", r.get("counts"))
        w = r["first_failure"]
        self.assertGreaterEqual(len(w["path"]), 2, w["path"])
        self.assertEqual(recheck(m, ["arm"], O, w["path"])["status"], "clear")
        from scipy.spatial.transform import Rotation

        t = np.asarray(w["pose"])
        direct = edge(Rotation.from_matrix(t[:3, :3]).as_rotvec(), t[:3, 3])
        self.assertNotEqual(
            Scene(m, ["arm"], O, 10000).check(np.eye(4), direct)["status"], "clear"
        )
        self.assertIsNotNone(r["witness"]["crossing"])


class ImportsAndHistory(unittest.TestCase):
    def test_reject_parent_path(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            with tarfile.open(d / "bad.tar.gz", "w:gz") as f:
                info = tarfile.TarInfo("../model.urdf")
                info.size = 1
                f.addfile(info, io.BytesIO(b"x"))
            with self.assertRaises(ValueError):
                unpack(d / "bad.tar.gz", d / "out")

    def test_virtual_snapshot_checks_and_budget(self):
        from unittest.mock import patch

        def author(asset, design, spec, backend):
            (asset / "prepared").mkdir(parents=True)
            (asset / "model.py").write_text(design)
            (asset / "model.urdf").write_text(design)
            return dict(
                intersections=[] if design == "clear" else [["a", "b"]],
                motion=[dict(status="pass")],
            )

        with (
            tempfile.TemporaryDirectory() as tmp,
            patch("modeling.blender.build", side_effect=author),
        ):
            root = Path(tmp) / "virtual"
            anchor = init(root, contract=dict(backend="bpy", author_limit=2))["anchor"]
            for design in ("clear", "intersects"):
                call(
                    root,
                    anchor,
                    "author",
                    dict(backend="bpy", design=design, spec={}),
                )
            rows = call(root, anchor, "history", {})["result"]["snapshots"]
            self.assertEqual([r["kinematic_clear"] for r in rows], [True, False])
            selection = dict(snapshot=rows[0]["snapshot"])
            call(root, anchor, "select", selection)
            self.assertEqual(work(root).name, rows[0]["candidate"])
            with self.assertRaisesRegex(ValueError, "budget"):
                call(
                    root,
                    anchor,
                    "author",
                    dict(backend="bpy", design="clear", spec={}),
                )
            (work(root) / "asset/model.urdf").write_text("changed")
            with self.assertRaisesRegex(ValueError, "changed"):
                call(root, anchor, "select", selection)

    def test_primitives_frozen_landmarks_and_restore(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            urdf = d / "model.urdf"
            urdf.write_text("""<robot name="fixture">
            <link name="base"><visual><geometry><box size=".01 .01 .01"/></geometry></visual></link>
            <link name="arm"><visual><geometry><cylinder radius=".002" length=".02"/></geometry></visual>
            <visual><origin xyz="0 0 .01"/><geometry><sphere radius=".003"/></geometry></visual></link>
            <joint name="pivot" type="continuous"><parent link="base"/><child link="arm"/>
            <origin xyz=".03 0 0"/><axis xyz="0 1 0"/></joint></robot>""")
            prepared = d / "prepared"
            src = prepare(urdf, prepared)
            self.assertEqual(link_meshes(prepared, src)[1], {})
            self.assertEqual(src["joints"][0]["axis"], Z)
            from examples.generation import fixture

            contract, design = fixture("contract"), fixture("design")
            design["design"] += "\n# 转轴 ⚙\n"
            contract["tests"] = [
                dict(op="search", args=dict(joint="pivot", tolerance_mm=1.0))
            ]
            root = d / "session"
            anchor = init(root, prepared, contract)["anchor"]
            frozen = json.loads((root / "seed/constraints.json").read_text())
            self.assertGreaterEqual(len(frozen["tests"][0]["args"]["landmarks_mm"]), 3)

            def act(op, **data):
                return call(root, anchor, op, data)["result"]

            act("submit", **design)
            old = work(root)
            self.assertEqual((old / "design.py").read_bytes(), design["design"].encode("utf-8"))
            act("revise", design=design["design"] + "\n ", plan=design["plan"])
            entries = act("history")["snapshots"]
            self.assertEqual(len(entries), 2)
            token = entries[0]["snapshot"]
            self.assertTrue(act("select", snapshot=token)["needs_verification"])
            self.assertNotEqual(work(root), old)
            self.assertEqual(act("design"), design)
            (root / "recipes" / (token + ".json")).write_text("{}")
            with self.assertRaises(ValueError):
                act("select", snapshot=token)


if __name__ == "__main__":
    unittest.main()
