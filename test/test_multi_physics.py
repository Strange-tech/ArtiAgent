"""Analytic motion, controller protocol, load and trace checks."""
import importlib.util
import json
import math
import os
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree

import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

from synthesis.dof import MULTI, chart
from verification.dof import transform
from verification.physics.free import describe, screen
from verification.physics.gravity_load import gravity_loads
from verification.physics.holding import holding_trials
from verification.physics.multi_drive import Projection, paths
from verification.physics.multi_trace import audit_crossings


def joint(kind, frame=None):
    axes = np.eye(3) if frame is None else frame
    limits = [[-2., 1.] if x == "mm" else [-.2, .3] for x in MULTI[kind]]
    return dict(name="j", parent="base", child="tip",
                **chart(dict(type=kind, limits=limits), "fixed", None, axes, [1., 2., 0.]))


def pose(j, coordinates):
    T = transform(j, coordinates)
    q = Rotation.from_matrix(T[:3, :3]).as_quat()[[3, 0, 1, 2]]
    return dict(base=[0., 0., 0., 1., 0., 0., 0.], tip=[*T[:3, 3], *q])


def cube(x, y=2):
    return trimesh.creation.box([10., 10., 10.]).apply_translation([x, y, 0.])


class MultiPhysics(unittest.TestCase):
    def test_chart_roundtrip(self):
        frame = Rotation.from_rotvec([1., -.35, -.64]).as_matrix()
        for kind in MULTI:
            j = joint(kind, frame)
            p = Projection(j)
            values = np.array(j["limits"])[:, 1]
            R = transform(j, values)
            origin = np.array(j["origin_mm"])
            displacement = R[:3, 3] + R[:3, :3] @ origin - origin
            d, theta = p.observe(R[:3, :3], displacement)
            np.testing.assert_allclose(p.q, values, atol=1e-10)
            self.assertLess(d, 1e-10)
            self.assertLess(theta, 1e-7)

    def test_wrap_and_singularity(self):
        j = joint("cylindrical")
        p = Projection(j)
        for value in np.linspace(0., 7., 40):
            matrix = transform(j, [.1, value])
            p.observe(matrix[:3, :3], np.array([0., 0., .1]))
            self.assertAlmostEqual(value, p.q[1])
        j = joint("spherical")
        with self.assertRaisesRegex(ValueError, "Singular"):
            Projection(j).observe(transform(j, [0., math.pi/2, 0.])[:3, :3], np.zeros(3))

    def test_corners_endpoints_and_asymmetric(self):
        for kind in MULTI:
            j = joint(kind)
            j["limits"][0][1] = 0.
            trials = list(paths(j, 10, True))
            self.assertEqual(len(trials), 2)
            for _, goals in trials:
                for cycle in np.split(goals, 10):
                    self.assertTrue(any(np.count_nonzero(g) == len(j["axes"]) for g in cycle))
                    self.assertFalse(cycle[-1].any())
                    for i, ends in enumerate(j["limits"]):
                        for end in ends:
                            self.assertTrue(any(np.count_nonzero(g) <= 1 and g[i] == end for g in cycle))

    def test_simultaneous_crossings(self):
        j = joint("universal")
        spec = dict(targets=[j], cycles=1, bidirectional=False)
        _, goals = next(paths(j, 1, False))
        poses = [dict(poses=pose(j, g), t=i, q=np.degrees(g))
                 for i, g in enumerate(goals)]
        trial = dict(joint="j", direction="negative", trace=poses, outcome="traversed",
                     legs=[dict(target=f["q"], first_crossing_s=f["t"], reached=True)
                           for f in poses], cycles_completed=1,
                     cycle_ends=[dict(driven_contact_steps=1)])
        result = dict(trials=[trial])
        self.assertEqual(audit_crossings(spec, result)[0]["corners"], 2)
        # No false credit for two individual endpoints met at different times.
        poses[-2]["poses"] = pose(j, [0., .3])
        poses[-2]["q"] = np.degrees([0., .3])
        with self.assertRaisesRegex(ValueError, "simultaneous"):
            audit_crossings(spec, result)

    def test_spherical_load_and_free_body_spec(self):
        j = joint("spherical")
        meshes = dict(base=cube(0.), tip=cube(21.))
        plan = dict(parts=dict(base="base", tip="tip"),
                    assembly=[dict(part="base"), dict(part="tip")])
        src = dict(links=dict(base={}, tip={}), joints=[j])
        desc, _ = describe(meshes, plan, src)
        self.assertEqual(desc["targets"][0]["axes"], j["axes"])
        self.assertEqual(desc["fixture"], "base")
        out = gravity_loads(meshes, plan, src)["j"]
        self.assertEqual(out["status"], "measured")
        self.assertAlmostEqual(out["peak_abs_nm"], 1.26e-3 * 9.81 * .020)
        self.assertAlmostEqual(out["rest_nm"], out["peak_abs_nm"])
        self.assertEqual(len(out["axes"]), 3)
        json.dumps(out, allow_nan=False)

    def test_staged_load(self):
        j = joint("universal")
        meshes = dict(base=cube(0.), spider=cube(21.), tip=cube(51.))
        plan = dict(parts=dict(base="base", tip="tip", spider="tip"),
                    joint_stages={"j": {"spider": 1}})
        out = gravity_loads(meshes, plan, dict(links=dict(base={}, tip={}), joints=[j]))["j"]
        self.assertEqual(out["axes"][0]["carried_parts"], ["spider", "tip"])
        self.assertEqual(out["axes"][1]["carried_parts"], ["tip"])

    def test_load_probes(self):
        j = joint("planar")
        spec = dict(targets=[j], gravity_m_s2=[0., 0., -9.81])

        def run(g, seconds, effort):
            self.assertEqual(seconds, .30)
            return dict(outcome="completed", trace=[
                dict(poses=pose(j, [0.,0.,0.])), dict(poses=pose(j, [1.,0.,.1]))])

        rows = holding_trials(spec, run)
        self.assertEqual(len(rows), 7)
        self.assertEqual([r["effort"] for r in rows], [0., .1, -.1, .1, -.1, .001, -.001])
        np.testing.assert_allclose(rows[0]["end_drift"], [1., 0., math.degrees(.1)], atol=1e-9)
        json.dumps(rows, allow_nan=False)


    @unittest.skipUnless(
        shutil.which("c++") and (
            os.environ.get("ARTIAGENT_MUJOCO_PYTHON")
            or (Path(sys.executable).resolve().parents[2] / "mujoco/bin/python").is_file()
            or importlib.util.find_spec("mujoco")
        ), "MuJoCo/C++ unavailable")
    def test_detached_free_body_cannot_pass(self):
        j = joint("universal")
        j["origin_mm"] = [21., 2., 0.]
        j["limits"] = [[-.03, .03], [-.02, .02]]
        meshes = dict(base=cube(0.), tip=cube(21.))
        plan = dict(parts=dict(base="base", tip="tip"),
                    assembly=[dict(part="base"), dict(part="tip")])
        src = dict(links=dict(base={}, tip={}), joints=[j])
        with TemporaryDirectory() as tmp:
            folder = Path(tmp) / "detached"
            result = screen(meshes, plan, src, folder, cycles=1, bidirectional=True)
            self.assertEqual(result["free_dofs"], 6)
            xml = ElementTree.parse(folder / "bodies.xml")
            self.assertEqual(len(xml.findall(".//freejoint")), 1)
            self.assertFalse(xml.findall(".//joint"))
            self.assertFalse(xml.findall(".//equality"))
            self.assertEqual(result["summary"]["j"], "inconclusive")
            audit = audit_crossings(json.loads((folder / "inputs.json").read_text()), result)
            self.assertEqual(len(audit), 2)
            self.assertTrue(all(not row["matched"] for row in audit))
            self.assertTrue(all(t["driven_contact_steps"] == 0 for t in result["trials"]))
