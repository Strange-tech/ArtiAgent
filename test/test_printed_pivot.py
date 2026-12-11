import shutil
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from modeling.blender import executable
from modeling.sandbox import run_part
from verification.compiler import export_plates
from verification.manufacturing.printing import print_mesh
from verification.solids import SurfaceDistances, load_volume, solid
from verification.thread_motion import check_thread, screw_path

# A periodic radial wave winds once per 2.5 mm. The socket's bore uses
# the same phase plus running clearance. This exercises a true interlock
# without any stock-thread library or dependency on a particular CAD profile.
THREAD = """
import bpy, math
def build(part):
    n=20
    vertices=[]
    faces=[]
    socket=part=="ear"
    def ring(z,r=None):
        start=len(vertices)
        for i in range(n):
            t=math.tau*i/n
            rho=r or 4.5+.55*math.cos(t-math.tau*z/2.5)+(.35 if socket else 0)
            vertices.append((rho*math.cos(t),rho*math.sin(t),z))
        return start
    def band(a,b):
        for i in range(n):
            j=(i+1)%n
            faces.append([a+i,a+j,b+j,b+i])
    rings=[ring(5*i/32) for i in range(33)]
    for a,b in zip(rings,rings[1:]):
        if socket:band(b,a)
        else:band(a,b)
    if socket:
        lo,hi=ring(0,7),ring(5,7)
        band(lo,hi)
        band(rings[0],lo)
        band(hi,rings[-1])
    else:
        faces.extend([list(reversed(range(n))),[rings[-1]+i for i in range(n)]])
    m=bpy.data.meshes.new(part)
    m.from_pydata(vertices,[],faces)
    m.update()
    obj=bpy.data.objects.new(part,m)
    bpy.context.collection.objects.link(obj)
    return obj
"""


def step():
    return dict(
        part="bolt",
        insert=[0, 0, 1],
        thread=dict(
            receiver="ear", origin_mm=[0, 0, 0], lead_mm=2.5, turns=6, hand="right"
        ),
    )


def probe(op, meshes):
    bodies = {name: solid(mesh) for name, mesh in meshes.items()}
    rows = check_thread(
        op, ["ear"], dict.fromkeys(meshes, "fixed"), meshes, bodies, SurfaceDistances()
    )
    return {row["stage"]: row for row in rows}


class PrintedPivotTests(unittest.TestCase):
    def test_hand_phase_and_displacement_bound(self):
        op = step()
        op["insert"] = [2, 0, 0]
        op["thread"].update(origin_mm=[4, 8, 2], turns=0.25)
        v = np.array([[4, 9, 2]])
        for hand, z in [("right", 1), ("left", 3)]:
            op["thread"]["hand"] = hand
            _, pose, bound = screw_path(op, v)
            pos = trimesh.transform_points(v, pose(1))
            np.testing.assert_allclose(pos, [[3.375, 8, z]])
            self.assertGreater(bound, np.linalg.norm(pos - v))
        op["thread"]["lead_mm"] = 0
        with self.assertRaises(ValueError):
            screw_path(op, v)

    def test_loose_bolt_fails_pull_even_if_path_clear(self):
        bolt = trimesh.creation.box()
        meshes = dict(bolt=bolt, ear=bolt.copy().apply_translation([30, 0, 0]))
        result = probe(step(), meshes)
        self.assertEqual(result["assembly"]["status"], "pass")
        self.assertEqual(result["thread_pull"]["status"], "fail")
        self.assertEqual(result["thread_fit"]["status"], "unknown")
        op = step()
        op["thread"]["receiver"] = "absent"
        with self.assertRaises(ValueError):
            probe(op, meshes)

    def test_bed_pose_does_not_move_assembly(self):
        original = trimesh.creation.box([20, 8, 4]).apply_translation([30, 5, 7])
        bed = print_mesh(original, [0, -90, 0])
        np.testing.assert_allclose(bed.extents, [4, 8, 20])
        self.assertAlmostEqual(bed.bounds[0, 2], 0)
        np.testing.assert_allclose(original.centroid, [30, 5, 7])

    def test_export_reloads_float32_and_removes_collapsed_faces(self):
        # Two rings are distinct in assembly but coincide when translated to z=100.
        v = [
            [x, y, z]
            for z in (-100, 0, 0.000001, 1)
            for x, y in ((0, 0), (1, 0), (1, 1), (0, 1))
        ]
        faces = [[0, 2, 1], [0, 3, 2], [12, 13, 14], [12, 14, 15]]
        for base in (0, 4, 8):
            for i in range(4):
                a, b = base + i, base + (i + 1) % 4
                faces.extend([[a, b, b + 4], [a, b + 4, a + 4]])
        mesh = trimesh.Trimesh(v, faces)
        self.assertTrue(mesh.is_volume)
        with TemporaryDirectory() as tmp:
            plates, checks = export_plates(Path(tmp), {"body": mesh}, {})
            self.assertEqual(checks[0]["zero_area_faces_removed"], 8)
            result = trimesh.load(plates / "body.stl")
            self.assertTrue(result.is_volume)
            self.assertAlmostEqual(result.volume, mesh.volume)

    def test_real_thread_requires_correct_hand_and_full_approach(self):
        try:
            executable()
            if sys.platform != "darwin" or not shutil.which("sandbox-exec"):
                self.skipTest("macOS Seatbelt unavailable")
        except FileNotFoundError:
            self.skipTest("Blender unavailable")
        with TemporaryDirectory() as tmp:
            w = Path(tmp)
            meshes = {}
            for name in ("bolt", "ear"):
                path = w / (name + ".stl")
                run_part(THREAD, name, {}, path)
                meshes[name] = load_volume(path)[0]
            result = probe(step(), meshes)
            self.assertEqual(result["assembly"]["status"], "pass", result)
            self.assertEqual(result["thread_pull"]["status"], "pass")
            op = step()
            op["thread"].update(hand="left", turns=1.125)
            self.assertTrue(probe(op, meshes)["assembly"]["helical_findings"])
            op = step()
            op["thread"]["turns"] = 1
            row = probe(op, meshes)["assembly"]
            self.assertEqual(row["straight_approach"]["state"], "blocked")
            self.assertEqual(row["status"], "fail")
