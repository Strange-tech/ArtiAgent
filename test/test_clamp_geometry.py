"""Axial clearance, flank support and shoulder bypass tests without Blender."""
import json
import unittest

import numpy as np
import trimesh

from verification.physics.clamp_geometry import clamp_geometry


def ring(inner, outer, bottom, top):
    obj = trimesh.creation.annulus(r_min=inner, r_max=outer, height=top-bottom)
    return obj.apply_translation([0, 0, (top + bottom) / 2])


def helical(radius, amplitude):
    # Single-start radial wave. Receiver hole and screw use identical phase.
    # Create a stack of contours rather than relying on cylinder vertex order.
    layers = np.arange(1, 8.01, .125)
    angles = np.arange(32) * (2 * np.pi / 32)
    verts, faces = [], []
    for i, z in enumerate(layers):
        for j, theta in enumerate(angles):
            r = radius + amplitude * np.cos(theta - z * np.pi / 2)
            verts.append((r * np.cos(theta), r * np.sin(theta), z))
            if i:
                a, b = i*32+j, i*32+(j+1) % 32
                faces.extend([(a-32, b-32, a), (b-32, b, a)])
    end = len(verts) - 32
    for j in range(1, 31):
        faces.extend([(0, j+1, j), (end, end+j, end+j+1)])
    return trimesh.Trimesh(verts, faces)


def fixture(wave=.25):
    head = trimesh.creation.cylinder(radius=4, height=2).apply_translation([0,0,1])
    bolt = head.union(helical(1, wave))
    receiver = ring(.3, 5, 4.4, 7).difference(helical(1.12, wave))
    meshes = dict(screw=bolt, body=receiver, lever=ring(2, 5, 2.2, 4.2))
    plan = dict(parts=dict(screw="b", body="b", lever="a"), assembly=[
        dict(part="screw", insert=[0,0,1], thread=dict(receiver="body",
             origin_mm=[0,0,0], lead_mm=4, turns=2, hand="right"))])
    source = dict(joints=[dict(name="axis", type="revolute", axis=[0,0,-1],
                   origin_mm=[0,0,3], parent="b", child="a")])
    return meshes, plan, source


class ClampGeometry(unittest.TestCase):
    def evaluate(self, args):
        result = clamp_geometry(*args, "axis", "screw")
        json.dumps(result, allow_nan=False)
        return result

    def test_seating_and_backlash(self):
        r = self.evaluate(fixture())
        self.assertEqual(r["status"], "measured", r)
        self.assertAlmostEqual(r["face_gap_mm"], .4, places=4)
        self.assertGreater(r["thread_contact_deg"], 36)
        self.assertAlmostEqual(r["effective_radius_mm"], 2, delta=.02)
        self.assertGreater(r["projected_area_mm2"], 60)

    def test_plain_bore_has_no_flank_support(self):
        r = self.evaluate(fixture(0))
        self.assertEqual(r["status"], "unknown", r)
        self.assertIn("rotational receiver", r["reason"])

    def test_washer_hits_shoulder_first(self):
        meshes, plan, source = fixture()
        meshes["screw"].apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, [0,0,1]))
        meshes["screw"].apply_translation([0,0,-1])
        meshes["spacer"] = ring(1.5, 4, 1.2, 2)
        meshes["body"] = meshes["body"].union(ring(1.45, 1.9, 2.1, 5))
        plan["parts"]["spacer"] = "b"
        r = self.evaluate((meshes,plan,source))
        self.assertEqual(r["status"], "blocked", r)
        self.assertEqual(r["stop"]["parts"], ["spacer", "body"])
        self.assertAlmostEqual(r["stroke_shortfall_mm"], .3, places=4)

    def test_off_axis_and_missing_inputs_are_unknown(self):
        meshes, plan, source = fixture()
        source["joints"][0]["origin_mm"][0] = 3
        self.assertEqual(self.evaluate((meshes,plan,source))["status"], "unknown")
        self.assertEqual(self.evaluate(({}, {}, {}))["status"], "unknown")
