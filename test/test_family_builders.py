"""Geometry regressions for local C1 starters. No printer or material assumptions."""

import unittest
from io import BytesIO
from itertools import combinations
from pathlib import Path

import manifold3d as md
import numpy as np
import trimesh

from modeling.joint_builders import build_joint
from synthesis.joint_catalog import FAMILIES, OPTIONS, TEETH, parameters


def solid(mesh):
    return md.Manifold(
        md.Mesh64(
            np.ascontiguousarray(mesh.vertices, dtype=np.float64),
            np.ascontiguousarray(mesh.faces, dtype=np.uint64),
        )
    )


def parts(family, **opts):
    return {name: solid(mesh) for name, mesh in build_joint(family, **opts).items()}


class JointBuilders(unittest.TestCase):
    def assert_disjoint(self, bodies):
        for a, b in combinations(bodies, 2):
            overlap = bodies[a] ^ bodies[b]
            self.assertEqual(overlap.status(), md.Error.NoError)
            self.assertLessEqual(abs(overlap.volume()), 1e-7, f"Overlap between {a} and {b}")

    def test_catalog_shapes_roundtrip_into_separate_connected_stl_solids(self):
        self.assertEqual(len(FAMILIES), 21 + 3)
        taxonomy = (Path(__file__).parents[1] / "skills/references/joint_taxonomy.md").read_text(
            encoding="utf-8"
        )
        for family, entry in FAMILIES.items():
            with self.subTest(family=family):
                self.assertIn(f"`{family}`", taxonomy)
                meshes = build_joint(family)
                self.assertEqual(list(meshes), entry["parts"])
                for mesh in meshes.values():
                    self.assertEqual(mesh.metadata["joint_parameters"], parameters(family))
                    self.assertEqual(mesh.metadata["joint_family"], family)
                    self.assertEqual(mesh.units, "mm")
                    restored = trimesh.load_mesh(
                        BytesIO(mesh.export(file_type="stl")), file_type="stl"
                    )
                    self.assertTrue(restored.is_volume)
                    self.assertEqual(restored.body_count, 1)
                    self.assertAlmostEqual(restored.volume / mesh.volume, 1.0, places=5)
                self.assert_disjoint({name: solid(m) for name, m in meshes.items()})

    def test_custom_sizes(self):
        override = dict(
            teeth=12,
            folds=6,
            facets=7,
            magnet_radius_mm=5.0,
            magnet_thickness_mm=3.0,
            bore_radius_mm=1.2,
        )
        for family, keys in OPTIONS.items():
            with self.subTest(family=family):
                opts = {k: override[k] for k in keys}
                self.assert_disjoint(parts(family, scale_mm=15.0, clearance_mm=0.4, **opts))

    def test_representative_poses_for_six_pairs(self):
        # Samples ensure that a construction has actual free space at rest and
        # off axis. Only C2 evaluates ranges on the completed design.
        for family in (
            "print_in_place_hinge",
            "knuckle_hinge",
            "friction_hinge",
            "snap_ball",
            "clamp_ball",
            "lined_ball",
            "hollow_ball",
            "dovetail",
            "prismatic",
            "cross_universal",
            "spherical_wrist",
            "cylindrical",
            "planar",
        ):
            rest = parts(family)
            for sign in (-1, 1):
                with self.subTest(family=family, sign=sign):
                    posed = rest.copy()
                    if "leaf" in rest:
                        posed["leaf"] = rest["leaf"].rotate((0, 0, 95 * sign))
                    elif "ball" in rest:
                        posed["ball"] = rest["ball"].rotate((20 * sign, 16, 20 * sign))
                    elif "slide" in rest:
                        posed["slide"] = rest["slide"].translate((0, 0, 5 * sign))
                    elif family == "cross_universal":
                        posed["cross"] = rest["cross"].rotate((17 * sign, 0, 0))
                        posed["fork_out"] = (
                            rest["fork_out"].rotate((0, 21, 0)).rotate((17 * sign, 0, 0))
                        )
                    elif family == "spherical_wrist":
                        posed["spindle"] = rest["spindle"].rotate((0, 0, -60))
                        for name in ("inner", "spindle"):
                            posed[name] = posed[name].rotate((0, 12, 0))
                        for name in ("middle", "inner", "spindle"):
                            posed[name] = posed[name].rotate((20 * sign, 0, 0))
                    elif family == "cylindrical":
                        posed["shaft"] = (
                            rest["shaft"].rotate((0, 0, 37)).translate((0, 0, 5 * sign))
                        )
                    else:
                        posed["puck"] = rest["puck"].rotate((0, 0, 37)).translate((sign, sign, 0))
                    self.assert_disjoint(posed)

    def test_indexed_pairs_have_teeth_that_must_be_released(self):
        for family in TEETH:
            with self.subTest(family=family):
                fixed, moving = parts(family, teeth=12).values()
                half = moving.rotate((0.0, 0.0, 15.0))
                self.assertGreater((fixed ^ half).volume(), 0.0)
                self.assert_disjoint(dict(fixed=fixed, moved=moving.rotate((0.0, 0.0, 30.0))))
                if family == "hirth":
                    self.assert_disjoint(
                        dict(fixed=fixed, released=half.translate((0.0, 0.0, 2.0)))
                    )

    def test_printed_clamps_use_mating_helices(self):
        for family in ("clamp_ball", "friction_hinge"):
            with self.subTest(family=family):
                bodies = parts(family)
                bolt = bodies.pop("bolt")
                if family == "clamp_ball":
                    # Express the transverse screw and fixture in the screw frame.
                    def local(body):
                        return body.translate((0.0, -18.6, -0.7)).rotate((0.0, -90.0, 0.0))

                    bolt = local(bolt)
                    bodies = {n: local(m) for n, m in bodies.items()}
                pitch = parameters(family)["lead_mm"]
                for turns in (0.2, 0.47, 1.0):
                    moved = bolt.rotate((0.0, 0.0, 360 * turns)).translate(
                        (0.0, 0.0, pitch * turns)
                    )
                    self.assert_disjoint(dict(bodies, bolt=moved))
                pull = bolt.translate((0.0, 0.0, pitch / 2))
                self.assertTrue(any((pull ^ fixed).volume() > 0.0 for fixed in bodies.values()))

    def test_bounds_and_unrecognized_parameters(self):
        bad = (
            ("unknown", {}),
            ("snap_ball", {"teeth": 8}),
            ("magnetic", {"magnet_radius_mm": 6.5}),
            ("hollow_ball", {"bore_radius_mm": 2.5}),
            ("ratchet", {"teeth": 10.2}),
            ("ratchet", {"teeth": True}),
            ("kresling", {"facets": 100000}),
            ("cross_universal", {"clearance_mm": float("nan")}),
            ("living_hinge", {"scale_mm": -2}),
            ("dovetail", {"scale_mm": 5, "clearance_mm": 2}),
            ("cylindrical", {"clearance_mm": 0.0}),
        )
        for family, opts in bad:
            with self.subTest(family=family, opts=opts), self.assertRaises(ValueError):
                build_joint(family, **opts)
