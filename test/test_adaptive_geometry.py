"""Independent synthetic fixtures. No benchmark data or model names required."""

import copy, json, math, tempfile, unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation
from verification.finite_motion.bounds import bound
from verification.finite_motion.locality import corners, displacement, locality
from verification.finite_motion.paths import edge, transform
from verification.refinement import region_expansion as regions

O = [0.0, 0.0, 0.0]
Z = [0.0, 0.0, 1.0]
J = dict(
    name="j",
    type="revolute",
    parent="stand",
    child="rotor",
    axis=Z,
    origin_mm=O,
    limits=[0, 1],
)
S = dict(joints=[J])
P = dict(parts={"stand": "stand", "rotor": "rotor"})
BOX = [[-2, -2, -2], [2, 2, 2]]
LAND = [[100, 0, 0], [99, 1, 0], [99, 0, 1]]


def separated():
    return dict(
        stand=trimesh.creation.box([1] * 3).apply_translation([0, 0, 30]),
        rotor=trimesh.creation.box([100, 2, 2]).apply_translation([50, 0, 0]),
    )


def bearing(open_end=False):
    # Shoulder on a shaft. Two independent annuli constrain the flange.
    rotor = trimesh.creation.revolve(
        [[0, -36], [6, -36], [6, -3], [9, -3], [9, 3], [6, 3], [6, 36], [0, 36]],
        sections=48,
    )
    rings = [
        trimesh.creation.annulus(6.16, 13, 26, sections=48).apply_translation(
            [0, 0, sign * 16.16]
        )
        for sign in ([-1] if open_end else [-1, 1])
    ]
    return dict(rotor=rotor, stand=trimesh.util.concatenate(rings))


class TestFirstExit(unittest.TestCase):
    def test_rotated_bearing_and_limited_twist(self):
        m = bearing()
        T = np.eye(4)
        T[:3, :3] = Rotation.from_rotvec([0.4, -0.2, 0.7]).as_matrix()
        T[:3, 3] = [20, 9, -2]
        for a in m.values():
            a.apply_transform(T)
        src = dict(
            joints=[dict(J, axis=T[:3, 2].tolist(), origin_mm=T[:3, 3].tolist())]
        )
        pts = trimesh.transform_points([[6, 0, 30], [0, 6, 30], [0, 6, -30]], T)
        r = bound(m, P, src, "j", pts, 2, stations=19)
        self.assertEqual(r["status"], "pass", r.get("reason"))
        self.assertGreater(r["global_upper_mm"], 0.15)
        self.assertGreater(min(r["proof"]["radial_margins_mm"]), 0)
        r = bound(m, P, src, "j", pts, 2, stations=19, allowed_rad=[0, 1])
        self.assertEqual(r["status"], "unknown")
        self.assertGreater(r["global_upper_mm"], 2)

    def test_missing_stop_and_bad_rest(self):
        pts = [[6, 0, 30], [0, 6, 30], [0, 6, -30]]
        m = bearing(True)
        r = bound(m, P, S, "j", pts, 2, stations=13)
        self.assertIsNone(r["global_upper_mm"])
        m["stand"].apply_translation([2, 0, 0])
        self.assertEqual(bound(m, P, S, "j", pts, 2)["reason"], "invalid_rest")


class TestLocality(unittest.TestCase):
    def test_intermediate_curve_and_composition(self):
        path = [edge([0, 0, math.tau], [0, 0, 0]), edge([0.3, 0.1, 0], [0.1, 0.1, 0])]
        pivot = np.array([4, 7, 1])
        v = corners(BOX)
        pose = np.eye(4)
        upper = displacement(BOX, pivot, path)
        for step in path:
            for t in np.linspace(0, 1, 101):
                q = transform(pose, pivot, step, t)
                self.assertLess(
                    np.linalg.norm(trimesh.transform_points(v, q) - v, axis=1).max(),
                    upper,
                )
            pose = transform(pose, pivot, step)

    def test_real_witness_required(self):
        m = separated()
        r = locality(m, P, S, "j", LAND, 1, BOX, 0.2)
        self.assertEqual(r["status"], "conditionally_infeasible")
        self.assertLess(r["displacement_upper_mm"], 0.2)
        self.assertGreater(r["lower_mm"], 1)
        self.assertGreater(r["necessary_reach_beyond_box_mm"], 0)
        big = [[-200] * 3, [200] * 3]
        for box, path in [(big, r["path"]), (BOX, [edge(O, O)])]:
            self.assertEqual(
                locality(m, P, S, "j", LAND, 1, box, 0.2, path=path)["status"],
                "unknown",
            )
        m["stand"] = trimesh.creation.box([1] * 3)
        self.assertEqual(
            locality(m, P, S, "j", LAND, 1, BOX, 0.2, path=r["path"])["status"],
            "unknown",
        )

    def test_gate_and_reconstruction(self):
        cfg = dict(
            edit_region=dict(boxes_mm=[BOX]),
            gap_mm=[0.2, 0.8],
            tests=[dict(op="search", args=dict(joint="j", tolerance_mm=1))],
            growth={"j": dict(box=0, max_extra_mm=2, max_steps=1)},
        )
        regions.validate(cfg, S)
        before = copy.deepcopy(cfg)
        contract = dict(
            joint="j",
            moving=["rotor"],
            allowed_rad=[-math.pi, math.pi],
            landmarks_mm=LAND,
            tolerance_mm=1,
        )
        report = dict(checks=[dict(stage="search", joint="j", contract=contract)])
        with (
            tempfile.TemporaryDirectory() as td,
            patch.object(regions, "current", return_value=(separated(), P, S)),
        ):
            w = Path(td)
            (w / "report.json").write_text(json.dumps(report))
            with self.assertRaises(ValueError):
                regions.request(w, w, {}, "j", commit=True)
            self.assertIsNone(
                regions.request(w, w, cfg, "j", path=[edge(O, O)], commit=True)["grant"]
            )
            self.assertFalse((w / "edit_region.json").exists())
            row = regions.request(w, w, cfg, "j", axes="x", commit=True)
            self.assertEqual(row["grant"]["box_mm"], [[-4, -2, -2], [4, 2, 2]])
            (w / "audit.jsonl").write_text(
                json.dumps(dict(op="expand_region", result=row)) + "\n"
            )
            events = regions.grants(w)
            self.assertEqual(
                regions.region(cfg, events),
                json.loads((w / "edit_region.json").read_text()),
            )
            self.assertEqual(cfg, before)
            with self.assertRaises(ValueError):
                regions.request(w, w, cfg, "j", commit=True)


class TestSleeve(unittest.TestCase):
    def fixture(self, cap=True):
        shaft = trimesh.creation.cylinder(4, 220, sections=64)
        sleeve = trimesh.creation.annulus(4.21, 9, 200, sections=64)
        stops = [
            trimesh.creation.annulus(4.1, 11, 3, sections=64).apply_translation(
                [0, 0, sign * 101.71]
            )
            for sign in ((-1, 1) if cap else (-1,))
        ]
        return dict(rotor=sleeve, stand=trimesh.util.concatenate([shaft, *stops]))

    def test_sleeve_uses_both_stops_and_full_arc(self):
        pts = [[9, 0, 70], [0, 9, 70], [0, 9, -70]]
        args = (P, S, "j", pts, 1)
        row = bound(self.fixture(), *args, method="sleeve")
        self.assertEqual(row["status"], "pass")
        self.assertGreater(row["global_upper_mm"], math.hypot(0.20, 0.20))
        self.assertIsNone(
            bound(self.fixture(False), *args, method="sleeve")["global_upper_mm"]
        )
        self.assertEqual(
            bound(self.fixture(), *args, method="sleeve", allowed_rad=[0, 1])["status"],
            "unknown",
        )

    def test_bands_reject_a_slit_and_handle_projected_interiors(self):
        from verification.finite_motion.sleeve import bands, radii

        self.assertEqual(radii([[1, 0, 0], [-1, 1, 0], [-1, -1, 0]])[0], 0)
        self.assertAlmostEqual(radii([[2, 1, 0], [2, -1, 0]])[0], 2)
        # A half ring has a radial cut. No complete annulus can be inferred.
        partial = trimesh.creation.annulus(2, 4, 6, sections=32, angle=math.pi)
        self.assertEqual(bands(partial, -1, 1), [])


class TestIntegration(unittest.TestCase):
    def test_repair_uses_active_windows_only_for_their_owners(self):
        from verification.refinement.counterexample import repair

        # Both parts obstruct the same pose outside the initial box. An audited
        # extension on a fused child should permit a cut in its parent only.
        plan = dict(parts={"body": "stand", "wheel": "rotor"}, fused={"hood": "body"})
        src = dict(
            links=["stand", "rotor", "hood"],
            joints=[J, dict(type="fixed", parent="stand", child="hood")],
        )
        meshes = {
            n: trimesh.creation.box().apply_translation([3, 0, 0])
            for n in plan["parts"]
        }
        contract = dict(
            edit_region=dict(boxes_mm=[BOX]),
            gap_mm=[0.2, 0.8],
            fixed_plan=dict(min_wall_mm=1),
        )
        check = dict(status="blocked", parts=list(meshes), pose=np.eye(4).tolist())
        physical = dict(
            stage="physical",
            joint="j",
            search=dict(status="unknown", contract=dict(seed=1)),
            coverage=dict(status="fail", obstruction=dict(check=check)),
        )
        with (
            tempfile.TemporaryDirectory() as td,
            patch(
                "verification.refinement.counterexample.current", return_value=(meshes, plan, src)
            ),
        ):
            w = Path(td)
            (w / "design.py").write_text("fixture")
            (w / "report.json").write_text(json.dumps(dict(checks=[physical])))
            args = (None, None, w, w, contract, "fixture", plan, "j")

            def edits(target):
                return repair(*args, target, propose_only=True)["proposals"]

            (w / "edit_region.json").write_text(json.dumps(contract["edit_region"]))
            self.assertEqual(edits("body"), [])
            grown = dict(
                boxes_mm=[BOX], link_boxes_mm={"hood": [[[-2, -2, -2], [4, 2, 2]]]}
            )
            (w / "edit_region.json").write_text(json.dumps(grown))
            self.assertEqual([q["kind"] for q in edits("body")], ["remove"])
            self.assertEqual(edits("wheel"), [])

    def test_growth_compile_keeps_search_and_exposes_separate_bound(self):
        from verification.analysis import required

        pts = [[9, 0, 70], [0, 9, 70], [0, 9, -70]]
        cfg = dict(
            growth={"j": {}},
            tests=[
                dict(
                    op="search",
                    args=dict(
                        joint="j",
                        landmarks_mm=pts,
                        tolerance_mm=1,
                        budget=80,
                        attempts=3,
                    ),
                )
            ],
        )
        row = required(TestSleeve().fixture(), P, S, cfg)[0]
        self.assertEqual(row["stage"], "search")
        self.assertEqual(row["status"], "unknown")
        bracket = row["fixed_group_bracket"]
        self.assertEqual(bracket["status"], "pass")
        self.assertEqual(bracket["enclosure"]["proof"]["method"], "sleeve_first_exit")
        self.assertNotEqual(bracket["allowed_rad"], bracket["required_rad"])


class TestStraightWithdrawal(unittest.TestCase):
    def test_positive_overlap_only(self):
        from verification.thread_motion import refine_pull
        from verification.solids import solid

        m = solid(trimesh.creation.box())
        other = m.translate([0, 0, 1.5])
        unknown = dict(state="unknown", travel_mm=None)
        row = refine_pull(unknown, m, other, Z, 3.0)
        self.assertEqual(row["state"], "blocked")
        self.assertGreater(row["overlap_mm3"], 0.9)
        self.assertFalse(row["first_contact"])
        self.assertEqual(refine_pull(unknown, m, other, [0, 0, -1], 3.0), unknown)
        self.assertEqual(refine_pull(unknown, m, m, Z, 3.0), unknown)
        self.assertEqual(
            refine_pull(dict(state="clear"), m, other, Z, 3.0)["state"], "clear"
        )
