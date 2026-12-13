"""Source, compiled meshes and independent checks for bounded multi-axis motion."""

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
import trimesh

from modeling.export import save, write_urdf
from modeling.visualization import html
from synthesis.analysis import analyze, summary
from synthesis.dof import MULTI, chart
from synthesis.geometry_query import query
from synthesis.source import prepare
from verification.contract import freeze
from verification.dof import inspect_build, transform, validate_stages
from verification.explore import coupled
from verification.independent import audit
from verification.motion_coverage import check_motion
from verification.motion_range import evaluate_ranges, policies
from verification.preflight import screen
from verification.solids import SurfaceDistances, solid
from verification.validation import evaluate


def cube(xyz, size=0.25):
    return trimesh.creation.box([size] * 3).apply_translation(xyz)


def joint(kind):
    limits = [[0, 2] if u == "mm" else [0, 0.5] for u in MULTI[kind]]
    return dict(
        name="joint",
        parent="frame",
        child="tip",
        **chart(dict(type=kind, limits=limits), "fixed", None, np.eye(3), [0, 0, 0]),
    )


def source(j):
    return dict(links={"frame": {}, "tip": {}}, joints=[j])


def motion(meshes, owners, j, stages=None):
    return check_motion(
        meshes,
        owners,
        source(j),
        {n: solid(m) for n, m in meshes.items()},
        SurfaceDistances(),
        joint_stages=stages,
    )[0]


class MultiDOF(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def test_source_sidecar_rotation_and_digest(self):
        urdf = self.root / "test.urdf"
        urdf.write_text("""<robot name="test">
        <link name="frame"><visual><geometry><box size=".001 .001 .001"/></geometry></visual></link>
        <link name="tip"><visual><geometry><box size=".001 .001 .001"/></geometry></visual></link>
        <joint name="joint" type="fixed"><parent link="frame"/><child link="tip"/>
        <origin rpy="0 0 1.5707963267948966" xyz=".002 .003 .004"/></joint></robot>""")
        work = self.root / "prepared"
        cfg = {"joint": dict(type="universal", limits=[[0, 1], [-0.5, 0]])}
        save(self.root / "bounds.json", cfg)
        row = prepare(urdf, work, motion_spec=self.root / "bounds.json")["joints"][0]
        np.testing.assert_allclose(row["axes"], [[0, 0, 1], [-1, 0, 0]], atol=1e-9)
        np.testing.assert_allclose(row["origin_mm"], [2, -4, 3])
        cfg["joint"]["limits"][0][1] = 2
        with self.assertRaisesRegex(ValueError, "Inputs changed"):
            prepare(urdf, work, motion_spec=cfg)
        with self.assertRaisesRegex(ValueError, "existing URDF"):
            prepare(urdf, work, motion_spec={"bad": {}})

    def test_invalid_axes_limits_and_overrides(self):
        cfg = dict(type="planar", limits=[[0, 1]] * 3)
        for update in (
            dict(axes=[[1, 0, 0]] * 3),
            dict(axes=[[1, 0, 0], [0, 1, 0], [0, 0, -1]]),
            dict(limits=[[0.1, 1]] * 3),
            dict(limits=[[0, 0]] * 3),
            dict(limits=[[0, float("inf")]] * 3),
            dict(limits=[0, 1]),
        ):
            with self.subTest(update=update), self.assertRaises(ValueError):
                chart(dict(cfg, **update), "fixed", None, np.eye(3), [0, 0, 0])
        with self.assertRaises(ValueError):
            chart(cfg, "revolute", None, np.eye(3), [0, 0, 0])
        with self.assertRaises(ValueError):
            policies(source(joint("spherical")), {"joint": {"range": {"mode": "bounded"}}})

    def test_rotation_order_and_pivot(self):
        j = dict(joint("universal"), origin_mm=[5, 1, 2])
        # Ry rotates X to -Z and then Rx rotates -Z to Y.
        q = [np.pi / 2] * 2
        np.testing.assert_allclose(transform(j, q) @ [6, 1, 2, 1], [5, 2, 2, 1], atol=1e-9)
        j = dict(joint("planar"), origin_mm=[5, 1, 2])
        np.testing.assert_allclose(
            transform(j, [2, 1, np.pi / 2]) @ [6, 1, 2, 1], [7, 3, 2, 1], atol=1e-9
        )

    def test_every_chart_finds_a_mixed_collision_and_replays(self):
        for kind in MULTI:
            with self.subTest(kind=kind):
                j = joint(kind)
                corner = [hi for _, hi in j["limits"]]
                tip = [3.0, 2.0, 5.0]
                end = (transform(j, corner) @ [*tip, 1])[:3]
                meshes = {"frame": cube(end), "tip": cube(tip)}
                owners = dict(frame="frame", tip="tip")
                row = motion(meshes, owners, j)
                self.assertEqual(row["status"], "fail")
                w = row["findings"][0]
                self.assertGreater(w["overlap_mm3"], 0)
                self.assertGreaterEqual(np.count_nonzero(w["position"]), 2)
                result = coupled(
                    meshes,
                    dict(parts=owners),
                    source(j),
                    [{"joint": q} for q in w["requested_path"]],
                )
                self.assertEqual(result["status"], "fail")
                for i in range(len(corner)):
                    q = [0.0] * len(corner)
                    q[i] = corner[i]
                    self.assertEqual(
                        coupled(meshes, dict(parts=owners), source(j), [{}, {"joint": q}])[
                            "status"
                        ],
                        "pass",
                    )

    def test_c1_independent_build_and_roundtrip(self):
        for kind in MULTI:
            with self.subTest(kind=kind):
                root = self.root / kind
                root.mkdir()
                meshes = dict(frame=cube([25, 0, 0], 2), tip=cube([5, 0, 0], 2))
                j = joint(kind)
                recipe = {k: v for k, v in j.items() if k not in ("axis", "coordinate_units")}
                work = root / "prepared"
                src = prepare(write_urdf(root, meshes, [recipe]), work)
                self.assertEqual(src, prepare(root / "model.urdf", work))
                np.testing.assert_allclose(src["joints"][0]["axes"], j["axes"], atol=1e-9)
                save(work / "edit_region.json", dict(boxes_mm=[[[-5] * 3, [5] * 3]]))
                save(work / "constraints.json", dict(fixed_plan={}, gap_mm=[0.2, 0.4]))
                info = analyze(work)
                report = summary(info)
                json.dumps(report, allow_nan=False)
                row = report["joints"][0]
                self.assertEqual(row["state"], "screened", row)
                self.assertTrue(row["guidance"]["families"])
                self.assertEqual(row["travel"]["coordinate_units"], j["coordinate_units"])
                self.assertEqual(screen(work)["status"], "pass")
                existing = query(
                    work, dict(op="existing_constraints", joint="joint", domain="source")
                )
                self.assertEqual(len(existing["probes"]), 2 * (6 - len(j["axes"])))
                for k, m in enumerate(meshes.values()):
                    m.export(work / f"body_{k}.stl")
                result = inspect_build(work)
                self.assertEqual(result["status"], "pass", result)
                self.assertFalse(result["print_ready"])
                sweep = result["checks"][1]["sweeps"][0]
                self.assertGreater(sweep["certified_gap_lower_mm"], 0)
                self.assertGreater(sweep["combined_queries"], 0)
                contract = freeze(work)
                self.assertEqual(contract["targets"][0]["required"], j["limits"])
                evaluation = audit(work, work, root / "audit", frozen=contract, gallery=False)
                target = evaluation["joints"][0]
                self.assertEqual(target["motion_range"]["coverage"], "pass")
                self.assertEqual(target["motion_range"]["status"], "unknown")
                self.assertEqual(target["play"], "not_run")

    def test_catalog_rigid_motion_boxes(self):
        from modeling.joint_assets import build

        fixtures = [
            ("cross_universal", "universal", {"fork_out", "cross"}, {"cross": 1}),
            (
                "spherical_wrist",
                "spherical",
                {"middle", "inner", "spindle"},
                {"middle": 1, "inner": 2},
            ),
            ("planar", "planar", {"puck"}, {}),
            ("cylindrical", "cylindrical", {"shaft"}, {}),
        ]
        for family in ("snap_ball", "lined_ball", "hollow_ball", "clamp_ball"):
            fixtures.append((family, "spherical", {"ball"}, {}))
        for family, kind, moving, stages in fixtures:
            with self.subTest(family=family):
                j = joint(kind)
                j["limits"] = [[-0.2, 0.2] if u == "rad" else [-0.75, 0.75] for u in MULTI[kind]]
                meshes = build(family, {})
                owners = {n: "tip" if n in moving else "frame" for n in meshes}
                row = motion(meshes, owners, j, {"joint": stages})
                self.assertEqual(row["status"], "pass", row)
                for pair in row["sweeps"]:
                    self.assertGreater(pair["certified_gap_lower_mm"], 0)
                    self.assertLessEqual(
                        pair["certified_gap_lower_mm"],
                        pair["smallest_sampled_surface_gap_mm"] + 1e-6,
                    )

    def test_clear_axis_extrema_cannot_hide_a_mixed_interior_collision(self):
        j = joint("planar")
        # Interior x,y position, missed by every corner and single-axis sample.
        meshes = dict(frame=cube([1, 1, 0]), tip=cube([0, 0, 0]))
        row = motion(meshes, dict(frame="frame", tip="tip"), j)
        self.assertEqual(row["status"], "fail")
        np.testing.assert_allclose(row["findings"][0]["position"], [1, 1, 0.25])

    def test_archived_sleeve_and_sliding_shaft(self):
        meshes = dict(
            frame=trimesh.creation.annulus(r_min=2.95, r_max=4.5, height=7, sections=48),
            tip=trimesh.creation.cylinder(radius=2.5, height=14, sections=48),
        )
        j = dict(joint("cylindrical"), limits=[[-1.2, 1.2], [-0.26, 0.26]])
        work = self.root / "seed"
        prepare(write_urdf(self.root, meshes, [j]), work)
        plan = dict(
            parts=dict(sleeve="frame", shaft="tip"),
            interfaces=[dict(parts=["sleeve", "shaft"], gap_mm=[0.2, 0.8])],
            assembly=[dict(part="sleeve"), dict(part="shaft", insert=[0, 0, -1])],
            bed_mm=[180] * 3,
            bed_provisional=True,
            process=dict(method="FDM", material="PLA"),
        )
        save(work / "plan.json", plan)
        cfg = dict(
            fixed_plan={},
            gap_mm=[0.2, 0.8],
            tests=[
                dict(
                    op="coupled",
                    args=dict(waypoints=[dict(joint=[-1.2, -0.26]), {}, dict(joint=[1.2, 0.26])]),
                )
            ],
        )
        save(work / "constraints.json", cfg)
        save(work / "c2_contract.json", freeze(work))
        archived = self.root / "archive"
        archived.mkdir()
        for part, owner in plan["parts"].items():
            meshes[owner].export(archived / f"{part}.stl")
        result = evaluate(work, full=True, visual=False, archived_build=archived)
        checks = {r["stage"]: r for r in result["checks"]}
        self.assertFalse([r for r in result["checks"] if r.get("error")])
        for stage in ("geometry", "motion", "interface", "assembly", "coupled"):
            self.assertEqual(checks[stage]["status"], "pass", checks[stage])
        self.assertEqual(checks["motion_range"]["coverage"], "pass")
        self.assertEqual(checks["motion_range"]["status"], "unknown")
        self.assertEqual(checks["independent_c2"]["status"], "unknown")
        self.assertEqual(result["independent_c2"]["joints"][0]["fixed_play"], "not_run")
        replay = inspect_build(result["directory"])
        self.assertEqual(replay["status"], "pass")

    def test_staged_universal_checks_cross_against_fork(self):
        j = joint("universal")
        tip = [4.0, 0.0, 0.0]
        cross = (transform(j, [0.0, 0.5]) @ [*tip, 1])[:3]
        meshes = dict(frame=cube([20, 0, 0]), tip=cube(tip), cross=cube(cross))
        owners = dict(frame="frame", tip="tip", cross="tip")
        stages = {"joint": {"cross": 1}}
        self.assertEqual(motion(meshes, owners, j)["status"], "pass")
        row = motion(meshes, owners, j, stages)
        self.assertEqual(row["status"], "fail")
        self.assertEqual(row["findings"][0]["parts"], ["tip", "cross"])
        self.assertEqual(row["findings"][0]["position"], [0.0, 0.5])
        plan = dict(parts=owners, joint_stages=stages)
        self.assertEqual(
            coupled(meshes, plan, source(j), [{}, {"joint": [0.2, 0.5]}])["status"], "fail"
        )
        viewer = html(meshes, plan, source(j))
        self.assertIn("joint [1]", viewer)
        self.assertIn("joint [2]", viewer)
        for bad in ({"tip": 1, "cross": 1}, {"cross": 0}, {"frame": 1}, {"cross": 2}):
            with self.assertRaises(ValueError):
                validate_stages(dict(plan, joint_stages={"joint": bad}), source(j))

    def test_contact_does_not_certify_or_falsify(self):
        j = joint("planar")
        meshes = dict(frame=cube([0, 0, 1], 1), tip=cube([0, 0, 0], 1))
        row = motion(meshes, dict(frame="frame", tip="tip"), j)
        self.assertEqual(row["status"], "unknown")
        self.assertIsNone(row["findings"][0]["certified_gap_lower_mm"])

    def test_scalar_ancestor_preserves_descendants(self):
        slider = dict(
            type="prismatic",
            limits=[0, 2],
            axis=[1, 0, 0],
            origin_mm=[0, 0, 0],
            name="slide",
            parent="base",
            child="frame",
        )
        src = dict(links={"base": {}, "frame": {}, "tip": {}}, joints=[slider, joint("universal")])
        owners = {n: n for n in src["links"]}
        meshes = dict(base=cube([2, 0, 0]), frame=cube([20, 0, 0]), tip=cube([0, 0, 0]))
        solids = {n: solid(m) for n, m in meshes.items()}
        d = SurfaceDistances()
        motions = check_motion(meshes, owners, src, solids, d)
        self.assertEqual(motions[0]["status"], "fail")
        self.assertEqual(motions[1]["status"], "pass")
        rows = evaluate_ranges(
            meshes, owners, src, solids, d, motions, policies(src), geometry="pass", full=False
        )
        self.assertEqual([r["joint"] for r in rows], ["slide", "joint"])
        self.assertEqual([r["coverage"] for r in rows], ["fail", "pass"])
