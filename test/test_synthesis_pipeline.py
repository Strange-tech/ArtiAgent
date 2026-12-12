"""Analytic guide responses, selection, reporting and real mesh path replay."""

import json
import unittest
from unittest.mock import patch

import numpy as np
import trimesh

from synthesis.analysis import summary
from synthesis.mechanisms import optional_stops, rank
from verification.source_replay import feedback, replay


def path(name, t=(0, 0, 0), r=(0, 0, 0)):
    return dict(
        id=name,
        role="off_target",
        state="clear",
        translation_mm=list(t),
        rotation_deg=list(r),
    )


def motion(*paths):
    return dict(
        state="screened",
        paths=list(paths),
        moving=["arm"],
        stationary=["base"],
        needs=[dict(kind="test", directions=[], evidence=[p["id"] for p in paths])],
    )


def site(kind="pivot", z=(-2, 2)):
    size = "shaft_radius_mm" if kind == "pivot" else "rail_half_width_mm"
    return dict(
        id="a",
        kind=kind,
        center_local_mm=[0, 0, 0],
        center_world_mm=[0, 0, 0],
        axial_interval_mm=list(z),
        bounds={size: [0.5, 6], "wall_mm": 1.0},
        evidence={},
    )


class Pipeline(unittest.TestCase):
    def test_axial_capture_costs_an_extra_function(self):
        a = path("drift", [1, 0, 0])
        b = path("exit", [0, 0, 1])

        def choose(*paths):
            return rank(dict(type="revolute"), motion(*paths), [site()], [0.15, 0.85])[
                "candidates"
            ][0]

        self.assertEqual(choose(a)["family"], "journal")
        self.assertEqual(choose(b)["family"], "thrust_faces")
        self.assertEqual(choose(a, b)["family"], "captured_pivot")
        self.assertFalse(choose(a, b)["unresolved"])

    def test_square_slide_size_changes_roll_response(self):
        # At 3 degrees a 0.5 mm half-width consumes only 0.0255 mm.
        # The larger admissible section can intercept the same pure roll.
        m = motion(path("roll", r=[0, 0, 3]))
        s = site("guide")

        def choose():
            return rank(dict(type="prismatic"), m, [s], [0.15, 0.85])

        best = choose()["candidates"][0]
        self.assertEqual(best["family"], "keyed_slide")
        self.assertGreater(best["evaluated_core_mm"]["a"], 2.9)
        self.assertGreater(best["closure_mm"]["roll"], 0.15)
        s["bounds"]["rail_half_width_mm"][1] = 2
        self.assertFalse(choose()["candidates"])

    def test_contact_at_gap_and_missing_site_are_inconclusive(self):
        for sites in ([site()], []):
            r = rank(
                dict(type="continuous"),
                motion(path("touch", [0.15, 0, 0])),
                sites,
                [0.15, 0.85],
            )
            self.assertEqual(r["state"], "unknown")
            self.assertFalse(r["verified"])

    def test_tab_position_accounts_for_both_ends_and_wall(self):
        stops = optional_stops(
            dict(type="prismatic", limits=[-1, 3]),
            dict(limit_overtravel=["+tz"]),
            [site("guide", (-4, 4))],
        )
        option = stops[0]["options"][0]
        self.assertEqual(option["rest_tab_center_z_mm"], [-1.5, -0.5])
        self.assertEqual(option["example_fixed_faces_z_mm"], [-2.5, 2.5])

    def test_replay_world_frame_and_unknown_ownership(self):
        # Local x points along world y. A second rigid connector follows base.
        matrix = np.eye(4)
        matrix[:2, :2] = [[0, -1], [1, 0]]
        matrix[:3, 3] = [20, 15, 30]
        m = motion(path("hit", [3, 0, 0]), path("escape", [-3, 0, 0]))
        analysis = dict(
            joints=[
                dict(
                    joint="j",
                    joint_type="prismatic",
                    motion=m,
                    local_to_world=matrix.tolist(),
                )
            ]
        )
        meshes = {
            n: trimesh.creation.box().apply_translation([20, y, 30])
            for n, y in [("body", 25), ("moving", 15), ("cap", 17)]
        }
        owners = dict(body="base", moving="arm", cap="base")
        answer = replay(meshes, owners, analysis)
        one = feedback(answer)["joints"][0]
        self.assertEqual(one["surviving"], ["escape"])
        self.assertAlmostEqual(
            one["counterexamples"][0]["landmark"]["lower_bound_mm"], 3.0
        )
        self.assertEqual(one["blocked"], ["hit"])
        self.assertEqual(
            answer["joints"][0]["paths"][0]["witness"]["parts"], ["moving", "cap"]
        )
        owners["cap"] = "unknown"
        self.assertEqual(
            replay(meshes, owners, analysis)["joints"][0]["state"], "unknown"
        )
        del meshes["cap"]
        self.assertEqual(replay(meshes, owners, analysis)["state"], "unknown")

    def test_landmark_ignores_intended_rotation(self):
        from verification.source_replay import landmark_bound

        meshes = {"cover": trimesh.creation.box().apply_translation([12, 0, 0])}

        def bound(r):
            return landmark_bound(
                meshes, ["cover"], np.eye(4), path("test", r=r), False
            )["lower_bound_mm"]

        self.assertAlmostEqual(bound([0, 0, 50]), 0.0)
        self.assertGreater(bound([0, 10, 50]), 1.0)

    def test_refresh_uses_active_grants(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory

        from generation.session import source_analysis

        with TemporaryDirectory() as root:
            r = Path(root)
            (r / "seed").mkdir()
            (r / "seed/constraints.json").write_text(
                json.dumps(dict(edit_region=dict(boxes_mm=[])))
            )
            grant = dict(links=["body"], box_mm=[[0, 0, 0], [1, 1, 1]])
            with (
                patch("verification.refinement.region_expansion.grants", return_value=[grant]),
                patch(
                    "synthesis.analysis.analyze", return_value=dict(joints=[])
                ) as analyze,
            ):
                self.assertEqual(source_analysis(r), summary(dict(joints=[])))
                self.assertEqual(
                    analyze.call_args.kwargs["region"]["link_boxes_mm"]["body"],
                    [grant["box_mm"]],
                )
