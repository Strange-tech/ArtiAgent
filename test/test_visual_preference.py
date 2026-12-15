"""Action boundary tests with small archived solids. No external model or CAD worker."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import trimesh
from PIL import Image

from examples.generation import fixture
from generation import session
from modeling.export import save
from synthesis.source import prepare


def archived_build(root, w, full):
    (w / "runs").mkdir(exist_ok=True)
    d = Path(tempfile.mkdtemp(prefix="build-", dir=w / "runs"))
    plan = session.read(w / "plan.json")
    save(d / "plan.json", plan)
    save(d / "source.json", session.read(w / "source.json"))
    width = 2 if "variant" in (w / "design.py").read_text() else 1
    trimesh.creation.box([2,2,2]).export(d / "base.stl")
    trimesh.creation.box([width,2,2]).apply_translation([5,0,0]).export(d / "arm.stl")
    checks = [
        dict(stage="geometry", status="pass"),
        dict(stage="assembly", status="pass", part="arm"),
        dict(stage="motion", status="pass", joint="pivot"),
        dict(stage="motion_range", status="unknown", joint="pivot", coverage="pass"),
    ]
    report = dict(
        directory=str(d), status="incomplete", input_revision=session.revision(w),
        renders=[dict(part=name) for name in plan["parts"]], checks=checks,
    )
    save(d / "report.json", report)
    save(w / "report.json", report)
    return dict(candidate=w.name, status="incomplete", checks={"geometry/pass":1},
                revision=report["input_revision"], report=str(d / "report.json"),
                report_sha256=session.digest((d/"report.json").read_bytes()),
                build_sha256=session.tree(d), automatic_checks="incomplete")


def sheet(a, b, joint, path):
    if joint != "pivot":
        raise ValueError("Unknown joint")
    Image.new("L", (24, 16)).save(path)
    return dict(views=["joint", "side"])


class VisualPair(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        base = Path(temp.name).resolve()
        self.root = base / "session"
        urdf = base / "pair.urdf"
        v = '<visual><geometry><box size=".002 .002 .002"/></geometry></visual>'
        urdf.write_text(f'<robot name="test"><link name="base">{v}</link><link name="arm">{v}</link>'
                        '<joint name="pivot" type="continuous"><parent link="base"/><child link="arm"/>'
                        '<origin xyz=".005 0 0"/></joint></robot>')
        prepare(urdf, base / "prepared")
        contract = fixture("contract")
        contract["tests"] = []
        self.anchor = session.init(self.root, base/"prepared", contract)["anchor"]
        self.enterContext(patch("generation.session.build", side_effect=archived_build))
        self.enterContext(patch("verification.refinement.preference_views.render_pair", side_effect=sheet))
        self.enterContext(patch("generation.preferences.secrets.randbelow", return_value=1))
        self.recipe = fixture("design")
        self.run_action("submit", **self.recipe)

    def run_action(self, op, **params):
        return session.call(self.root, self.anchor, op, params)["result"]

    def pair(self):
        first = self.run_action("compile")
        self.assertNotIn("visual_pair", first)
        self.run_action("revise", **dict(self.recipe, design=self.recipe["design"]+"\n# variant"))
        second = self.run_action("compile")
        self.assertEqual(first["candidate"], second["candidate"])
        return first, second, second["visual_pair"]

    def vote(self, pair, **override):
        args = dict(pair_id=pair["pair_id"], choice="A", view="side",
                    location="arm front edge", reason="continuous radius", suggestion="retain the radius")
        return self.run_action("assess_preference", **{**args, **override})

    def test_anonymous_pair_bound_to_builds_and_advisory_only(self):
        first, second, p = self.pair()
        self.assertNotIn("order", p)
        self.assertNotIn("_binding", p)
        self.assertEqual(p["joint"], "pivot")
        v = self.vote(p)
        self.assertEqual(v["labels"], dict(A=second["snapshot"], B=first["snapshot"]))
        self.assertEqual(v["recommended_snapshot"], second["snapshot"])
        self.assertEqual(v["recommendation"]["choice"], "advance")
        for r in (first, second):
            self.assertEqual(session.tree(Path(r["report"]).parent), r["build_sha256"])
        with self.assertRaisesRegex(ValueError, "already"):
            self.vote(p)
        out = session.review(self.root, self.anchor)
        self.assertFalse(out["current_verification"])
        self.assertFalse(out["print_ready"])
        self.assertEqual(out["visual_preferences"][0]["location"], "arm front edge")
        self.assertEqual(out["visual_preferences"][0]["active_recipe"], "A")
        self.assertTrue(out["visual_preferences"][0]["image_intact"])
        self.assertNotIn("functional_assessment", out)

    def test_manual_tie_and_reject_incomplete_or_unknown(self):
        first, second, p = self.pair()
        for changes in (dict(choice="pass"),dict(suggestion=" "),dict(location=""),
                        dict(reason=""),dict(pair_id="unknown"),dict(view="endpoint")):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.vote(p, **changes)
        params = dict(before=first["snapshot"], after=second["snapshot"], joint="pivot")
        for change in (dict(before="x"), dict(before=second["snapshot"]), dict(joint="bad")):
            with self.assertRaises(ValueError):
                self.run_action("visual_pair", **{**params, **change})
        q = self.run_action("visual_pair", **params)
        self.assertNotEqual(q["pair_id"], p["pair_id"])
        v = self.vote(q, choice="tie", suggestion="keep this detail")
        self.assertIsNone(v["preferred_snapshot"])
        self.assertEqual(v["recommended_snapshot"], first["snapshot"])
        self.assertEqual(self.run_action("design")["design"], self.recipe["design"]+"\n# variant")

    def test_view_cannot_change_the_verified_hash(self):
        first, second, p = self.pair()
        verified = self.run_action("verify")
        params = dict(before=first["snapshot"], after=second["snapshot"], joint="pivot")
        self.vote(self.run_action("visual_pair", **params))
        status = session.review(self.root, self.anchor)
        self.assertTrue(status["current_verification"])
        self.assertEqual(status["report_sha256"], verified["report_sha256"])
        self.assertEqual(status["automatic_checks"], "incomplete")
        Path(status["visual_preferences"][0]["image"]).write_bytes(b"modified")
        updated = session.review(self.root, self.anchor)
        self.assertFalse(updated["visual_preferences"][0]["image_intact"])
        self.assertTrue(updated["current_verification"])

    def test_stale_and_tampered_evidence(self):
        a, b, p = self.pair()
        image = Path(p["image"])
        saved = image.read_bytes()
        image.write_bytes(b"changed")
        with self.assertRaisesRegex(ValueError, "image changed"):
            self.vote(p)
        image.write_bytes(saved)
        asset = Path(a["report"]).parent/"base.stl"
        asset.write_bytes(b"changed")
        with self.assertRaisesRegex(ValueError, "evidence changed"):
            self.vote(p)
        self.run_action("revise", **self.recipe)
        with self.assertRaisesRegex(ValueError, "Candidate changed"):
            self.vote(p)

    def test_same_geometry_and_control(self):
        self.run_action("compile")
        self.run_action("revise", **dict(self.recipe, design=self.recipe["design"]+"\n# comment"))
        self.assertNotIn("visual_pair", self.run_action("compile"))
        with patch("generation.control.enabled", return_value=True):
            for action in ("visual_pair", "assess_preference"):
                with self.assertRaisesRegex(ValueError, "C2-only"):
                    self.run_action(action)
