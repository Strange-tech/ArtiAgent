import unittest, tempfile
from pathlib import Path
from unittest.mock import patch
from generation import session
from verification import feedback
from verification.refinement import grid, ranking
from modeling.export import save

ROOT = Path(__file__).resolve().parents[1]


class Architecture(unittest.TestCase):
    def test_frozen_code_includes_each_research_package(self):
        with patch.object(
            session, "fingerprint", side_effect=lambda root, files: set(files)
        ):
            paths = session.code()
        for path in (
            "synthesis/geometry_query.py",
            "verification/finite_motion/search.py",
            "verification/range_witnesses.py",
            "verification/feedback.py",
            "verification/refinement/guidance.py",
            "verification/refinement/counterexample.py",
            "verification/refinement/ranking.py",
            "modeling/sandbox.py",
            "skills/modeling.md",
            "skills/refinement.md",
            "main.py",
        ):
            self.assertIn(ROOT / path, paths)

    def test_refinement_cannot_replace_independent_evidence(self):
        import copy

        report = dict(status="failure", checks=[dict(stage="geometry", status="fail")],
                      independent_c2=dict(status="unknown"))
        before = copy.deepcopy(report)
        with tempfile.TemporaryDirectory() as folder, patch.object(
            feedback, "current", side_effect=ValueError("missing solid")
        ):
            root = Path(folder)
            fields = feedback.for_candidate(root, root, report, full=True, guided=True)
            self.assertEqual(fields["refinement"]["tasks"][0]["action"], "restore_complete_geometry")
            self.assertFalse(set(fields).intersection(report))
            self.assertNotIn("draft_detours", fields)
            with patch("verification.refinement.guidance.feedback") as advise:
                bare = feedback.for_candidate(root, root, report, full=True, guided=False)
                advise.assert_not_called()
            self.assertNotIn("refinement", bare)
            self.assertEqual(bare["source_replay"]["state"], "withheld")
        self.assertEqual(report, before)

    def test_study_snapshot_includes_the_merged_package(self):
        from examples.loop.run import snapshot

        with tempfile.TemporaryDirectory() as folder:
            sdk = Path(folder) / "sdk"
            snapshot(sdk)
            self.assertFalse((sdk / "optimization").exists())
            self.assertTrue((sdk / "verification/refinement/step_refinement.py").is_file())
            with patch.object(session, "ROOT", sdk):
                frozen = session.code()
            self.assertEqual(frozen, session.code())

    def test_dispatch_keeps_snapshot_and_host_selection(self):
        with tempfile.TemporaryDirectory() as d:
            r = Path(d)
            (r / "seed").mkdir()
            save(r / "seed/constraints.json", {})
            (r / "current").write_text("candidate-old")
            (r / "candidate-old").mkdir()
            with patch.object(session, "design_of", return_value=("part", {})):
                with patch.object(ranking, "consider", return_value={}) as compare:
                    session.dispatch(
                        r,
                        "fabrication",
                        "compare_design",
                        dict(joint="j", family="f", rationale="reason"),
                    )
                    self.assertEqual(
                        compare.call_args.args[3],
                        session.key(dict(design="part", plan={})),
                    )
                with patch.object(
                    grid,
                    "optimize",
                    return_value={"best": {"candidate": "candidate-new"}},
                ):
                    session.dispatch(
                        r,
                        "fabrication",
                        "optimize",
                        dict(template="@a@", grid={"a": [1]}),
                    )
                    self.assertEqual((r / "current").read_text(), "candidate-new")

    def test_grid_keeps_finite_numeric_substitution_and_ranking(self):
        def build(root, name, full):
            self.assertFalse(full)
            return dict(candidate=name, score=[float(name)])

        def candidate(root, text, plan):
            return text

        result = grid.optimize(None, {}, "@a@", {"a": [3, 1]}, candidate, build)
        self.assertEqual(result["best"]["candidate"], "1")
        with self.assertRaises(ValueError):
            grid.optimize(None, {}, "@a@", {"a": [float("inf")]}, candidate, build)
