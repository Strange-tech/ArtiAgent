import unittest, tempfile
from pathlib import Path
from unittest.mock import patch
from generation import session
from optimization import grid, refinement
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
            "optimization/counterexample.py",
            "optimization/refinement.py",
            "modeling/sandbox.py",
            "skills/modeling.md",
            "main.py",
        ):
            self.assertIn(ROOT / path, paths)

    def test_dispatch_keeps_snapshot_and_host_selection(self):
        with tempfile.TemporaryDirectory() as d:
            r = Path(d)
            (r / "seed").mkdir()
            save(r / "seed/constraints.json", {})
            (r / "current").write_text("candidate-old")
            (r / "candidate-old").mkdir()
            with patch.object(session, "design_of", return_value=("part", {})):
                with patch.object(refinement, "consider", return_value={}) as compare:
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
