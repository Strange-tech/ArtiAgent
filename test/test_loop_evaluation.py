from pathlib import Path
import json
import tempfile
import unittest

from examples.loop.evaluate import archived, attempts
from generation.session import tree
from verification.incremental import digest


class Selection(unittest.TestCase):
    def test_rejected_first_attempt_is_never_replaced(self):
        selected = dict(report="selected")
        events = [
            dict(op="submit"),
            dict(op="compile", error="rejected"),
            dict(op="compile", result=dict(report="later")),
            dict(op="verify", result=selected),
        ]
        review = dict(current_verification=True, audit_head="end", report="selected")
        first, last = attempts(events, review, "end")
        self.assertIsNone(first[1])
        self.assertIn("rejected", first[2])
        self.assertEqual(last[1], selected)
        self.assertIsNone(attempts(events, review, "stale")[1][1])
        self.assertIsNone(attempts(events, dict(review, report="other"), "end")[1][1])

    def test_grid_first_trial_never_best_trial(self):
        e = dict(
            op="optimize", result=dict(trials=[dict(report="bad"), dict(report="best")])
        )
        first, last = attempts([e], {}, "head")
        self.assertEqual(first[1]["report"], "bad")
        self.assertIsNone(last[1])
        self.assertIsNone(
            attempts([dict(op="repair", result=dict(trials=[])), e], {}, "head")[0][1]
        )

    def test_replaced_mesh_rejected_even_if_report_unchanged(self):
        with tempfile.TemporaryDirectory() as t:
            root = Path(t)
            b = root / "build"
            b.mkdir()
            p = b / "report.json"
            p.write_text(json.dumps(dict(directory=str(b))))
            mesh = b / "part.stl"
            mesh.write_bytes(b"original")
            entry = dict(
                report=str(p),
                report_sha256=digest(p.read_bytes()),
                build_sha256=tree(b),
            )
            self.assertEqual(archived(root, entry)["directory"], str(b))
            mesh.write_bytes(b"replaced")
            with self.assertRaisesRegex(ValueError, "build changed"):
                archived(root, entry)
