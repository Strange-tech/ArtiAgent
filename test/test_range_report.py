import csv
import math
import tempfile
import unittest
from pathlib import Path

from verification.range_report import write_report


class ReportTests(unittest.TestCase):
    def test_units_missing_and_coupled(self):
        joint = dict(
            joint="hinge", mode="bounded", unit="rad", required=[0, math.pi/2],
            tolerance=[0, 0.1], coverage="pass", nominal_status="unknown", status="fail",
            lower=dict(clear_extra=0, blocked_extra=0.05, blocking_pair=["a","b"]),
            upper=dict(clear_extra=math.pi, unrestricted=True),
            escape=dict(lower=dict(status="fail", extra=0.1, travel=-0.1)),
        )
        missing = dict(joint="drawer", mode="bounded", unit="mm", required=[0, 12])
        model = dict(case="01", title="</script>", method="run", directory="01/a b",
                     geometry="pass", ranges=[joint, missing])
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            write_report(out, [model])
            with (out / "ranges.csv").open(encoding="utf-8-sig") as f:
                hinge, drawer = csv.DictReader(f)
            self.assertEqual(float(hinge["required_upper"]), 90)
            self.assertEqual(hinge["upper_unrestricted"], "True")
            self.assertEqual(hinge["lower_clear_extra"], "")
            self.assertAlmostEqual(float(hinge["lower_escape_extra"]), math.degrees(0.1))
            self.assertEqual(hinge["lower_blocking_pair"], "a / b")
            self.assertEqual(float(drawer["required_upper"]), 12)
            self.assertEqual(drawer["status"], "unknown")
            html = (out / "index.html").read_text(encoding="utf-8")
            self.assertIn("01/a%20b/range.json", html)
            self.assertEqual(html.count("</script>"), 1)
            self.assertIn("|run|2|1|0|0|1|1|", (out / "README.md").read_text(encoding="utf-8"))

    def test_no_candidates(self):
        with tempfile.TemporaryDirectory() as tmp:
            write_report(tmp, [])
            self.assertIn("const records=[]", (Path(tmp) / "index.html").read_text(encoding="utf-8"))
