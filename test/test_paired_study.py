import unittest
from examples.loop.summary import summarize, tests


def row(**kw):
    base = dict(
        case="11",
        arm="guided",
        selection="first",
        availability="assessed",
        geometry="pass",
        interfaces="pass",
        preservation="pass",
        coverage="pass",
        nominal="pass",
        mode="bounded",
        assembly="pass",
        range="unknown",
        wall="fail",
        silhouette_pct="0.03",
        worst_view_pct="0.05",
        solid_xor_pct="1.6",
    )
    return dict(base, **kw)


class Paired(unittest.TestCase):
    def test_unknown_is_not_a_pass(self):
        x = tests(row())
        self.assertTrue(x["basic_stops_assembly"])
        self.assertFalse(x["range_pass"] or x["range_fail"])
        self.assertFalse(tests(row(coverage="fail"))["basic_stops_assembly"])
        self.assertFalse(tests(row(assembly="unknown"))["basic_stops_assembly"])
        self.assertFalse(tests(row(preservation="fail"))["basic_stops_assembly"])

    def test_spool_has_no_stop_requirement(self):
        x = tests(row(mode="continuous", nominal="unknown"))
        self.assertIsNone(x["finite_stops"])
        self.assertTrue(x["basic_stops_assembly"])

    def test_count_failed_first_and_pair_appearance(self):
        rows = [
            row(arm=a, selection=s)
            for a in ("c2_only", "guided")
            for s in ("first", "selected")
        ]
        rows[0].update(availability="missing", geometry="", silhouette_pct="")
        out = summarize(rows, ["11"])
        self.assertEqual(out[0]["n"], 1)
        self.assertEqual(out[0]["basic"], 0)
        self.assertEqual(out[2]["paired_median_silhouette_pct"], "")
        self.assertEqual(out[3]["paired_median_silhouette_pct"], 0.03)
