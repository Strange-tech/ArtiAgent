import copy
import json
import unittest

from verification.refinement.preference_policy import recommend


def candidate():
    return dict(
        status="incomplete", print_ready=False, renders=[{"part": "lid"}],
        checks=[
            dict(stage="geometry", status="pass"),
            dict(stage="motion", status="pass", joint="hinge"),
            dict(stage="motion_range", status="unknown", joint="hinge",
                 coverage="pass", mode="bounded", lower={"status": "pass"},
                 upper={"status": "pass"}, required=[0, 1], unit="rad"),
            dict(stage="assembly", status="pass", part="lid"),
            dict(stage="preservation", status="pass", link="base"),
        ],
    )


class PairwisePolicy(unittest.TestCase):
    def test_visual_choice_without_numeric_score_or_report_mutation(self):
        a, b = candidate(), candidate()
        a["appearance"] = dict(silhouette_pct=1)
        b["appearance"] = dict(silhouette_pct=6)
        originals = copy.deepcopy((a, b))
        for vote, expected in (("after", "advance"), ("before", "keep"), ("tie", "keep")):
            result = recommend(a, b, vote)
            self.assertEqual(result["choice"], expected)
            self.assertFalse(result["lost"])
            json.dumps(result, allow_nan=False)
        self.assertEqual((a, b), originals)
        with self.assertRaises(ValueError):
            recommend(a, b, "A")

    def test_visual_win_cannot_erase_a_pass_or_witness(self):
        for stage in ("geometry", "motion", "motion_range", "assembly", "preservation"):
            a, b = candidate(), candidate()
            row = next(r for r in b["checks"] if r["stage"] == stage)
            row["coverage" if stage == "motion_range" else "status"] = "unknown"
            self.assertEqual(recommend(a, b, "after")["choice"], "keep", stage)
            self.assertEqual(recommend(b, a, "before")["choice"], "review", stage)
        a, b = candidate(), candidate()
        b["refinement"] = {"prior_paths": [dict(status="clear", joint="hinge", side="lower")]}
        self.assertIn("hinge/lower", recommend(a, b, "after")["lost"])

    def test_unknown_route_for_drafts_vs_lost_slicing_evidence(self):
        a, b = candidate(), candidate()
        for r in (a, b):
            r["fabrication_route"] = dict(status="unknown", digital_status="pass",
                specimen_pending=["first_release"], gates=dict(first_release="unknown", slice="pass"))
        self.assertEqual(recommend(a, b, "after")["choice"], "advance")
        b["fabrication_route"]["gates"]["slice"] = "unknown"
        self.assertIn("route/slice", recommend(a, b, "after")["lost"])
        a, b = candidate(), candidate()
        a["checks"].extend([dict(stage="slice", status="pass")] * 2)
        b["checks"].extend([dict(stage="slice", status="pass"), dict(stage="slice", status="unknown")])
        self.assertIn("slice", recommend(a, b, "after")["lost"])

    def test_drive_and_diagnostic_evidence(self):
        a, b = candidate(), candidate()
        b["checks"].append(dict(stage="axial_escape", status="fail", diagnostic_only=True))
        self.assertEqual(recommend(a, b, "after")["choice"], "advance")
        b["physical_simulation"] = dict(status="simulated", summary={"hinge": "inconclusive"},
            trials=[dict(joint="hinge", outcome="partial")])
        self.assertIn("hinge/drive", recommend(a, b, "after")["lost"])
        a["physical_simulation"] = dict(status="simulated", summary={"hinge": "traversed"})
        b["physical_simulation"] = dict(status="not_run")
        self.assertIn("hinge/drive", recommend(a, b, "after")["lost"])
        self.assertEqual(recommend(b, a, "tie")["choice"], "review")

    def test_recheck_changed_route_and_missing_evidence(self):
        a, b = candidate(), candidate()
        b["checks"][3]["part"] = "shell"
        self.assertEqual(recommend(a, b, "after")["choice"], "review")
        b["checks"].pop(3)
        self.assertEqual(recommend(b, b, "after")["choice"], "review")
        b["checks"].append(dict(stage="assembly", status="fail", part="shell"))
        self.assertIn("assembly", recommend(a, b, "after")["lost"])
