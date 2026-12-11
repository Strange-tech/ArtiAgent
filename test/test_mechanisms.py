import unittest
from synthesis.parameters import journal_fit
from verification.validation import blockers
from verification.physics import physical_evidence


class MechanismTests(unittest.TestCase):
    def test_diameter_error_and_radial_gap(self):
        result = journal_fit(10, [0.2, 0.5], [-0.05, 0.05], [-0.15, -0.05])
        self.assertTrue(result["feasible"])
        self.assertAlmostEqual(result["bore_mm"], 10.8)
        for actual, expected in zip(result["radial_gap_bounds_mm"], [0.3, 0.4]):
            self.assertAlmostEqual(actual, expected)

    def test_envelope_and_infeasible_tolerances(self):
        self.assertAlmostEqual(
            journal_fit(10, [0.2, 0.5], [0, 0], [0, 0.1], 10.6)["bore_mm"], 10.5
        )
        self.assertFalse(
            journal_fit(10, [0.2, 0.5], [0, 0], [0, 0.1], 10.45)["feasible"]
        )
        self.assertFalse(journal_fit(10, [0.2, 0.21], [-0.1, 0.1], [0, 0])["feasible"])
        with self.assertRaises(ValueError):
            journal_fit(10, [0.2, 0.5], [0.1, -0.1], [0, 0])

    def test_unknown_motion_blocks_acceptance(self):
        report = dict(
            renders=[{}, {}],
            status="incomplete",
            checks=[dict(stage="motion", status="unknown")],
        )
        self.assertTrue(blockers(report))
        self.assertEqual(physical_evidence()["status"], "unknown")
