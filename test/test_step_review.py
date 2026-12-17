"""A beautiful but infeasible repair cannot be selected, nor can a changed export."""
import json
import tempfile
import unittest
from pathlib import Path

from verification.refinement.step_review import fingerprint, publish, rank


class StepReviewTests(unittest.TestCase):
    @staticmethod
    def row(verified=True, outline=0., stations=0, volume=10.):
        return dict(status='repaired_in_tested_domain' if verified else 'candidate_unresolved',
                    worst_outline_pct=outline,extra_axial_stations=stations,
                    worst_visible_pct=.01,changed_stock_mm3=volume)

    def test_feasibility_before_profile_and_material(self):
        review=dict(options={'incomplete':self.row(False),'pad':self.row(stations=2),
                             'integral':self.row(volume=50.)})
        self.assertEqual(rank(review),'integral')
        review['options']['integral']['worst_outline_pct']=1.
        self.assertEqual(rank(review),'pad')
        self.assertIsNone(rank(dict(options={'incomplete':self.row(False)})))

    def test_publication_requires_verified_unchanged_export(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)
            candidate=folder/'options/patch'
            candidate.mkdir(parents=True)
            shape=candidate/'body.step'
            shape.write_bytes(b'original')
            (folder/'before.json').write_text('{}')
            row=dict(self.row(),fingerprint=fingerprint(candidate))
            (folder/'review.json').write_text(json.dumps(dict(options={'patch':row,'unknown':self.row(False)})))
            with self.assertRaisesRegex(ValueError,'verified option'):
                publish(folder,'unknown','no evidence','agent')
            shape.write_bytes(b'different')
            with self.assertRaisesRegex(ValueError,'changed'):
                publish(folder,'patch','looks acceptable','agent')
            self.assertFalse((folder/'selected').exists())
            shape.write_bytes(b'original')
            reason='保留原有支座 ⚙'
            first=publish(folder,'patch',reason,'agent')
            self.assertEqual(first,json.loads((folder/'selected/decision.json').read_bytes()))
            self.assertEqual(first,publish(folder,'patch',reason,'agent'))
            self.assertEqual((folder/'selected/body.step').read_bytes(),b'original')
            with self.assertRaisesRegex(ValueError,'already recorded'):
                publish(folder,'patch','other reason','agent')
