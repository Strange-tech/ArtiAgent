"""C2 IDs refer to the original free-body trial, including after a revision."""
import json
from pathlib import Path
import tempfile
import unittest

from synthesis.mechanisms import resolve_mechanisms
from verification.mechanism_trace import compare_trajectories
from verification.witnesses import collect, locate, replay


class MechanismWitnesses(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.w = self.root / "candidate"
        self.build = self.w / "runs/build"
        (self.build / "dynamics").mkdir(parents=True)
        (self.root / "manifest.json").write_text('{"session": 1}')

    def register(self, *, locked=False):
        def pose(x, y=0):
            return [x, y, 0, 1, 0, 0, 0]

        joints = [dict(name=n, type="prismatic", parent="base", child=n,
                       origin_mm=[0, 0, 0], axis=[1, 0, 0], limits=[0, 4])
                  for n in ("feed", "deck")]
        self.source = dict(links=["base", "feed", "deck"], joints=joints)
        waypoints = [{}, dict(feed=4, deck=4)]
        host = dict(tests=[dict(op="coupled", args=dict(waypoints=waypoints))],
                    mechanisms=[dict(name="lift", topology="closed_loop", coupled_test=0,
                                     driver="feed", outputs=["deck"])])
        spec = dict(targets=joints, cycles=1, bidirectional=True)
        trial = dict(joint="feed", phase="drive", direction="positive", unit="mm",
                     drive_started=True, cycles_completed=1, outcome="traversed",
                     driven_contact_steps=10, peak_load=1.,
                     trace=[dict(t=i*.01, q=x, poses=dict(base=pose(0), feed=pose(x),
                              deck=pose(0 if locked else x, 2.5 if i == 1 else 0)))
                            for i, x in enumerate((0, 2, 4, 0))])
        for name, data in (("source", self.source), ("constraints", host),
                           ("dynamics/inputs", spec), ("dynamics/trials", dict(trials=[trial]))):
            (self.build / (name + ".json")).write_text(json.dumps(data))
        group, = resolve_mechanisms(self.source, host)
        result = compare_trajectories(self.source, group, spec, [trial])
        self.report = dict(checks=[], directory=str(self.build), input_revision="v1",
                           physical_simulation=dict(mechanism_tracking={"lift": result}))
        return collect(self.root, self.report, self.source)[0]

    def test_measurement_survives_revision_without_claiming_new_simulation(self):
        row = self.register()
        self.assertTrue(row["measurement_only"])
        self.assertEqual(row["error"]["position_mm"], 2.5)
        self.assertEqual(row["mechanism"], "lift")
        self.assertEqual(row["kind"], "mechanism_tracking")
        evidence = locate(self.root, row["witness_id"])
        self.assertEqual(row, collect(self.root, self.report, self.source)[0])
        (self.w / "report.json").write_text('{"input_revision":"v2"}')
        result = replay(self.w, evidence)
        self.assertEqual(result["status"], "replayed")
        self.assertEqual(result["revision"], "v1")
        self.assertEqual(result["frame"]["poses"]["deck"][1], 2.5)
        self.assertEqual(result["witness"]["time_s"], result["frame"]["t"])

    def test_stalled_follower_is_a_replayable_counterexample(self):
        row = self.register(locked=True)
        self.assertFalse(row["measurement_only"])
        result = replay(self.w, locate(self.root, row["witness_id"]))
        self.assertEqual(result["witness"]["reason"], "No follower movement")
        self.assertEqual(result["witness"]["error"]["coordinate"], -4)

    def test_reject_altered_archive_and_wrong_session(self):
        evidence = locate(self.root, self.register()["witness_id"])
        for name in evidence["archive_sha256"]:
            with self.subTest(name=name):
                path = self.build / name
                old = path.read_bytes()
                path.write_bytes(old + b" ")
                self.assertEqual(replay(self.w, evidence)["status"], "unknown")
                path.write_bytes(old)
        (self.root / "manifest.json").write_text('{"session": 2}')
        self.assertEqual(replay(self.w, evidence)["status"], "unknown")

    def test_refuse_invented_measurements(self):
        self.register()
        sample = self.report["physical_simulation"]["mechanism_tracking"]["lift"]["witnesses"][0]
        sample["error"]["position_mm"] *= 2
        with self.assertRaisesRegex(ValueError, "archived measurement"):
            collect(self.root, self.report, self.source)
