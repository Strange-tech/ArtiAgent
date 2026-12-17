import json
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
import trimesh

from verification.physics.replay_video import _samples, write_video


def trial():
    # A 180 degree turn around [5,0,0] already has a +10 mm translation.
    rest = [0., 0., 0., 1., 0., 0., 0.]
    return dict(joint="axle", direction="negative", cycles_requested=3, cycles_completed=0,
                termination=dict(kind="timeout"), outcome="inconclusive", unit="deg",
                trace=[dict(t=0., q=0., poses=dict(base=rest, wheel=rest)),
                       dict(t=.02, q=-5., poses=dict(base=rest, wheel=rest)),
                       dict(t=.20, q=-180., poses=dict(base=rest, wheel=[10., 0., 0., 0., 0., 0., -1.]))])


class ReplayTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.build = Path(temp.name)
        self.path = self.build / "simulation.mp4"
        (self.build / "dynamics").mkdir()
        self.names = {"base", "wheel"}
        parts = {name: name for name in self.names}
        spec = dict(bodies={name: dict(com_mm=[5., 0., 0.]) for name in parts}, fixture="base")
        self.record = dict(engine="MuJoCo", fixture="base", trials=[trial()])
        (self.build / "dynamics" / "inputs.json").write_text(json.dumps(spec))
        (self.build / "dynamics" / "trials.json").write_text(json.dumps(self.record))
        (self.build / "plan.json").write_text(json.dumps(dict(parts=parts)))
        for name in parts:
            mesh = trimesh.creation.box([3, 2, 1])
            if name == "wheel":
                mesh.apply_translation([6, 0, 0])
            mesh.export(self.build / (name + ".stl"))

    def test_archived_pose_includes_com_correction(self):
        samples, poses = _samples(trial(), self.names)
        self.assertEqual([f["t"] for f in samples], [0., .02, .02, .20, .20])
        np.testing.assert_allclose(poses["wheel"][-1] @ [6., 0., 0., 1.], [4., 0., 0.])
        np.testing.assert_allclose(poses["base"][-1] @ [6., 0., 0., 1.], [6., 0., 0.])

    def test_invalid_samples(self):
        for key, value in [("t", 0.), ("poses", {}), ("t", float("nan"))]:
            t = trial()
            t["trace"][1][key] = value
            with self.assertRaises(ValueError):
                _samples(t, self.names)

    def test_missing_trace(self):
        (self.build / "dynamics" / "trials.json").unlink()
        with self.assertRaises(FileNotFoundError):
            write_video(self.build, self.path)
        self.assertFalse(self.path.exists())

    @patch("verification.physics.replay_video.shutil.which", return_value=None)
    def test_missing_encoder(self, _):
        with self.assertRaisesRegex(FileNotFoundError, "FFmpeg"):
            write_video(self.build, self.path)
        self.assertFalse(self.path.exists())

    @unittest.skipUnless(all(shutil.which(exe) for exe in ("c++", "ffmpeg", "ffprobe")),
                         "C++ and FFmpeg tools required for replay encode")
    def test_encode_silent_mp4(self):
        result = write_video(self.build, self.path)
        self.assertEqual(result["trials"][0]["outcome"], "inconclusive")
        media = json.loads(subprocess.check_output(
            ["ffprobe", "-v", "error", "-show_streams", "-of", "json", str(self.path)]
        ))
        self.assertEqual(len(media["streams"]), 1)
        stream = media["streams"][0]
        self.assertEqual(stream["codec_name"], "h264")
        self.assertEqual(int(stream["nb_frames"]), result["frames"])
        with self.assertRaises(FileExistsError):
            write_video(self.build, self.path)
