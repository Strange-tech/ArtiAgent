"""Synthetic contact archives with analytically known assembly-space transforms."""

import copy
import json
import math
import unittest

import numpy as np

from verification.mechanism_trace import compare_trajectories, replay_witness


def joint(name, parent, child, axis, limit, kind="revolute"):
    return dict(name=name, type=kind, parent=parent, child=child,
                origin_mm=[9., 2., -4.], axis=axis, limits=[-limit, limit])


def rotate(angle, axis):
    """Quaternion and translation for an off-origin pin on the Y or Z axis."""
    c, s = math.cos(angle), math.sin(angle)
    sn, cs = math.sin(angle / 2), math.cos(angle / 2)
    if axis == "z":
        return [9*(1-c)+2*s, 2*(1-c)-9*s, 0., cs, 0., 0., sn]
    return [9*(1-c)+4*s, 0., -4*(1-c)+9*s, cs, 0., sn, 0.]


def frame(t, d, *, scale=1., lateral=0., bias=0.):
    """The input drives the linear carriage, whose payload also tilts."""
    q = math.radians(d)
    x = d / 90. * scale
    tilt = q / 16. + bias
    output = rotate(tilt, "y")
    output[0] += x
    output[1] += lateral
    return dict(t=t, q=d, poses={
        "root": [0., 0., 0., 1., 0., 0., 0.],
        "hub": rotate(q, "z"),
        "nut": [x, 0., 0., 1., 0., 0., 0.],
        "beam": output,
    })


def drive(sign=1, *, n=1, **kw):
    angles = [0., 0.]
    for _ in range(n):
        for goal in (720*sign, -720*sign, 0.):
            angles.extend(np.linspace(angles[-1], goal, 17)[1:])
    return dict(joint="wheel", unit="deg", phase="drive", drive_started=True,
                drive_start_s=.01, settled_frame=1, cycles_completed=n,
                direction="positive" if sign > 0 else "negative", outcome="traversed",
                driven_contact_steps=100, peak_load=.005, reason=None,
                trace=[frame(i*.01, d, **kw) for i, d in enumerate(angles)])


class MechanismTraceTest(unittest.TestCase):
    def setUp(self):
        joints = [
            joint("wheel", "base", "knob", [0, 0, 1], 4*math.pi),
            joint("feed", "base", "slider", [1, 0, 0], 8., "prismatic"),
            joint("lift", "slider", "arm", [0, 1, 0], math.pi / 4),
            joint("unrelated", "base", "other", [0, 1, 0], math.pi),
        ]
        self.source = dict(links=["base", "knob", "slider", "arm", "other"], joints=joints)
        m = dict(base="root", knob="hub", slider="nut", arm="beam", other="unused")
        self.spec = dict(
            fixture="root", cycles=1, bidirectional=True,
            targets=[dict(j, parent=m[j["parent"]], child=m[j["child"]]) for j in joints],
        )
        self.mechanism = dict(
            name="lift", driver="wheel", followers=["feed", "lift"], outputs=["lift"],
            waypoints=[dict(wheel=s*4*math.pi, feed=s*8., lift=s*math.pi/4) for s in (1., 0., -1.)],
        )

    def compare(self, trials):
        report = compare_trajectories(self.source, self.mechanism, self.spec, trials)
        json.dumps(report, allow_nan=False)
        return report

    def test_two_turn_two_cycle_drive_with_offsets_and_unrelated_joint(self):
        self.spec["cycles"] = 2
        self.mechanism["required_cycles"] = 2
        runs = [drive(n=2), drive(-1, n=2)]
        # The same pose may flip quaternion signs.
        for f in runs[0]["trace"][::2]:
            h = f["poses"]["hub"]
            h[3:] = [-v for v in h[3:]]
        report = self.compare(runs)
        self.assertEqual(report["status"], "pass", report.get("reason"))
        self.assertFalse(report["witnesses"])
        for row in report["trials"]:
            self.assertEqual(row["crossed"], 6)
            x = row["joints"]["lift"]
            self.assertAlmostEqual(x["peak_position_mm"], 0.)
            self.assertAlmostEqual(x["peak_rotation_deg"], 0.)
            self.assertAlmostEqual(x["legs"][-1]["observed"], 0.)
            self.assertNotIn("unrelated", row["joints"])

    def test_full_driver_does_not_excuse_missing_or_inverse_response(self):
        for scale, reason in [(0., "No follower movement"), (-1., "Reversed follower")]:
            report = self.compare([drive(scale=scale), drive(-1)])
            self.assertEqual(report["status"], "fail")
            self.assertTrue(any(r["reason"] == reason for r in report["findings"]))
            self.assertTrue(any(not w["measurement_only"] for w in report["witnesses"]))

    def test_spatial_offset_measured_without_default_limit_and_replayed(self):
        runs = [drive(), drive(-1, lateral=2.5)]
        report = self.compare(runs)
        self.assertEqual(report["status"], "pass")
        w = report["witnesses"][0]
        self.assertEqual(w["signal"], "position_mm")
        self.assertTrue(w["measurement_only"])
        self.assertAlmostEqual(w["error"]["position_mm"], 2.5)
        self.mechanism["tolerances"] = {"lift": dict(position_mm=2.)}
        report = self.compare(runs)
        self.assertEqual(report["status"], "fail")
        w = report["witnesses"][0]
        self.assertFalse(w["measurement_only"])
        r = replay_witness(self.source, self.mechanism, self.spec, runs, w)
        self.assertEqual(r["status"], "replayed")
        changed = copy.deepcopy(runs)
        changed[1]["trace"][w["frame"]]["poses"]["beam"][1] = 0.
        self.assertEqual(replay_witness(self.source, self.mechanism, self.spec,
                                        changed, w)["status"], "unknown")

    def test_no_default_endpoint_limit_and_explicit_angular_bound(self):
        runs = [drive(bias=math.radians(2)), drive(-1)]
        report = self.compare(runs)
        self.assertEqual(report["status"], "unknown")
        self.assertAlmostEqual(report["trials"][0]["joints"]["lift"]["lower_shortfall"], 2.)
        self.mechanism["tolerances"] = {"lift": dict(rotation_deg=2.5)}
        self.assertEqual(self.compare(runs)["status"], "pass")
        self.mechanism["tolerances"]["lift"]["rotation_deg"] = 1.95
        self.assertEqual(self.compare(runs)["status"], "fail")

    def test_settling_no_drive_and_partial_or_missing_drive(self):
        row = drive()
        row.update(phase="settling", outcome="inconclusive", peak_load=0., drive_started=False,
                   reason="Contact resolution", trace=[frame(0, 0), frame(.01, 26.)])
        report = self.compare([row, drive(-1)])
        self.assertEqual(report["status"], "unknown")
        self.assertIsNone(report["trials"][0]["joints"]["feed"]["drive_start"])
        self.assertFalse(report["witnesses"])
        self.assertEqual(report["findings"][0]["kind"], "no_drive")

        row = drive()
        row.update(trace=row["trace"][:6], outcome="partial", cycles_completed=0)
        self.assertEqual(self.compare([row, drive(-1)])["status"], "unknown")
        self.assertTrue(any(w["signal"] == "driver_travel" for w in self.compare([row])["witnesses"]))
        self.assertEqual(self.compare([drive()])["status"], "unknown")
        self.assertEqual(self.compare([])["status"], "unknown")

    def test_timeout_samples_do_not_trigger_failure_even_with_limits(self):
        row = drive(bias=0.4)
        row.update(outcome="inconclusive", cycles_completed=0, reason="Trial time budget exhausted",
                   termination={"kind": "timeout"})
        row["trace"] = row["trace"][:8]
        self.mechanism["tolerances"] = {"lift": {"rotation_deg": 0.1}}
        runs = [row, drive(-1)]
        report = self.compare(runs)
        self.assertEqual(report["status"], "unknown")
        w, = report["witnesses"]
        self.assertTrue(w["measurement_only"])
        self.assertGreater(w["frame"], 1)
        self.assertEqual(replay_witness(self.source, self.mechanism, self.spec, runs, w)["status"], "replayed")
        row["termination"]["kind"] = "penetration"
        self.assertFalse(self.compare(runs)["witnesses"])

    def test_settling_is_not_powered_motion(self):
        row = drive()
        row["drive_start_s"] = row["trace"][17]["t"]
        report = self.compare([row, drive(-1)])
        self.assertEqual(report["status"], "unknown")
        x = report["trials"][0]["joints"]["feed"]
        self.assertAlmostEqual(x["settling_change"], 8.)
        self.assertAlmostEqual(x["drive_start"]["q"], 8.)
        self.assertAlmostEqual(x["driven_range"][0], -16.)
        self.assertAlmostEqual(x["expected_end_minus_start"], -8.)
        self.assertAlmostEqual(x["peak_response_error"], 0.)
        self.assertEqual(report["trials"][0]["crossed"], 0)

    def test_reject_corrupt_or_incomplete_archives(self):
        for field, value in (("q", 20.), ("poses", {}), ("t", float("nan"))):
            trial = drive()
            trial["trace"][2][field] = value
            self.assertEqual(self.compare([trial, drive(-1)])["status"], "unknown")
        self.assertEqual(self.compare([drive(), drive()])["status"], "unknown")
        self.assertEqual(self.compare([drive(), dict(drive(-1), trace=[])])["status"], "unknown")

