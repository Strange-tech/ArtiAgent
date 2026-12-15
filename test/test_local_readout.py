"""Short drive audits at nonzero starting positions, independent of MuJoCo."""
from copy import deepcopy
import json
import math
import unittest

from verification.physics.local_readout import measure


def rotor(deg):
    """Assembly pose for an off-centre pin rotating about Z through (5,0,0)."""
    r = math.radians(deg)
    return [5*(1-math.cos(r)), -5*math.sin(r), 0, math.cos(r/2), 0, 0, math.sin(r/2)]


def case(linear=False):
    joints = [
        dict(name="input", type="prismatic" if linear else "revolute", parent="root", child="hub",
             origin_mm=[5,0,0], axis=[1,0,0] if linear else [0,0,1], limits=[-20,20]),
        dict(name="rack", type="prismatic", parent="root", child="slider", origin_mm=[0,0,0],
             axis=[1,0,0], limits=[-20,20]),
        dict(name="gear", type="revolute", parent="root", child="idler", origin_mm=[5,0,0],
             axis=[0,0,1], limits=[-20,20]),
    ]
    source = dict(joints=joints)
    group = None if linear else dict(
        driver="input", name="gear_train", followers=["rack","gear"], outputs=["rack"],
        waypoints=[dict(input=s*4*math.pi, rack=8*s, gear=-s*4*math.pi) for s in (1,0,-1)])
    spec = dict(fixture="root", targets=joints)
    samples = [4., 4.2, 4.8, 5., 4.1, 4.] if linear else [680., 681., 710., 720., 690., 680.]
    scale = 1. if linear else math.pi/180.
    frames = []
    for i, q in enumerate(samples):
        x = q if linear else q/90.
        poses = dict(root=rotor(0), hub=[x,0,0,1,0,0,0] if linear else rotor(q),
                     slider=[x,0,0,1,0,0,0], idler=rotor(-q), hardware=rotor(0))
        frames.append(dict(t=i/100., q=q, poses=poses))
    window = dict(id="near_end", joint="input", start=samples[0]*scale,
                  goals=[samples[i]*scale for i in [3,5]], poses=deepcopy(frames[0]["poses"]))
    legs = [dict(target=samples[b], at=samples[b], t=frames[b]["t"], reached=True,
                 crossing_frame=b, first_crossing_s=frames[b]["t"], start_frame=a,
                 end_frame=b, driven_contact_steps=20, directed_effort=True) for a,b in [(1,3),(3,5)]]
    trial = dict(local_id="near_end", joint="input", start=samples[0],
                 unit="mm" if linear else "deg", goals=[samples[3],samples[5]],
                 drive_started=True, drive_start_s=.01, peak_load=.02, driven_contact_steps=40,
                 settled_frame=1, trace=frames, legs=legs, reason=None, outcome="sampled")
    return source, group, spec, window, trial


class LocalReadoutTest(unittest.TestCase):
    def read(self, args):
        out = measure(*args)
        json.dumps(out, allow_nan=False)
        return out

    def test_multiturn_input_and_reversed_gear_keep_absolute_phase(self):
        args = case()
        for f in args[-1]["trace"][::2]:
            p = f["poses"]["hub"]
            p[3:] = [-x for x in p[3:]]
        out = self.read(args)
        self.assertEqual(out["status"], "sampled", out)
        self.assertEqual(out["crossed"], 2)
        self.assertEqual([leg["crossing_frame"] for leg in out["legs"]], [3,5])
        self.assertEqual(out["legs"][1]["joints"]["gear"]["direction"], "aligned")
        self.assertAlmostEqual(out["joints"]["gear"]["observed"][0], -720.)
        self.assertAlmostEqual(out["joints"]["gear"]["driven_range"][0], -39.)
        self.assertAlmostEqual(out["joints"]["gear"]["settling_change"], -1.)
        self.assertAlmostEqual(out["joints"]["input"]["end_minus_start"], -1.)
        self.assertAlmostEqual(out["joints"]["rack"]["peak_response_error"], 0.)

    def test_no_limit_imposed_on_initial_drop(self):
        args = case()
        for f in args[-1]["trace"][1:]:
            f["poses"]["slider"][0] -= 3
        out = self.read(args)
        self.assertEqual(out["status"], "sampled")
        metric = out["joints"]["rack"]
        self.assertAlmostEqual(metric["peak_tracking_error"], 3.)
        self.assertAlmostEqual(metric["peak_response_error"], 0.)
        self.assertAlmostEqual(metric["settling_change"], -3.+1./90.)

    def test_single_linear_axis_and_trusted_partial_return(self):
        args = case(linear=True)
        self.assertEqual(self.read(args)["status"], "sampled")
        t = args[-1]
        t["outcome"] = "partial"
        t["trace"].pop()
        t["legs"][1].update(end_frame=4, reached=False, at=4.1, t=.04, crossing_frame=None,
                            first_crossing_s=None)
        out = self.read(args)
        self.assertEqual(out["status"], "partial", out)
        self.assertEqual(out["crossed"], 1)
        self.assertEqual(out["joints"]["input"]["observed"], [4.1, 5.])
        self.assertEqual(out["joints"]["input"]["expected"], [4., 5.])
        self.assertAlmostEqual(out["joints"]["input"]["end_response_error"], .1)
        self.assertNotIn("peak_response_error", out["joints"]["input"])
        self.assertEqual(out["legs"][1]["target"], 4.)
        t.update(outcome="inconclusive", termination={"kind":"timeout"}, reason="Time budget")
        unknown = self.read(args)
        self.assertEqual(unknown["status"], "unknown")
        self.assertEqual(unknown["crossed"], 1)
        self.assertEqual(unknown["joints"]["input"]["observed"], [4.1, 5.])

    def test_driver_alone_cannot_cover_wrong_follower_response(self):
        for factor, direction in [(0., "stationary"), (-1., "opposite")]:
            args = case()
            for f in args[-1]["trace"][1:]:
                f["poses"]["slider"][0] = 680./90. + factor*(f["q"]-680.)/90.
            out = self.read(args)
            self.assertEqual(out["status"], "partial")
            self.assertEqual(out["crossed"], 2)
            self.assertEqual([i["direction"] for i in out["response_issues"]], [direction]*2)

    def test_reversal_inside_a_leg_despite_correct_endpoints(self):
        args = case()
        group, window = args[1], args[3]
        q = math.radians(710.)
        group["waypoints"].insert(1, dict(input=q, rack=9., gear=-q))
        q0 = math.radians(680.)
        group["waypoints"].insert(2, dict(input=q0, rack=680./90., gear=-q0))
        window["events"] = [dict(kind="follower_reversal", follower="rack", q=q)]
        report = self.read(args)
        self.assertEqual(report["status"], "partial", report)
        self.assertEqual(report["crossed"], 2)
        self.assertEqual(len(report["legs"][0]["joints"]["rack"]["segments"]), 2)
        self.assertTrue(any(r.get("from_frame") == 2 for r in report["response_issues"]))

    def test_no_credit_before_drive_or_without_contacts(self):
        for mode in ("no_effort","no_contacts","numerical","early_crossing","no_return_load"):
            args = case(linear=True)
            t = args[-1]
            if mode == "no_effort":
                t["drive_started"] = False
            elif mode == "no_contacts":
                t["driven_contact_steps"] = 0
            elif mode == "numerical":
                t["termination"] = {"kind":"penetration"}
            elif mode == "no_return_load":
                t["legs"][1]["directed_effort"] = False
            else:
                t.update(drive_start_s=.03, settled_frame=3)
                t["legs"][0]["start_frame"] = 3
            out = self.read(args)
            self.assertEqual(out["status"], "unknown", mode)
            self.assertEqual(out["crossed"], 0)

    def test_corrupt_identity_pose_phase_or_goal(self):
        for mutate in (
                lambda t:t.update(local_id="other"),
                lambda t:t.update(start=320.),
                lambda t:t.update(goals=[680.,720.]),
                lambda t:t["legs"][0].update(first_crossing_s=.02),
                lambda t:t["trace"][0]["poses"].update(hardware=rotor(1)),
                lambda t:t["trace"][2]["poses"].update(root=rotor(1)),
                lambda t:t["trace"][2].update(q=350.),
                lambda t:t["trace"][2].update(t=float("nan")),
                lambda t:t["trace"][1]["poses"].pop("slider")):
            args = case()
            mutate(args[-1])
            self.assertEqual(self.read(args)["status"], "unknown")
