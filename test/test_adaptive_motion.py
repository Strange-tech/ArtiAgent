"""Checks for C2's event planner and its separation from full-travel evidence."""
import io
import json
import math
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch

import numpy as np
import trimesh

from generation.cli import main
from verification.physics.critical import _repeated_gaps, _windows, coordinates, events
from verification.physics.local_screen import adaptive_screen, gravity_control, replay
from verification.physics import full_evidence
from test_c2_external import HAVE_WORKER


class MotionPlanner(unittest.TestCase):
    def setUp(self):
        self.meshes = dict(table=trimesh.creation.box([70,30,4]),
                           slide=trimesh.creation.box([6]*3).apply_translation([0,0,5.2]))
        self.plan = dict(parts=dict(table="base",slide="moving"),
                         assembly=[dict(part="table",print_with=["slide"])])
        self.joint = dict(name="q", type="prismatic", parent="base", child="moving",
                          axis=[1,0,0], origin_mm=[0,0,5.2], limits=[0.,5.])
        self.source = dict(links=dict(base={},moving={}), joints=[self.joint])

    def test_selection_depends_on_travel_and_events(self):
        def plan(joint, length, gap=False):
            axis = np.linspace(0, length, 11)
            samples = [dict(q=q) for q in axis]
            gaps = [{("table","slide"):.3} if i in (2,6) and gap else {} for i in range(11)]
            rows = events(joint,None,axis,samples,gaps,np.zeros(11),.2)
            return _windows(joint,None,(0.,length),rows)
        short = plan(self.joint, 5.)
        self.assertEqual(len(short), 2)
        self.assertEqual([w["goals"] for w in short], [[0.,2.5],[5.,2.5]])
        self.assertEqual(len(plan(self.joint,100.)), 3)
        long = plan(self.joint,100.,True)
        self.assertEqual(len(long),4)
        periodic = plan(dict(self.joint,type="continuous"),math.tau)
        self.assertEqual(len(periodic),1)
        self.assertEqual(periodic[0]["events"][0]["kind"],"periodic_phase")

    def test_same_pair_repeats_only_in_same_relative_pose(self):
        self.joint.update(type="revolute",axis=[0,0,1],limits=[0.,math.tau])
        rows = [dict(q=q,kind="clearance_minimum",parts=["table","slide"])
                for q in (0., math.pi, math.tau)]
        kept = _repeated_gaps(rows,self.plan,self.source,"q",None,0.)
        self.assertEqual(len(kept),2)
        self.assertEqual(kept[0]["other_occurrences_unverified"],[math.tau])

    def test_transmission_turn_and_gravity_are_distinct(self):
        samples = [dict(q=q, x=x) for q,x in zip(range(5),[0,1,2,1,0])]
        group = dict(driver="q",followers=["x"],waypoints=samples[::-1])
        rows = events(self.joint, group, np.arange(5), samples, [{}]*5,
                      np.array([0.,1.,.5,.25,.1]), .2)
        self.assertIn(("gravity_reversal",1.),[(e["kind"],e["q"]) for e in rows])
        self.assertIn(("follower_reversal",2.),[(e["kind"],e["q"]) for e in rows])
        self.assertEqual(coordinates("q",group,2.5),dict(q=2.5,x=1.5))

    def test_cli_plan_preserves_build_and_never_launches_mujoco(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            b = path/"build"
            b.mkdir()
            for part, mesh in self.meshes.items():
                mesh.export(b/(part+".stl"))
            for name,value in [("source",self.source),("plan",self.plan),
                               ("report",dict(renders=[dict(part=n) for n in self.meshes],checks=[]))]:
                (b/(name+".json")).write_text(json.dumps(value))
            before = {p.name:p.read_bytes() for p in b.iterdir()}
            with patch("verification.physics.local_screen.run_worker") as worker, redirect_stdout(io.StringIO()):
                rc = main(["c2-evaluate",str(b),"--adaptive-plan","--output",str(path/"out")])
                worker.assert_not_called()
            self.assertEqual(rc,0)
            report = json.loads((path/"out/report.json").read_text())
            self.assertEqual(report["adaptive"]["full_stroke"],"unverified")
            self.assertEqual(report["adaptive"]["selection"]["drivers"][0]["windows"],2)
            self.assertNotIn("dynamics",report)
            self.assertFalse(report["print_ready"])
            self.assertEqual(before, {p.name:p.read_bytes() for p in b.iterdir()})

    def test_bad_start_is_not_driven(self):
        bad = dict(poses={},status="blocked",findings=[dict(parts=["slide","table"])])
        with tempfile.TemporaryDirectory() as d, patch(
                "verification.physics.local_screen.check_start", return_value=bad) as start, patch(
                "verification.physics.local_screen.run_worker") as worker:
            start.side_effect = lambda *a: dict(bad)
            r = adaptive_screen(self.meshes,self.plan,self.source,Path(d)/"probes")
            worker.assert_not_called()
            self.assertEqual(r["status"],"unknown")
            self.assertEqual(len(r["observations"]),2)
            self.assertEqual(r["cycles_completed"],0)

    @unittest.skipUnless(HAVE_WORKER,"MuJoCo/C++ workers unavailable")
    def test_physical_replay_and_control(self):
        with tempfile.TemporaryDirectory() as d, patch.dict("os.environ",{"ARTIAGENT_FREE_DYNAMICS":"adaptive"}):
            result = full_evidence(self.meshes,self.plan,self.source,Path(d),{})
            self.assertEqual(result["status"],"sampled",result)
            self.assertEqual(result["cycles_completed"],0)
            folder = Path(d)/"adaptive"/"window-001"
            row = replay(folder)
            self.assertEqual(row["crossed"],2)
            passive = gravity_control(folder,Path(d)/"control")
            self.assertEqual(passive["status"],"measured")
            self.assertEqual(passive["effort"],0.)
            self.assertEqual(len(passive["joints"]["q"]["driven_changes"]),2)
