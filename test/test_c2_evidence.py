import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from generation.assessment import function_targets
from verification.attachment import _release
from verification.evidence import classify, staged_drive
from verification.manufacturing.printing import slice_plates, slice_diagnostics
from verification.motion_coverage import check_motion


class Evidence(unittest.TestCase):
    def test_drive_cannot_substitute_a_static_plan(self):
        record = dict(family="hirth", status="supported", drive_status="traversed",
                      cycles_requested=10, cycles_completed=10, bidirectional=True,
                      evidence="positive_lock/x/trials.json", engine="MuJoCo")
        op = dict(protocol="positive_lock", discrete_lock=record, holding_status="supported",
                  joint="a", status="supported")
        self.assertTrue(staged_drive(op, 10))
        for change in (dict(cycles_completed=9), dict(bidirectional=False),
                       dict(evidence=None), dict(family="ratchet"), dict(engine=None)):
            self.assertFalse(staged_drive(dict(op, discrete_lock={**record, **change}), 10))
        gates = dict.fromkeys(("geometry","assembly","plate_layout","print_export","slice","build_volume"),"pass")
        r = dict(checks=[dict(stage="motion_range",joint="a",coverage="pass",status="unknown")],
                 fabrication_route=dict(gates=gates), operation=dict(joints=[op]),
                 physical_simulation=dict(status="simulated",summary=dict(a="partial"),cycles=10))
        src = dict(joints=[dict(name="a", type="revolute")])
        use = dict(joint_use=dict(a=dict(intent="hold_angle")))
        self.assertTrue(function_targets(r, src, use)["eligible_for_pass"])
        self.assertFalse(function_targets(r, src, {})["eligible_for_pass"])
        gates["slicing_fidelity"]="unknown"
        self.assertFalse(function_targets(r, src, use)["eligible_for_pass"])

    def test_separate_missing_and_contradictory_evidence(self):
        rpt=dict(checks=[dict(stage="motion", status="unknown", joint="a",
                          sweeps=[dict(state="unknown", reason="cell_query_budget",query_budget=9)]),
                          dict(stage="assembly", status="fail",part="plug")],
                 physical_simulation=dict(reason="Unsupported physical mapping"))
        result=classify(rpt,{"motion","assembly"},{"a/drive"})
        self.assertCountEqual(result["kinds"],["budget_exhausted","unsupported","observed_conflict"])
        self.assertEqual([s["query_budget"] for s in result["findings"] if "query_budget" in s],[9])

    def test_fixed_motion_does_not_require_travel(self):
        src=dict(joints=[dict(name="a",type="fixed")])
        row, = check_motion({}, {}, src, {}, None)
        self.assertEqual(row["status"], "not_applicable")
        gates=dict.fromkeys(("geometry","assembly","plate_layout","print_export","slice","build_volume"),"pass")
        rpt=dict(checks=[row,dict(stage="fixed_joint",joint="a",status="unknown")],
                 fabrication_route=dict(gates=gates))
        self.assertEqual(function_targets(rpt,src,{})["geometry_blockers"],["fixed_joint"])
        rpt["checks"][-1]["status"]="pass"
        self.assertTrue(function_targets(rpt,src,{})["eligible_for_pass"])

    def test_invalid_release_cannot_count_as_retained(self):
        trials=[dict(orientation=n,outcome="completed",detached=[],
                     fixed_drift=dict(leaf=dict(max_com_mm=2.2,max_angle_deg=7.1)),
                     link_projections=dict(leaf=dict(detached=False)))
                for n in ["upright","inverted","+X","-X","+Y","-Y"]]
        probe=lambda: _release(dict(gravity=trials,fixture="base"), {"base","leaf"})["status"]
        self.assertEqual(probe(),"pass")
        trials[-1]["outcome"]="inconclusive"
        self.assertEqual(probe(),"unknown")
        trials[0]["detached"]=["leaf"]
        self.assertEqual(probe(),"fail")

    def test_two_sidecars_and_log_fallback(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)
            units=iter(["shade", "tip"])
            def sliced(*args,**kwargs):
                message="Object can't be printed for empty layer between 8.6 and 10.6.\nObject: "+next(units)
                (path/"result.json").write_text(json.dumps(dict(return_code=-100,
                              sliced_plates=[dict(id=1,warning_message=message)])))
                return subprocess.CompletedProcess([],1,"run found error","")
            env=dict.fromkeys(["BAMBU_STUDIO_BIN","BAMBU_MACHINE_JSON","BAMBU_PROCESS_JSON","BAMBU_FILAMENT_JSON"],"mock")
            with patch.dict("os.environ",env,clear=True),patch("subprocess.run",side_effect=sliced):
                rows=slice_plates(path,["a.3mf","b.3mf"])
            notes=[r["diagnostics"]["messages"][0]for r in rows]
            self.assertEqual([m["print_unit"]for m in notes],["shade","tip"])
            self.assertEqual(notes[0]["z_mm"],[8.6,10.6])
            self.assertTrue((path/"a.slice.json").exists())
            self.assertTrue((path/"b.slice.json").exists())
            (path/"bad").write_text("{")
            self.assertIn("parse_error",slice_diagnostics(path/"bad"))

    def test_standalone_fixed_dynamics_rechecks_installation(self):
        from verification.external import evaluate
        from unittest.mock import patch
        import trimesh
        with tempfile.TemporaryDirectory() as d:
            b = Path(d)/"build"
            b.mkdir()
            parts = dict(frame="base", lid="tip")
            src = dict(links={"base": {}, "tip": {}}, joints=[
                dict(type="fixed", name="joint", parent="base", child="tip")])
            plan = dict(parts=parts, assembly=[dict(part="frame"),dict(part="lid",insert=[0,0,-1])])
            report = dict(renders=[dict(part=k) for k in parts], checks=[])
            for name,data in (("source",src),("plan",plan),("report",report)):
                (b/(name+".json")).write_text(json.dumps(data))
            for i,n in enumerate(parts):
                trimesh.creation.box().apply_translation([0,0,i*2]).export(b/(n+".stl"))
            with patch("verification.physics.environment.screen_environment",
                       return_value=dict(status="unknown",reason="No solver")):
                result = evaluate(b, Path(d)/"out", dynamics=True)
            self.assertEqual(result["dynamics"]["status"],"not_applicable")
            self.assertEqual(result["fixed_attachment"]["status"], "unknown")
            self.assertTrue(result["fixed_attachment"]["joints"][0]["probes"])

    def test_multi_axis_excursions_remain_measurements(self):
        from verification.external import _hold_readout
        row=dict(unit="mixed", outcome="completed", target=[[-14,14],[-2,2]],
                 observed=[[-95,94],[-1.75,2.25]])
        obs=_hold_readout(row)
        self.assertEqual(obs["replayed_excess"],[dict(lower=81,upper=80),dict(lower=0,upper=.25)])
        self.assertNotIn("replayed_excess",_hold_readout(dict(row,outcome="inconclusive")))

    def test_fixed_cli_status_follows_attachment(self):
        from generation.cli import main
        for state,expected in (("pass",0),("unknown",2),("fail",1)):
            report=dict(dynamics=dict(status="not_applicable"),fixed_attachment=dict(status=state))
            with patch("generation.cli.emit"), patch("verification.external.evaluate",return_value=report):
                self.assertEqual(main(["c2-evaluate","fixture","--output","result","--dynamics"]),expected)
