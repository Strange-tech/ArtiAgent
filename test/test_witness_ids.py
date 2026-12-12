"""Witness handles are scoped to a session and preserve the actual C2 objective."""
import json
import tempfile
import unittest
from pathlib import Path

from verification.witnesses import collect, locate


class WitnessIDs(unittest.TestCase):
    def test_binding_and_tamper_detection(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            manifest = root / 'manifest.json'
            manifest.write_text('{"scope":1}')
            src = dict(joints=[dict(name='pivot',parent='base',child='lid',origin_mm=[1,2,3])])
            c = dict(landmarks_mm=[[1,2,3]],tolerance_mm=1.)
            path = [dict(shift_mm=[.1,0,0],rotvec_rad=[0.,0.,0.])]
            row = dict(stage='search',joint='pivot',status='fail',contract=c,witness=dict(path=path))
            report = dict(checks=[row],directory=str(root/'candidate/runs/build'),input_revision='a')
            first = collect(root,report,src)[0]['witness_id']
            self.assertEqual(first,collect(root,report,src)[0]['witness_id'])
            self.assertEqual(locate(root,first)['path'],path)
            self.assertEqual(locate(root,first)['contract'],c)
            self.assertNotEqual(first,collect(root,dict(report,input_revision='b'),src)[0]['witness_id'])
            self.assertEqual([],collect(root,dict(report,checks=[dict(row,status='unknown')]),src))
            with self.assertRaises(ValueError):
                locate(root,'../../manifest.json')
            manifest.write_text('{"scope":2}')
            with self.assertRaisesRegex(ValueError,'provenance'):
                locate(root,first)
            manifest.write_text('{"scope":1}')
            stored = root/'witnesses'/(first+'.json')
            payload=json.loads(stored.read_text())
            payload['path']=[]
            stored.write_text(json.dumps(payload))
            with self.assertRaisesRegex(ValueError,'provenance'):
                locate(root,first)


    def test_held_out_paths_require_replayed_exceedance_and_preserve_scope(self):
        from verification.witnesses import independent_findings
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)/"independent"
            directory.mkdir()
            def scope(lower, connector=None):
                error = dict(lower_mm=lower)
                return dict(connector=connector, witness=dict(path=[{"child":{}}],
                            error=error, replay=dict(status="clear",error=error)))
            samples = [scope(0.99),scope(1.01),scope(1.2,"pin"),scope(1.5)]
            samples[-1]["witness"]["replay"]["status"]="unknown"
            run=dict(path="joint-0-seed-2.json",seed=2)
            (directory/run["path"]).write_text(json.dumps(dict(scopes=samples,
                                               contract=dict(tolerance_mm=1))))
            report=dict(directory=folder,independent_c2=dict(joints=[dict(joint="j",runs=[run])]))
            findings=list(independent_findings(report))
            self.assertEqual([f["scope"] for f in findings],["fixed_group","free_hardware"])
            self.assertEqual(findings[-1]["connector"],"pin")
            (directory/run["path"]).write_text(json.dumps(dict(scopes=samples,
                                               contract=dict(tolerance_mm=None))))
            measurements=list(independent_findings(report))
            self.assertEqual([f["error"]["lower_mm"] for f in measurements], [0.99,1.01,1.2])
            self.assertTrue(all(f["measurement_only"] for f in measurements))
            samples[0]["witness"]["error"]["lower_mm"]=0.0
            hits={"lower":{"file":run["path"],"connector":None,"vertex":1,"travel":-0.9}}
            report["independent_c2"]["joints"][0]["motion_range"]={"tree_overtravel":hits}
            result=json.loads((directory/run["path"]).read_text())
            result["scopes"]=[samples[0]]
            (directory/run["path"]).write_text(json.dumps(result))
            single, = independent_findings(report)
            self.assertEqual((single["kind"],single["side"]),("independent_range","lower"))

    def test_repair_targets_the_parent_and_refuses_stale_geometry(self):
        from unittest.mock import patch
        import trimesh
        from verification.witnesses import repair_arguments
        far = trimesh.creation.box()
        far.apply_translation([10,0,0])
        meshes = {'rear':far,'bearing':trimesh.creation.box(),'lid':trimesh.creation.box()}
        plan = {'parts':{'rear':'base','bearing':'base','lid':'lid'}}
        evidence=dict(joint='pivot',parent='base',revision='r1',origin_mm=[0,0,0])
        with patch('verification.analysis.current',return_value=(meshes,plan,{})), patch(
            'verification.analysis.read',return_value={'input_revision':'r1'}):
            self.assertEqual(repair_arguments(Path('.'),evidence),{'joint':'pivot','target':'bearing'})
            with self.assertRaisesRegex(ValueError,'Recompile'):
                repair_arguments(Path('.'),dict(evidence,revision='old'))
