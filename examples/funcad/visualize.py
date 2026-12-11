"""Render both exported STEP designs and actual cross sections in one offline viewer."""
import argparse
import base64
import json
from pathlib import Path

import numpy as np
import trimesh
from verification.step_motion import StepHinge,read_json


def geometry(scene,edits):
    changed={r['fixed'] for r in edits}
    tabs={r['moving'] for r in edits}
    cut_x=edits[-1]['center_mm'][0]+.001
    items=[]
    for moving,solids in ((False,scene.fixed),(True,scene.moving)):
        for i,solid in enumerate(solids):
            vertices,faces=solid.tessellate(.01,.065)
            mesh=trimesh.Trimesh([v.toTuple() for v in vertices],faces,process=False)
            triangles=mesh.triangles.reshape(-1,3)-scene.origin
            buffer=np.column_stack([triangles,np.repeat(mesh.face_normals,3,axis=0)]).astype('<f4')
            color=('#e89133' if moving else '#7594a6')
            feature=i in (tabs if moving else changed)
            if feature:color='#ed952f' if moving else '#1b7975'
            section=mesh.section(plane_normal=[1,0,0],plane_origin=[cut_x,0,0])
            paths=[]
            if section is not None:
                paths=[(loop[:,1:]-scene.origin[1:]).round(5).tolist() for loop in section.discrete]
            items.append(dict(moving=moving,color=color,feature=feature,cut=paths,
                              data=base64.b64encode(buffer).decode()))
    return items


def build(run):
    result=read_json(run/'result.json')
    if result.get('playback',{}).get('verified_prefix',{}).get('status')!='clear':
        raise ValueError('A checked playback prefix is required')
    before=read_json(run/'before.json')
    edits=read_json(run/'edits.json')
    old,new=StepHinge(result['source']),StepHinge(run/'design')
    path=before['witness']['path']
    offset=next(p for p in path if any(p[1:]))
    if offset[1:3]!=[0,0]:
        raise ValueError('This study viewer uses a vertical lift')
    payload=dict(items=[geometry(old,edits),geometry(new,edits)],start=offset[0],lift=offset[3],
                 end=path[-1][0],stop=result['playback']['verified_prefix']['path'][-1][0],
                 nominal=before['nominal']['reachable_deg'],
                 center=(np.array(edits[-1]['center_mm'])[1:]-old.origin[1:]).tolist())
    template=Path(__file__).with_name('stop_comparison.html').read_text()
    (run/'replay.html').write_text(template.replace('__DATA__',json.dumps(payload,separators=(',',':'))))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    build(parser.parse_args().run)
