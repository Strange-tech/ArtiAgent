"""Add compact, fused shoulders to fixed stops identified by a STEP overtravel witness."""
import math
import shutil
from pathlib import Path
import cadquery as cq
import numpy as np
from verification.step_motion import StepHinge, bounds, move
from verification.step_range import blocking_margin


def proposals(scene, feedback, play, tilt):
    witness = feedback['witness']
    if not witness or witness['status']!='clear' or scene.hashes!=feedback['files']:
        raise ValueError('Stop refinement requires a continuously verified witness on these exact STEP files')
    nominal=feedback['nominal']
    contact=nominal['contact']
    offsets=np.asarray(witness['path'])[:,1:]
    escape=offsets[np.argmax(np.linalg.norm(offsets,axis=1))]
    if np.linalg.norm(escape)==0:
        raise ValueError('This local repair targets translated overtravel paths')
    selected={}
    for pair in contact['pairs']:
        i,j=pair['moving'],pair['fixed']
        if j in selected:
            continue
        original=scene.fixed[j]
        center=np.array(pair['point_mm'])
        center[0]=(max(scene.mb[i,0,0],scene.fb[j,0,0])+min(scene.mb[i,1,0],scene.fb[j,1,0]))/2
        # Seed the shoulder just beyond the old contact. Aim along local opening velocity.
        radius_vector=center-scene.origin
        velocity=np.cross([1.,0,0],radius_vector)
        speed=np.linalg.norm(velocity)
        if speed<1e-6:continue
        velocity/=speed
        location=center+velocity*speed*math.radians(.65)
        options=[]
        for radius in (.75,1.,1.5,2.,2.5,3.,4.):
            for bias in (0.,.35):
                direction=velocity+bias*escape/np.linalg.norm(escape)
                direction[0]=0
                direction/=np.linalg.norm(direction)
                c=location+radius*direction
                width=2*radius+.6
                tool=cq.Solid.makeCylinder(radius,width,tuple(c-[width/2,0,0]),(1,0,0))
                intersection=original.intersect(tool).Volume()
                if intersection<.05*tool.Volume():continue
                fused=original.fuse(tool).clean()
                if len(fused.Solids())!=1 or not fused.isValid():continue
                # Existing material is retained. Explicitly certify the NEW material
                # against every moving solid up to the original contact bracket.
                addition=tool.cut(original)
                # First screen pose samples cheaply; full continuous test for finalists below.
                if any(move(scene.moving[i],scene.origin,q).intersect(tool).Volume()>1e-7
                       for q in (0,contact['clear_sample_deg'],contact['blocked_deg'])):continue
                local = scene.against([fused])
                max_margin=None
                for q in np.linspace(contact['blocked_deg']+.2,nominal['cap_deg']-.03,14):
                    result=blocking_margin(local,[(i,0)],q)
                    if not result:continue
                    required=play+2*result['distance_to_pivot_mm']*math.sin(math.radians(tilt)/2)
                    if result['material_point_margin_mm']>required:
                        max_margin={**result, "fixed": j}
                        break
                if max_margin:
                    options.append((addition.Volume(),fused,tool,dict(moving=i,fixed=j,
                        center_mm=c.tolist(),radius_mm=radius,width_mm=width,
                        added_volume_mm3=addition.Volume(),anchored_volume_mm3=intersection,
                        barrier=max_margin)))
        if not options:
            raise ValueError('No anchored local shoulder met the motion and perturbation bounds')
        for _,fused,tool,record in sorted(options,key=lambda x:x[0]):
            # Check even the portion inside the old bar; conservative for new stock.
            local=scene.against([tool])
            q=contact['blocked_deg']
            coverage=local.replay([[0,0,0,0],[q,0,0,0]])
            if coverage['status']=='clear':
                record['new_stock_clear_through_deg']=q
                selected[j]=(fused,record)
                break
        if j not in selected:
            raise ValueError('New stock interferes with the original opening range')
    if not selected:
        raise ValueError('No stop-contact geometry supported by this repair')
    return selected


def write_candidate(scene, selected, destination):
    """Write only new artifacts in a private staging directory."""
    shutil.copytree(scene.design,destination)
    owners={scene.owners[j] for j in selected}
    for owner in owners:
        solids=[selected[j][0] if j in selected else s for j,s in enumerate(scene.fixed)
                if scene.owners[j]==owner]
        cq.exporters.export(cq.Compound.makeCompound(solids),str(destination/scene.files[owner]))
    return [v[1] for v in selected.values()]
