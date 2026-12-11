"""Compare local stop repairs against the same C2 witness on independently exported STEP."""
import json
import math
import shutil
import tempfile
from pathlib import Path

from verification.step_motion import StepHinge
from verification.step_range import audit, first_hit, pose
from verification.step_preservation import preservation, margin_check
from .step_stop import proposals, write_candidate
from .stop_profile import propose_profile
from .step_probes import probe_sections, appearance_probes, compare_stop_forms
from .step_review import fingerprint, publish, rank


def save(path, record):
    path.write_text(json.dumps(record,indent=2,allow_nan=False)+'\n')


def playback(scene, path):
    for i,(start,end) in enumerate(zip(path,path[1:])):
        if end[0]>start[0] and any(start[1:]) and start[1:]==end[1:]:
            hit=first_hit(scene,start[0],end[0],start[1:])
            if hit and hit['clear_sample_deg'] is not None:
                prefix=path[:i+1]+[pose(hit['clear_sample_deg']-.015,start[1:])]
                return dict(contact=hit,verified_prefix=scene.replay(prefix))
    return None


def verify_option(source, before, directory, changes, translation_mm, tilt_deg):
    candidate=directory/'design'
    edits=write_candidate(source,changes,candidate)
    save(directory/'edits.json',edits)
    previous=[before['witness']['path']]+[r['path'] for r in before['prior'] if r['status']=='clear']
    after=audit(candidate,previous=previous)
    save(directory/'after.json',after)
    repaired=StepHinge(candidate)
    shape=preservation(source,repaired,edits)
    result=dict(source=str(source.design),status='coverage_unresolved',preservation=shape)
    if after.get('nominal',{}).get('meets_target'):
        barrier=margin_check(after['barrier'],translation_mm,tilt_deg)
        old=before['nominal']['contact']
        contact=after['nominal']['contact']
        matched=max(old['clear_sample_deg'],contact['clear_sample_deg'])<=min(old['blocked_deg'],contact['blocked_deg'])
        verified=(matched and shape['passed'] and barrier['passed'] and after['status']=='no_escape_found'
                  and after['unknown_trials']==0 and len(after['prior'])==len(previous)
                  and all(row['status']=='blocked' for row in after['prior']))
        result.update(status='repaired_in_tested_domain' if verified else 'candidate_unresolved',
                      original_contact_preserved=bool(matched),domain=barrier)
        if verified:
            result['playback']=playback(repaired,previous[0])
    save(directory/'result.json',result)
    def stations(shape):
        return {round(v.toTuple()[0],5) for v in shape.Vertices()}
    extra=sum(len(stations(repaired.fixed[j])-stations(source.fixed[j])) for j in changes)
    section=probe_sections(source,repaired,before,directory/'sections.png',directory.name)
    save(directory/'sections.json',section)
    appearance=appearance_probes(source,repaired,before['nominal']['reachable_deg'],directory/'appearance.png')
    save(directory/'appearance.json',appearance)
    return dict(status=result['status'],preservation=shape,appearance=appearance,extra_axial_stations=extra,
                worst_outline_pct=max(v['outline_xor_pct'] for v in appearance),
                worst_visible_pct=max(v['visible_change_pct'] for v in appearance),
                changed_stock_mm3=shape['added_mm3']+shape['removed_mm3'])


def refine(design, output, prior_paths=(), translation_mm=.8, tilt_deg=.5, selection='auto'):
    design,output=Path(design).resolve(),Path(output).resolve()
    if design==output or design in output.parents or output in design.parents:
        raise ValueError('Choose an output directory separate from the input')
    if output.exists():
        raise ValueError('Choose a fresh output directory')
    if not (math.isfinite(translation_mm) and translation_mm>=0 and 0<=tilt_deg<=90):
        raise ValueError('Invalid perturbation bounds')
    if selection not in ('auto','review'):
        raise ValueError('Unknown selection mode')
    output.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        stage=Path(tmp)/'result'
        stage.mkdir()
        before=audit(design,previous=prior_paths)
        save(stage/'before.json',before)
        result=dict(status='no_verified_input_witness',source=str(design))
        if before.get('witness'):
            source=StepHinge(design)
            sections=probe_sections(source,None,before,stage/'witness.png','Original escape')
            save(stage/'witness.json',sections)
            skill=Path(__file__).resolve().parents[1]/'skills/references/local_repair.md'
            shutil.copy2(skill,stage/'repair-skill.md')
            review=dict(options={})
            for name in ('reseat_bar','flat_face','bearing_land','shoulder'):
                directory=stage/'options'/name
                directory.mkdir(parents=True)
                if name=='shoulder':
                    try:
                        changes=proposals(source,before,translation_mm,tilt_deg)
                        screen={}
                    except ValueError as error:
                        changes,screen={},dict(reason=str(error))
                else:
                    changes,screen=propose_profile(source,before,translation_mm,tilt_deg,name)
                if changes:
                    try:
                        row=verify_option(source,before,directory,changes,translation_mm,tilt_deg)
                    except ValueError as error:
                        row=dict(status='review_incomplete',reason=str(error))
                        save(directory/'review_error.json',row)
                else:
                    row=dict(status='no_local_candidate')
                row['screen']=screen
                row['fingerprint']=fingerprint(directory)
                review['options'][name]=row
            preferred=rank(review)
            labels={'bearing_land':'Continuous contact face','flat_face':'D-section bar',
                    'reseat_bar':'Relocated bar','shoulder':'Local shoulder'}
            if preferred:
                models=[(labels[n],StepHinge(stage/'options'/n/'design')) for n in ('shoulder','bearing_land','flat_face','reseat_bar')
                        if review['options'][n]['status']=='repaired_in_tested_domain']
                compare_stop_forms(source,before,models,stage/'stop-forms.png')
            review['suggestion']=preferred
            save(stage/'review.json',review)
            result['status']='awaiting_review' if preferred else 'no_verified_candidate'
            if preferred and selection=='auto':
                publish(stage,preferred,'Selected by the recorded silhouette, profile transition, visibility and stock criteria.','deterministic')
                # Keep the original CLI and offline viewer output layout.
                for child in (stage/'selected').iterdir():
                    if child.name=='before.json':continue
                    if child.is_dir():shutil.copytree(child,stage/child.name)
                    else:shutil.copy2(child,stage/child.name)
                result=json.loads((stage/'selected/result.json').read_text())
                result['strategy']=preferred
        save(stage/'result.json',result)
        if output.exists():
            raise ValueError('Output was created by another process')
        stage.rename(output)
    return result
