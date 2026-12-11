"""Find and replay overtravel in assembled STEP hinges. Distances in mm, angles in degrees."""
import itertools
import math
import numpy as np
import cadquery as cq

from .step_motion import StepHinge, ZERO, bounds, read_json
from .range_escape import _detours


def pose(angle, offset=ZERO):
    return [float(angle),*map(float,offset)]


def first_hit(scene,start,end,offset=ZERO,pairs=None):
    """Screen for a blocking pose, then refine its bracket. Replay certifies the prefix."""
    lo = start
    for hi in np.linspace(start,end,max(2,math.ceil(end-start)+1)):
        hit=scene.hits(hi,offset,pairs)
        if hit:
            if hi==start:
                return dict(clear_sample_deg=None,blocked_deg=hi,pairs=hit)
            while hi-lo>.005:
                mid=(hi+lo)/2
                found=scene.hits(mid,offset,pairs)
                if found:
                    hi,hit=mid,found
                else:
                    lo=mid
            return dict(clear_sample_deg=lo,blocked_deg=hi,pairs=hit)
        lo=hi
    return None


def opening(scene):
    params=read_json(scene.design/'template_adjustment.json')['parameters']
    target,tol,cap=[math.degrees(params[k]) for k in
                    ('target_open_rad','angle_tolerance_rad','max_open_rad')]
    contact=first_hit(scene,0,cap+2)
    if not contact or contact['clear_sample_deg'] is None:
        raise ValueError('A reachable nominal opening stop is required for this check')
    # Leave enough margin to certify positive clearance in the last open interval.
    reachable=contact['clear_sample_deg']-.01
    coverage=scene.replay([pose(0),pose(1),pose(reachable)])
    for pair in contact['pairs']:
        pair['point_mm']=scene.contact(pair['moving'],pair['fixed'],contact['clear_sample_deg'])
    return dict(target_deg=target,tolerance_deg=tol,cap_deg=cap,contact=contact,
                reachable_deg=reachable,coverage=coverage,
                meets_target=coverage['status']=='clear' and target-tol<=reachable<=target+tol
                and bool(contact['blocked_deg']<=cap))


def blocking_margin(scene, pairs, angle):
    """A point of moving stock strictly inside fixed stock rules out a neighbourhood of poses."""
    best=None
    for i,j in pairs:
        stock=scene.at(i,angle,ZERO)
        fixed=scene.fixed[j]
        section_x=(max(scene.mb[i,0,0],scene.fb[j,0,0])+min(scene.mb[i,1,0],scene.fb[j,1,0]))/2
        coords={tuple(v.toTuple()) for v in stock.Vertices()}
        for _,y,z in coords:
            point=(section_x,y,z)
            if not stock.isInside(point,1e-7) or not fixed.isInside(point,1e-7):
                continue
            vertex=cq.Vertex.makeVertex(*point)
            depth=min(shell.distance(vertex) for shell in fixed.Shells())-1e-4
            if depth>0 and (best is None or depth>best['material_point_margin_mm']):
                best=dict(angle_deg=float(angle),point_mm=list(point),moving=int(i),fixed=int(j),
                          material_point_margin_mm=depth,
                          distance_to_pivot_mm=float(np.linalg.norm(point-scene.origin)))
    return best


def refine_barrier(scene, barrier, limits, step):
    """Refine one blocking pose, then locate axial stock through its material point."""
    if barrier is None:
        return None
    from scipy.optimize import minimize_scalar

    i, j = barrier['moving'], barrier['fixed']
    low = max(limits[0], barrier['angle_deg'] - step)
    high = min(limits[1], barrier['angle_deg'] + step)

    def depth(angle):
        record = blocking_margin(scene, [(i, j)], angle)
        return record['material_point_margin_mm'] if record else 0.

    if high > low:
        optimum = minimize_scalar(lambda q: -depth(q), bounds=(low,high), method='bounded')
        candidate = blocking_margin(scene, [(i,j)], optimum.x)
        if candidate and candidate['material_point_margin_mm'] > barrier['material_point_margin_mm']:
            barrier = candidate
    point = np.asarray(barrier['point_mm'])
    stock = scene.at(i,barrier['angle_deg'],ZERO)
    spans = []
    for edge in stock.Edges():
        vertices = np.asarray([v.toTuple() for v in edge.Vertices()])
        if (edge.geomType() != 'LINE' or len(vertices) != 2 or
                np.max(np.linalg.norm(vertices[:,1:]-point[1:],axis=1)) > 1e-7):
            continue
        left, right = sorted(vertices[:,0])
        spans.append(min(point[0]-left,right-point[0]))
    barrier['axial_edge_halfspan_mm'] = max([0., *spans])
    barrier['axial_coordinate_mm'] = float(point[0]-scene.origin[0])
    return barrier


def shifts(angle,cap,radius):
    joint=dict(type='revolute',axis=[1,0,0])
    seen=set()
    for path in _detours(joint,math.radians(angle),math.radians(cap-angle),1,radius):
        if len(path)!=3: continue
        shift=tuple(path[1]['child']['shift_mm'])
        if not any(shift) or shift in seen: continue
        seen.add(shift)
        yield shift
    # Extra radial and diagonal probes for a fresh search along the bore.
    for size in (.4,.79):
        for phi in range(0,360,30):
            t=math.radians(phi)
            offset=(0.,size*math.cos(t),size*math.sin(t))
            if offset not in seen:
                yield offset


def audit(design, horizon=180, previous=()):
    scene=StepHinge(design)
    nominal=opening(scene)
    if not nominal['meets_target']:
        return dict(status='unknown',nominal=nominal,reason='nominal coverage or target unresolved')
    contact=nominal['contact']
    start=contact['clear_sample_deg']-2
    pairs={(p['moving'],p['fixed']) for p in contact['pairs']}
    if not nominal['cap_deg']<horizon<=360:
        raise ValueError('Search horizon must exceed the allowed opening and be at most 360 degrees')
    prior=[scene.replay(p) for p in previous]
    trials=[]
    # Find a compulsory intermediate angle, inside the specified upper bound.
    barriers=[blocking_margin(scene,pairs,q) for q in np.linspace(contact['blocked_deg'],nominal['cap_deg']-.02,24)]
    barrier=max((b for b in barriers if b),key=lambda b:b['material_point_margin_mm'],default=None)
    limits=(contact['blocked_deg'],nominal['cap_deg']-.02)
    barrier=refine_barrier(scene,barrier,limits,(limits[1]-limits[0])/23)
    witness=None
    for shift in shifts(contact['clear_sample_deg'],nominal['cap_deg'],max(scene.radius)):
        path=[pose(0),pose(1),pose(start),pose(start,shift),pose(horizon,shift),pose(horizon)]
        # A single intersecting pose anywhere on this proposed path rejects it.
        blocked=None
        for angle in [barrier['angle_deg']] if barrier else []:
            hits=scene.hits(angle,shift,pairs)
            if hits:blocked=dict(angle_deg=angle,pair=hits[0])
        if not blocked:
            for angle in np.arange(start,horizon+1e-8,1.):
                hits=scene.hits(angle,shift,pairs)
                if hits:
                    blocked=dict(angle_deg=float(angle),pair=hits[0])
                    break
        if blocked:
            trials.append(dict(offset_mm=shift,status='blocked',**blocked))
            continue
        replay=scene.replay(path)
        trials.append(dict(offset_mm=shift,status=replay['status']))
        if replay['status']=='clear':
            witness=replay
            break
    return dict(status='escape_found' if witness else 'no_escape_found',files=scene.hashes,
                nominal=nominal,barrier=barrier,trials=trials,witness=witness,prior=prior,
                horizon_deg=horizon,unknown_trials=sum(t['status']=='unknown' for t in trials))
