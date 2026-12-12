"""Modify the bearing face or placement of an existing cylindrical stop.

The cylindrical part, contact face, opening direction, paired contacts and
required motion come from the source geometry and the first C2 witness.
"""
import math

import cadquery as cq
import numpy as np

from verification.step_motion import ZERO, bounds, move
from verification.step_range import blocking_margin


def round_bar(stock):
    """Recognise a solid round bar parallel to X, including its complete end disks."""
    faces = stock.Faces()
    sides = [f for f in faces if f.geomType() == "CYLINDER"]
    if len(faces) != 3 or len(sides) != 1:
        return None
    axis = sides[0]._geomAdaptor().Cylinder()
    if abs(axis.Axis().Direction().X()) < 1 - 1e-9:
        return None
    # Display tessellation can inflate an OpenCascade bounding box.
    box = bounds(stock.copy(mesh=False))
    center = box.mean(axis=0)
    width = box[1, 0] - box[0, 0]
    radius = axis.Radius()
    if not math.isclose(stock.Volume(), math.pi*radius**2*width, rel_tol=1e-6):
        return None
    return center, radius, width


def support_volumes(scene, index, shape):
    """Positive-volume joints to other fixed stock in the same body."""
    result = {}
    for j, neighbour in enumerate(scene.fixed):
        if j == index or scene.owners[index] != scene.owners[j]:
            continue
        if shape.distance(neighbour) < 1e-7:
            volume = shape.intersect(neighbour).Volume()
            if volume > 1e-6:
                result[j] = volume
    return result


def section_candidates(kind, original, tab, point, direction, size):
    center, radius, width = size
    if kind == "reseat_bar":
        normal = center-point
        normal[0] = 0.
        normal /= np.linalg.norm(normal)
        for fraction in (.15,.3,.45,.6,.8):
            turn = (1-fraction)*normal + fraction*direction
            turn /= np.linalg.norm(turn)
            target = point + radius*turn
            target[0] = center[0]
            delta = target-center
            if np.linalg.norm(delta) <= radius/2:
                yield original.translate(tuple(delta)), dict(offset_mm=delta.tolist())
        return

    # Give the fixed bar a planar face parallel to the approaching tab face.
    # Only planar faces incident to the contact point can define this stop.
    contact_vertex = cq.Vertex.makeVertex(*point)
    faces = [f for f in tab.Faces() if f.geomType() == 'PLANE'
             and f.distance(contact_vertex) < .02]
    normals = [np.array(f.normalAt().toTuple()) for f in faces]
    normals = [n for n in normals if abs(n[0]) < 1e-6 and n@direction > .35]
    if not normals:
        return
    normal = max(normals, key=lambda n: n@direction)
    # Half-space on the fixed side of the contact face.
    plane = cq.Plane(origin=tuple(point), xDir=(1,0,0), normal=tuple(normal))
    half = cq.Workplane(plane).rect(3*width, 8*radius).extrude(8*radius).val()
    if kind == "bearing_land":
        # A continuous face along the original extrusion. The return flank runs
        # back into the existing bar. Its lower seat remains intact.
        along = np.cross([1.,0.,0.],normal)
        if along @ (np.array(tab.Center().toTuple())-point) < 0:
            along *= -1
        for depth in (.35,.55,.75,.95):
            reach = radius*depth
            front = point + .045*normal
            tip = front + reach*along
            polygon = [front-.15*radius*along,tip,tip+.50*radius*normal,
                       center+.32*radius*normal,center]
            wire = cq.Wire.makePolygon([tuple([center[0]-width/2,*p[1:]]) for p in polygon],close=True)
            prism = cq.Solid.extrudeLinear(wire,[],(width,0,0))
            # Round the two exposed axial corners. Keep the planar bearing face and the seat.
            corners = [edge for edge in prism.Edges()
                       if abs(edge.Length()-width)<1e-7 and
                       min(np.linalg.norm(np.array(edge.Center().toTuple())[1:]-p[1:])
                           for p in (tip,tip+.50*radius*normal)) < 1e-6]
            if len(corners)!=2:
                continue
            blend = .12*radius
            rounded = prism.fillet(blend,corners)
            # Trim to the source-centred edit budget before export. C2 recomputes it independently.
            envelope = cq.Solid.makeCylinder(1.49*radius,width,tuple(center-[width/2,0,0]),(1,0,0))
            profile = original.fuse(rounded.intersect(envelope)).clean()
            if profile.isValid() and len(profile.Solids())==1:
                yield profile,dict(face_reach_mm=reach,edge_blend_mm=blend,face_normal=normal.tolist())
        return
    for growth in (.10,.20,.30,.36,.42,.48):
        blank = cq.Solid.makeCylinder(radius*(1+growth),width,
                                      tuple(center-[width/2,0,0]),(1,0,0))
        profile = blank.intersect(half).clean()
        if len(profile.Solids())==1:
            yield profile,dict(radial_growth_mm=radius*growth,face_normal=normal.tolist())


def propose_profile(scene, feedback, play, tilt, kind):
    if kind not in ("flat_face", "reseat_bar", "bearing_land"):
        raise ValueError("Unknown integral stop strategy")
    if not feedback.get("witness") or feedback['witness']['status']!='clear' or scene.hashes!=feedback['files']:
        raise ValueError("Expected a verified escape on the supplied STEP")
    nominal = feedback['nominal']
    contact = nominal['contact']
    angle = (contact['clear_sample_deg']+contact['blocked_deg'])/2
    chosen, counts = {}, dict(generated=0, support_rejected=0, barrier_rejected=0)
    for pair in contact['pairs']:
        i,j = pair['moving'],pair['fixed']
        if j in chosen:
            continue
        base = scene.fixed[j]
        size = round_bar(base)
        if size is None:
            return {}, {**counts, 'reason':'contacted stock is not a single cylindrical bar'}
        point = np.array(pair['point_mm'])
        point[0] = (max(scene.mb[i,0,0],scene.fb[j,0,0])+min(scene.mb[i,1,0],scene.fb[j,1,0]))/2
        # Transfer the near-contact point from the clear sample to the bracket midpoint.
        vertex = move(cq.Vertex.makeVertex(*point), scene.origin, angle-contact['clear_sample_deg'])
        point = np.array(vertex.toTuple())
        forward = np.cross([1.,0.,0.],point-scene.origin)
        forward /= np.linalg.norm(forward)
        tab = scene.at(i,angle,ZERO)
        supports = support_volumes(scene,j,base)
        if not supports:
            return {}, {**counts, 'reason':'no bonded support overlap to preserve'}
        eligible = []
        for shape,params in section_candidates(kind,base,tab,point,forward,size):
            counts['generated']+=1
            anchors = support_volumes(scene,j,shape)
            if any(anchors.get(k,0)+1e-5 < v for k,v in supports.items()):
                counts['support_rejected']+=1
                continue
            local = scene.against([shape])
            barrier = None
            for q in np.linspace(angle+.15,nominal['cap_deg']-.03,16):
                margin = blocking_margin(local,[(i,0)],q)
                if margin and margin['material_point_margin_mm'] > play+2*margin['distance_to_pivot_mm']*math.sin(math.radians(tilt)/2):
                    barrier = {**margin,'fixed':j}
                    break
            if not barrier:
                counts['barrier_rejected']+=1
                continue
            added=shape.cut(base).Volume()
            removed=base.cut(shape).Volume()
            center,radius,width=size
            info=dict(moving=i,fixed=j,strategy=kind,center_mm=point.tolist(),
                      width_mm=width,added_volume_mm3=added,removed_volume_mm3=removed,
                      support_before_mm3=supports,support_after_mm3=anchors,
                      source_center_mm=center.tolist(),source_radius_mm=radius,barrier=barrier,**params)
            eligible.append((added+removed,shape,info))
        if not eligible:
            return {},{**counts,'reason':'no section passed support and local barrier screens'}
        _,shape,info=min(eligible,key=lambda row:row[0])
        chosen[j]=(shape,info)
    return chosen, counts
