"""Check the exported design against original STEP solids and prescribed local edits."""
import math
import numpy as np
import cadquery as cq
from .step_motion import bounds


def preservation(original, repaired, edits):
    if original.owners!=repaired.owners or len(original.moving)!=len(repaired.moving):
        raise ValueError('STEP body decomposition changed')
    edited={edit['fixed']:edit for edit in edits}
    added=removed=outside=0.
    support_loss = 0.
    for j,(old,new) in enumerate(zip(original.fixed,repaired.fixed)):
        if j not in edited:
            # Independent booleans also catch mass-preserving relocation.
            removed+=old.cut(new).Volume()
            outside+=new.cut(old).Volume()
            continue
        delta=new.cut(old)
        added+=delta.Volume()
        removed+=old.cut(new).Volume()
        edit=edited[j]
        if edit.get("strategy") in ("bearing_land", "flat_face", "reseat_bar"):
            # Derive the edit envelope from the original solid, independent of the candidate.
            box = bounds(old)
            center = box.mean(axis=0)
            width = box[1,0] - box[0,0]
            radius = (box[1,1]-box[0,1])/2
            original_cylinder = cq.Solid.makeCylinder(radius,width,(box[0,0],*center[1:]),(1,0,0))
            if (original_cylinder.cut(old).Volume()+old.cut(original_cylinder).Volume()) > 1e-5:
                raise ValueError("Expected an original cylindrical stop")
            patch = cq.Solid.makeCylinder(1.5*radius,width,(box[0,0],*center[1:]),(1,0,0))
            for k,other in enumerate(original.fixed):
                if k!=j and original.owners[k]==original.owners[j] and old.distance(other)<1e-7:
                    seat = old.intersect(other)
                    if seat.Volume()>1e-6:
                        support_loss += seat.cut(new).Volume()
        else:
            width=edit['width_mm']
            patch=cq.Solid.makeCylinder(edit['radius_mm'],width,
                                        tuple(np.array(edit['center_mm'])-[width/2,0,0]),(1,0,0))
        outside+=delta.cut(patch).Volume()
    owners=set(original.owners)
    unchanged=all(original.hashes[name]==repaired.hashes[name]
                  for owner,name in original.files.items() if owner not in owners)
    def envelope(scene):
        boxes=np.concatenate([scene.mb,scene.fb])
        return np.array([boxes[:,0].min(0),boxes[:,1].max(0)])
    envelope_delta=float(abs(envelope(original)-envelope(repaired)).max())
    return dict(moving_files_identical=unchanged,added_mm3=added,removed_mm3=removed,
                added_outside_edit_regions_mm3=outside,rest_envelope_change_mm=envelope_delta,
                lost_support_mm3=support_loss,
                passed=bool(unchanged and support_loss<1e-5 and outside<1e-5 and removed<1e-5 and envelope_delta<1e-5))


def margin_check(barrier,translation_mm,tilt_deg):
    if barrier is None:
        return dict(passed=False)
    shift=translation_mm+2*barrier['distance_to_pivot_mm']*math.sin(math.radians(tilt_deg)/2)
    # For axial drift d, choose stock on the same physical edge at x-d.
    # Its nominal location cancels d. The tilt bound uses the farthest such
    # point from the joint origin, leaving the full translation budget radial.
    axial = 0.
    chord = 2*math.sin(math.radians(tilt_deg)/2)
    if barrier.get('axial_edge_halfspan_mm',0)>0 and barrier['material_point_margin_mm']>shift:
        axial = barrier['axial_edge_halfspan_mm']-1e-5
        if chord:
            x = abs(barrier['axial_coordinate_mm'])
            radial_sq = max(0.,barrier['distance_to_pivot_mm']**2-x**2)
            radius = (barrier['material_point_margin_mm']-translation_mm)/chord
            axial = min(axial, math.sqrt(max(0.,radius**2-radial_sq))-x)
        axial = max(0.,math.floor((axial-1e-5)*10)/10)
    return dict(passed=bool(barrier['material_point_margin_mm']>shift),
                separate_axial_travel_plus_minus_mm=axial,
                translation_norm_mm=translation_mm,orientation_error_deg=tilt_deg,
                maximum_point_displacement_mm=shift,barrier=barrier)
