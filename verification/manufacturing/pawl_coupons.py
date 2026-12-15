"""Planar, removable-wheel coupons for a single measured tooth pitch.

These are local test rigs. The axle is open at the top for straight placement.
The tooth comes from a section of the archived rotor, excluding nonperiodic
stops. The arm, handle and pivot are coupon geometry, not a repair of the host.
"""
import math
from pathlib import Path

import manifold3d as md
import numpy as np
import trimesh

from modeling.export import save
from synthesis.preprocess import sha
from verification.solids import load_volume, solid
from verification.physics.elastic_pawl import evaluate
from verification.manufacturability import export_plates, plate_checks
from verification.manufacturing.fidelity import inspect_fidelity


def _unit(angle):
    return np.array([math.cos(angle), math.sin(angle)])


def pitch_points(wheel, z, start_deg, teeth):
    """Recover the corners of one polygonal tooth between two radial valleys."""
    width = 360 / teeth
    sections = solid(wheel).slice(z).simplify(0.00005).to_polygons()
    ring = max(sections, key=lambda p: np.linalg.norm(p, axis=1).max())
    angles = (np.rad2deg(np.arctan2(ring[:, 1], ring[:, 0]))-start_deg+0.001) % 360-0.001
    keep = (angles >= -.001) & (angles < width+.001)
    idx = np.argsort(angles[keep])
    a, r = angles[keep][idx], np.linalg.norm(ring[keep], axis=1)[idx]
    if (len(a) < 3 or abs(a[0]) > .001 or abs(a[-1]-width) > .001
            or abs(r[0]-r[-1]) > .001 or np.max(r)-r[0] < .2 or np.min(r) < r[0]-.001):
        raise ValueError("Select an intact pitch from valley to valley")
    a[0] = 0.
    return [(float(t), float(d)) for t, d in zip(a[:-1], r[:-1])]


def _rect(x, y, X, Y):
    return md.CrossSection.square([X-x, Y-y]).translate([x, y])


def _disc(r):
    return md.CrossSection.circle(r, 96)


def _mesh(obj):
    raw = obj.to_mesh64()
    m = trimesh.Trimesh(raw.vert_properties[:, :3], raw.tri_verts)
    if not m.is_volume or len(m.split(only_watertight=False)) != 1:
        raise ValueError("Need one watertight connected coupon")
    return m


def fixture(family, pitch, teeth=16):
    """A flat printed, in-plane cantilever, filleted root, open slip fit and witness marks."""
    ratchet = family == 'ratchet'
    if family not in ('indexing_gear', 'ratchet') or teeth != 16:
        raise ValueError("The fixture is for 16-tooth wheels only")
    blank = md.CrossSection([[r*_unit(math.radians(t+i*360/teeth))
                              for i in range(teeth) for t,r in pitch]])
    inner = max(r for t,r in pitch) + .85
    root, height, t = 31., 7.2, 1.8
    if not (9.95 < pitch[0][1] < 11.05 and 11.75 < inner-.85 < 12.45):
        raise ValueError("Tooth band outside fixture range")
    # Keep the nose clear of the first seat, but well inside the tip diameter.
    x = pitch[0][1] + (.87 if ratchet else .70)
    sides = ([(x, -.94), (inner+.3, -2.35), (inner+.3, -.42), (x, -.42)]
             if ratchet else [(x, -.22), (inner+.3, -1.87), (inner+.3, 1.87), (x, .22)])
    tongue = _rect(inner, -4.6, inner+t, root+4) + md.CrossSection([sides])
    foot = _rect(-3, root, inner+t+1.3, root+5)
    fillet = _rect(inner-2,root-2,inner+.15,root+.2) - _disc(2).translate([inner-2,root-2])
    handle = (_disc(9) + _rect(-3,0,3,root+4)).extrude(1.6)
    frame = (handle + (tongue+foot+fillet).extrude(height)
             + _disc(5).extrude(2) + _disc(3).extrude(9.6))
    # One raised dot on each indexing part, two on each ratchet part.
    n = 2 if ratchet else 1
    for i in range(n):
        frame += _disc(.98).translate([1+4*i,root+2.5]).extrude(.8).translate([0,0,height-.2])
    # The turning boss and radial index are on the upper face. The bottom is flat.
    grip = md.CrossSection([[6.9*_unit(i*math.pi/6) for i in range(12)]])
    disk = blank.extrude(height-2) + grip.extrude(10.8)
    disk += _rect(5.5,-.55,9.55,.55).extrude(6)
    for i in range(n):
        disk += _disc(.78).translate([-5.,(i-(n-1)/2)*2.6]).extrude(11.4)
    disk -= _disc(3.3).extrude(13).translate([0,0,-.25])
    spec = dict(mode="preloaded", outward=[1,0,0], toward_root=[0,1,0],
                section_z_mm=4.53, root_mm=root, nose_half_mm=2.6, steps=256)
    return _mesh(frame), _mesh(disk.translate([0,0,2])), spec


def _assembly(frame, wheel):
    """Check a fixed-angle drop along Z by sweeping the actual wheel upwards."""
    f, w = solid(frame), solid(wheel)
    # Exact union of vertical sweeps of the piecewise prismatic wheel slabs.
    levels = np.unique(wheel.vertices[:, 2])
    prism = md.Manifold()
    for low, high in zip(levels, levels[1:]):
        if high-low > 1e-5:
            prism += w.slice((high+low)*.5).extrude(high-low+12).translate([0,0,low])
    v = abs((prism ^ f).volume())
    return dict(swept_overlap_mm3=v, axial_travel_mm=12, seated_overlap_mm3=abs((f^w).volume()),
                status="pass" if v < 1e-6 else "conflict",
                scope="Axial insertion at indexed seat, one-sided tray support. No upper retainer.")


def build(out, references, profile, *, run_slicer=True):
    """references contains (family, archived wheel STL path, section Z, valley angle)."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    all_parts, evidence = {}, {}
    for family, path, z, phase in references:
        label = dict(indexing_gear="Index",ratchet="Ratchet")[family]
        pitch = pitch_points(load_volume(path)[0], z, phase, 16)
        base, wheel, spec = fixture(family, pitch)
        for name, body in ((label+"Base", base), (label+"Wheel", wheel)):
            body.export(out/(name+".stl"))
            all_parts[name] = load_volume(out/(name+".stl"))[0]
        base, wheel = all_parts[label+"Base"], all_parts[label+"Wheel"]
        row = evaluate(wheel,base,[0,0,0],[0,0,1],16,family,spec,profile)
        save(out/(label+"-trace.json"),row.pop("trace", []))
        row.update(pitch_points=pitch, source_sha256=sha(path), section_z_mm=z, start_deg=phase,
                   assembly=_assembly(base,wheel), spec=spec)
        evidence[family] = row
    save(out/"local.json",evidence)
    plan = dict(parts={k:k for k in all_parts}, bed_mm=[256]*3,
                print_rotation_deg={k:[0,0,0] for k in all_parts}, plate_margin_mm=68,
                part_spacing_mm=8)
    save(out/"plan.json",plan)
    plates, checks = export_plates(out, all_parts, plan)
    if run_slicer:
        plate_checks(plates,all_parts,plan,checks,False,lambda _:None,snap_profile=profile)
        checks.append(inspect_fidelity(out,checks))
    else:
        from .plates import layout
        from .bambu_profile import resolve_a1
        checks.append(layout(plates, {k: load_volume(plates/(k+".stl"))[0] for k in all_parts}, plan))
        resolve_a1(plates/"profiles", snap_profile=profile)
    save(out/"checks.json",checks)
    return evidence, checks
