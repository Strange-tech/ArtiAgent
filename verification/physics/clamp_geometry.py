"""Measure the unloaded clamping stroke of an axial screw and a rotary joint.

Only planar opposing faces are supported. Projected face contact is a geometric
prerequisite for preload, never a force measurement or proof of a safe torque.
"""

from itertools import combinations
import math

import fcl
import manifold3d as md
import numpy as np

from ..inventory import _body_parts
from ..solids import SurfaceDistances, solid, unit
from ..thread_motion import screw_path


_EPS = 1e-4  # mm, distinguish contact from float32 STL roundoff


def _planes(mesh, origin, frame, disk):
    """Union triangles on a common axial plane in their transverse projection."""
    vertices = (mesh.vertices - origin) @ frame
    normals = mesh.face_normals @ frame[:, 2]
    groups = {}
    for i in np.flatnonzero(abs(normals) > 1 - 1e-8):
        tri = vertices[mesh.faces[i]]
        if np.ptp(tri[:, 2]) > _EPS:
            continue
        sign = 1 if normals[i] > 0 else -1
        key = (sign, round(float(tri[:, 2].mean()), 4))
        groups.setdefault(key, []).append(tri[::sign, :2])
    planes = {1: [], -1: []}
    for (sign, depth), triangles in groups.items():
        patch = md.CrossSection(triangles) ^ disk
        if patch.area() > _EPS ** 2:
            planes[sign].append((depth, patch))
    return planes


def _contact(a, b, planes, angle=0.0):
    """First axial plane pair with a positive-area common patch."""
    choices = []
    for x, front in planes[a][1]:
        for y, back in planes[b][-1]:
            if y < x:
                continue
            area = front.rotate(angle) ^ back
            if area.area() > _EPS ** 2:
                choices.append((y - x, area))
    if not choices:
        return None
    gap = min(g for g, _ in choices)
    area = md.CrossSection()
    for g, patch in choices:
        if abs(g - gap) <= _EPS:
            area = area + patch
    # Closest point on each polygon edge, including boundaries of holes.
    radii = []
    for loop in area.to_polygons():
        d = np.roll(loop, -1, axis=0) - loop
        t = np.clip(-(loop * d).sum(axis=1) / np.maximum((d*d).sum(axis=1), 1e-30), 0, 1)
        radii.extend(np.linalg.norm(loop + t[:, None] * d, axis=1))
    if not radii:
        return None
    r = float(min(radii))
    if r > _EPS and (area ^ md.CrossSection.circle(r / 2, 16)).area() > 0:
        r = 0.0
    return dict(parts=[a, b], gap_mm=gap, projected_area_mm2=float(area.area()),
                inner_radius_mm=r)


def _probe(meshes, path, gaps, axis, pose, step):
    """Check screw seating and moving stack in a local receiver-fixed frame."""
    lead = float(step["thread"]["lead_mm"])
    total = lead * float(step["thread"]["turns"])
    stroke = float(sum(gaps))
    manager = SurfaceDistances()
    models = {p: manager.model(solid(meshes[p])) for p in path}

    def clash(a, b, tf):
        transform = fcl.Transform(tf[:3, :3].copy(), tf[:3, 3].copy())
        return bool(fcl.collide(fcl.CollisionObject(models[a], transform),
                                fcl.CollisionObject(models[b]),
                                fcl.CollisionRequest(), fcl.CollisionResult()))

    screw, seat = path[0], path[-1]
    prior = dict(zip(path, np.cumsum([0.] + gaps)))
    samples = min(48, max(6, math.ceil(stroke / lead * 36)))
    out = dict(advance_mm=stroke, lead_mm=lead, samples=samples + 1,
               sample_scope="One joint at rest, local stack only. Nominal helical "
                            "advance. Stop just short of each intended plane contact.")
    for advance in np.linspace(0, stroke, samples + 1):
        for a, b in combinations(path, 2):
            da = max(0., advance - prior[a])
            db = max(0., advance - prior[b])
            delta = max(0., da - db - 2 * _EPS)
            if a == screw:
                tf = pose(-advance / total)
                tf[:3, 3] -= axis * (advance - delta)
            else:
                tf = np.eye(4)
                tf[:3, 3] = delta * axis
            if clash(a, b, tf):
                return dict(**out, obstruction=[a, b], at_advance_mm=float(advance))
    # With bearing faces seated, take up possible thread backlash. A smooth
    # pin in a plain bore has no supporting flank and cannot establish preload.
    def rotates_into_receiver(degree):
        advance = stroke + lead * degree / 360
        tf = pose(-advance / total)
        tf[:3, 3] -= axis * (advance - stroke)
        return clash(screw, seat, tf)

    for degree in range(5, 361, 5):
        if rotates_into_receiver(degree):
            lo, hi = degree - 5, degree
            for _ in range(9):
                mid = (lo + hi) / 2
                if rotates_into_receiver(mid):
                    hi = mid
                else:
                    lo = mid
            return dict(**out, receiver_contact_sample_deg=hi,
                        receiver_contact_bracket_deg=[lo, hi],
                        angle_scope="Additional rotation at fixed axial depth. "
                        "Local bracket after a 5 degree sweep, not first contact proof.")
    return dict(**out, receiver_contact_sample_deg=None)


def _measure(meshes, plan, source, joint_name, fastener, out):
    joint = next(j for j in source["joints"] if j["name"] == joint_name)
    if joint["type"] not in ("revolute", "continuous"):
        raise ValueError("Expected an axial friction pivot")
    steps = {s["part"]: s for s in plan["assembly"]}
    step = steps[fastener]
    spec = step["thread"]
    receiver = spec["receiver"]
    screw = meshes[fastener]
    axis, pose, _ = screw_path(step, screw.vertices)
    origin = np.asarray(spec["origin_mm"])
    if (np.linalg.norm(np.cross(axis, unit(joint["axis"]))) > 1e-5
            or np.linalg.norm(np.cross(axis, joint["origin_mm"] - origin)) > _EPS):
        raise ValueError("Thread is not coaxial with the requested pivot")

    owners = plan["parts"]
    fused = plan.get("fused", {})
    sides = [owners[fused[k]] if k in fused else k
             for k in (joint["parent"], joint["child"])]
    hardware = {n for n, s in steps.items() if "thread" in s}
    hardware.update(p["part"] for p in plan.get("pins", []))
    issues = []
    main = _body_parts(meshes, plan, source, hardware, issues)
    if issues:
        raise ValueError("; ".join(issues))
    if (owners[fastener] != owners[receiver] or owners[receiver] not in sides
            or receiver != main[owners[receiver]] or len(set(sides)) != 2):
        raise ValueError("Receiver must be the main body of the screw's side of this pivot")
    moving = main[next(k for k in sides if k != owners[receiver])]
    tangent = unit(np.cross(axis, np.eye(3)[np.argmin(abs(axis))]))
    frame = np.column_stack([tangent, np.cross(axis, tangent), axis])
    radius = float(np.linalg.norm(np.cross(screw.vertices - origin, axis), axis=1).max())
    # Restrict the back-bearing estimate to the vicinity of this screw, avoiding
    # unrelated flat faces on the same arm. No contact credit for distant stock.
    disk = md.CrossSection.circle(2 * radius, 128)
    names = [n for n in meshes if owners[n] in sides and n not in hardware]
    planes = {n: _planes(meshes[n], origin, frame, disk) for n in names + [fastener]}
    back = _contact(moving, receiver, planes)
    if not back:
        raise ValueError("No projected reaction face on the receiver")
    routes = []
    for front in [moving] + [n for n in names if n not in (moving, receiver)]:
        path = [fastener, front] + ([] if front == moving else [moving]) + [receiver]
        faces = [_contact(a, b, planes) for a, b in zip(path, path[1:])]
        if all(faces):
            routes.append((sum(f["gap_mm"] for f in faces), path, faces))
    if not routes:
        raise ValueError("No planar load path via the opposite link and at most one washer")
    stroke, path, faces = min(routes, key=lambda x: x[0])
    if sum(abs(cost - stroke) < _EPS for cost, _, _ in routes) > 1:
        raise ValueError("Ambiguous parallel contact stacks")
    out.update(face_gap_mm=stroke, stack=path, faces=faces,
               effective_radius_mm=back["inner_radius_mm"],
               projected_area_mm2=back["projected_area_mm2"],
               scope="Single friction interface opposite the head. Minimum radius "
                     "on projected reaction patch at rest. No pressure, material "
                     "strength, transfer through remote joints or preload verification.")
    for i, name in enumerate(path[:-2]):
        bypass = _contact(name, receiver, planes)
        need = sum(f["gap_mm"] for f in faces[i:])
        if bypass and bypass["gap_mm"] <= need + _EPS:
            out.update(stop=bypass, stroke_shortfall_mm=need - bypass["gap_mm"])
            if bypass["gap_mm"] < need - _EPS and name != fastener:
                return dict(out, status="blocked",
                            reason="Spacer reaches receiver before the friction stack closes")
            if abs(bypass["gap_mm"] - need) <= _EPS:
                raise ValueError("Simultaneous hard stop may bypass the friction face")
    probe = _probe(meshes, path, [f["gap_mm"] for f in faces], axis, pose, step)
    out["seating"] = probe
    if "obstruction" in probe:
        return dict(out, status="blocked", reason="Contact before nominal face closure "
                    "on sampled tightening path")
    if not probe["receiver_contact_sample_deg"]:
        raise ValueError("No rotational receiver contact at seated depth")
    angle = stroke / probe["lead_mm"] * 360 + probe["receiver_contact_sample_deg"]
    out["thread_contact_deg"] = angle
    if spec["hand"] == "left":
        angle *= -1
    seated = _contact(fastener, path[1], planes, angle)
    if not seated or abs(seated["gap_mm"] - faces[0]["gap_mm"]) > _EPS:
        raise ValueError("Head bearing patch changes level during seating")
    out["seated_head_area_mm2"] = seated["projected_area_mm2"]
    if back["inner_radius_mm"] <= _EPS:
        raise ValueError("No positive lower estimate of the reaction moment arm")
    return dict(out, status="measured", reason="Sampled planar clamp stack. Receiver "
                "collision at fixed stroke is only evidence of possible flank support.")


def clamp_geometry(meshes, plan, source, joint_name, fastener):
    """Measure clearance and moment arm without assuming the screw is tightened."""
    out = dict(joint=joint_name, fastener=fastener, face_gap_mm=None, thread_contact_deg=None,
               effective_radius_mm=None)
    try:
        return _measure(meshes, plan, source, joint_name, fastener, out)
    except (ValueError, RuntimeError, TypeError, KeyError, IndexError, StopIteration,
            ArithmeticError) as exc:
        return dict(out, status="unknown", reason=str(exc) or "Missing joint")
