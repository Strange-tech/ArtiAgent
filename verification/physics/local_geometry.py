"""Prescribed starting poses for short free-body trials, with geometric screening.

Assembly coordinates are in mm, scalar translations in mm and angles in radians.
These transforms seed a new trial only. They provide no forces or constraints.
"""
from itertools import combinations

import numpy as np
from scipy.spatial.transform import Rotation

from ..dof import MULTI, validate_stages
from ..explore import _components, chains, pose
from ..fixed import groups
from ..material import material_components
from ..solids import SurfaceDistances, intersection_state, solid


def _frames(plan, source, samples, *, include_stationary=False):
    """Use the same joint factorization and hardware ownership as coupled sweeps."""
    groups(source, plan)
    validate_stages(plan, source)
    links = chains(source)
    joints = source["joints"]
    if (len({j["name"] for j in joints}) != len(joints)
            or len({j["child"] for j in joints}) != len(joints)
            or len(links) != len(joints)+1
            or any(j["parent"] not in links or j["child"] not in links for j in joints)):
        raise ValueError("Expected a rooted source tree with distinct joints")
    controls = {j["name"] for j in joints if j["type"] != "fixed"}
    if any(not isinstance(q, dict) or q.keys() - controls for q in samples):
        raise ValueError("Expected coordinate maps for movable source joints")
    paths, limits, qs = _components(
        {p: links[owner] for p, owner in plan["parts"].items()}, joints,
        samples, plan.get("joint_stages", {}))
    continuous = {j["name"] for j in joints if j["type"] == "continuous"}
    if any(j["type"] not in MULTI and j["type"] not in
           ("prismatic", "revolute", "continuous", "fixed") for j in joints):
        raise ValueError("Unsupported source joint")
    for q in qs:
        for name, interval in limits.items():
            value = q.get(name, 0.)
            if (isinstance(value, bool) or not isinstance(value, (int, float, np.floating, np.integer))
                    or not np.isfinite(float(value))
                    or (name not in continuous and not interval[0] <= value <= interval[1])):
                raise ValueError(f"Invalid or out-of-range coordinate for {name}")
    # Fixed descendants and all pieces on a link use the same world transform.
    active = {name for name in limits if include_stationary
              or any(q.get(name, 0.) != qs[0].get(name, 0.) for q in qs)}
    motion = {n: tuple(j["name"] for j in chain if j["name"] in active)
              for n, chain in paths.items()}
    frames = [{n: pose(chain, q) for n, chain in paths.items()} for q in qs]
    if any(not np.isfinite(matrix).all() for frame in frames for matrix in frame.values()):
        raise ValueError("Nonfinite initial pose")
    return frames, motion


def _encode(frame):
    out = {}
    for n, matrix in frame.items():
        quat = Rotation.from_matrix(matrix[:3, :3]).as_quat()
        out[n] = matrix[:3, 3].tolist() + quat[[3, 0, 1, 2]].tolist()
    return out


def body_poses(plan, source, coordinates):
    """Return assembly-to-world [tx,ty,tz,qw,qx,qy,qz] for every physical part."""
    frames, _ = _frames(plan, source, [coordinates])
    return _encode(frames[0])


def _solids(meshes, plan):
    if not meshes or set(meshes) != set(plan["parts"]):
        raise ValueError("All assembly solids are required")
    bodies = {}
    for n, mesh in meshes.items():
        if not mesh.is_volume:
            raise ValueError(f"{n} is not a closed oriented solid")
        bodies[n] = solid(mesh)
        if len(material_components(bodies[n])) != 1:
            raise ValueError(f"{n} has disconnected solids")
    return bodies


def _nearby(meshes, frame, pairs, radius=np.inf):
    """Order candidate pairs by a conservative AABB distance lower bound."""
    bounds = {}
    for n, transform in frame.items():
        v = meshes[n].vertices @ transform[:3, :3].T + transform[:3, 3]
        bounds[n] = v.min(axis=0), v.max(axis=0)
    near = []
    for a, b in pairs:
        lo, hi = bounds[a]
        low, high = bounds[b]
        delta = np.maximum(0., np.maximum(low-hi, lo-high))
        d2 = float(delta @ delta)
        if d2 <= radius * radius:
            near.append((d2, a, b))
    return sorted(near)


def check_start(meshes, plan, source, coordinates):
    """Test *all* solids, including co-moving hardware and nested volumes.

    Touching boundaries need a fitted contact model. A disjoint pair of
    boundaries alone cannot rule out one solid being inside another.
    """
    result = dict(status="unknown", poses={}, findings=[], min_gap_mm=None)
    findings = result["findings"]
    pair = []
    try:
        frames, _ = _frames(plan, source, [coordinates])
        frame = frames[0]
        result["poses"] = _encode(frame)
        bodies = _solids(meshes, plan)
        distances = SurfaceDistances()
        best = np.inf
        blocked = False
        for d2, a, b in _nearby(meshes, frame, combinations(sorted(frame), 2)):
            if d2 > max(best, 1e-7)**2:
                break
            pair = [a, b]
            relative = np.linalg.inv(frame[b]) @ frame[a]
            gap = distances.gap(bodies[a], bodies[b], relative)
            best = min(best, gap)
            if d2 > 1e-14:
                continue
            cut = bodies[a].transform(relative[:3]) ^ bodies[b]
            state = intersection_state(cut)
            if state == "penetration":
                findings.append(dict(parts=pair, reason="Initial penetration",
                                     volume_mm3=float(cut.volume()), state="blocked"))
                blocked = True
            elif state == "unknown":
                findings.append(dict(parts=pair, reason="Unresolved initial intersection", state="unknown"))
            elif state == "contact" or gap <= 1e-7:
                findings.append(dict(parts=pair, reason="Initial contact requires a fit model",
                                     surface_gap_mm=gap, state="unknown"))
        result.update(status="blocked" if blocked else "unknown" if findings else "clear",
                      min_gap_mm=0. if blocked else float(best) if np.isfinite(best) else None)
    except (KeyError, TypeError, ValueError, ArithmeticError, RuntimeError, IndexError) as exc:
        findings.append(dict(parts=pair, reason=str(exc), state="unknown"))
    return result


def proximity_profile(meshes, plan, source, samples, *, radius_mm=2.0, include_stationary=False):
    """Sample unsigned surface gaps for scheduling only, never for acceptance.

    Omitted pairs share the same motion or exceed the planning radius at that
    sample. Set include_stationary=True for single poses or to retain pairs
    whose distinguishing joints do not move. Identical FK chains stay excluded.
    Invalid inputs and distance query errors propagate as unknown data to the
    caller. Use check_start to rule out interpenetration at a selected pose.
    """
    if not np.isfinite(radius_mm) or radius_mm < 0:
        raise ValueError("Expected a finite nonnegative planning radius")
    samples = list(samples)
    if not samples:
        return []
    frames, motion = _frames(plan, source, samples, include_stationary=include_stationary)
    bodies = _solids(meshes, plan)
    pairs = [(a, b) for a, b in combinations(sorted(bodies), 2) if motion[a] != motion[b]]
    distances = SurfaceDistances()
    profiles = []
    for frame in frames:
        profile = {}
        for _, a, b in _nearby(meshes, frame, pairs, radius_mm + 1e-7):
            relative = np.linalg.inv(frame[b]) @ frame[a]
            gap = distances.gap(bodies[a], bodies[b], relative)
            if gap <= radius_mm:
                profile[a, b] = gap
        profiles.append(profile)
    return profiles
