"""Verify reversible rigid approach segments and search a bounded set of detours."""

import math
import numpy as np
from trimesh import transformations as tf
from .solids import path_check, unit


def vec(x):
    a = np.asarray(x, float)
    if a.shape != (3,) or not np.isfinite(a).all():
        raise ValueError("Expected finite XYZ")
    return a


def segment(body, s):
    if set(s) - {"shift_mm", "axis", "pivot_mm", "angle_deg"}:
        raise ValueError("Unknown route segment fields")
    shift = vec(s.get("shift_mm", [0, 0, 0]))
    angle = math.radians(float(s.get("angle_deg", 0)))
    if not np.isfinite(angle) or abs(angle) > 2 * math.pi:
        raise ValueError("Invalid route angle")
    axis = unit(s["axis"]) if angle else np.array([1.0, 0, 0])
    pivot = vec(s["pivot_mm"]) if angle else np.zeros(3)
    speed = float(np.linalg.norm(shift))
    if angle:
        verts = body.to_mesh64().vert_properties[:, :3]
        speed += abs(angle) * float(
            np.linalg.norm(np.cross(verts - pivot, axis), axis=1).max()
        )

    def pose(t):
        T = tf.rotation_matrix(t * angle, axis, pivot)
        T[:3, 3] += shift * t
        return T

    return pose, speed


def advance(name, solids, others, step, distances):
    a = solids[name]
    pose, speed = segment(a, step)
    unknown = None
    for b in others:
        state, t = path_check(
            a,
            solids[b],
            pose,
            speed,
            depth=17,
            budget=8192,
            distances=distances,
            motion_key=["segment", step],
        )
        if state != "clear":
            hit = dict(state=state, obstacle=b, fraction=t)
            if state == "blocked":
                return None, hit
            unknown = hit
    if unknown:
        return None, unknown
    return {**solids, name: a.transform(pose(1)[:3])}, dict(state="clear")


def replay(name, route, others, solids, distances):
    from .connector_retention import withdraw

    if set(route) != {"segments", "exit"} or len(route["segments"]) > 24:
        raise ValueError("Supply at most 24 reverse segments and an exit ray")
    for i, s in enumerate(route["segments"]):
        solids, event = advance(name, solids, others, s, distances)
        if solids is None:
            return dict(event, segment=i, route=route)
    result = withdraw(name, unit(route["exit"]), others, solids, distances)
    return dict(result, segment=len(route["segments"]), route=route)


def search(name, outward, others, solids, distances, budget=100):
    """Search in reverse. The exit ray must clear all installed parts to infinity."""
    from .connector_retention import withdraw

    axes = [*np.eye(3), *-np.eye(3)]
    outward = unit(outward)
    lo, hi = np.reshape(solids[name].bounding_box(), (2, 3))
    center = (lo + hi) / 2
    span = max(1.0, float(np.dot(abs(outward), hi - lo)))
    tries = 0

    def exit_from(current, segments):
        nonlocal tries
        for axis in axes:
            if tries >= budget:
                return None
            tries += 1
            if withdraw(name, axis, others, current, distances)["state"] == "clear":
                route = dict(segments=segments, exit=axis.tolist())
                # Always independently replay from the released or seated pose.
                result = replay(name, route, others, solids, distances)
                if result["state"] == "clear":
                    return dict(result, attempts=tries)

    found = exit_from(solids, [])
    if found:
        return found
    reachable = [(solids, [], center)]
    for length in [span + 1, span * 0.5, span * 1.5, span * 0.25, span * 2, span * 0.1]:
        if tries >= budget:
            break
        s = dict(shift_mm=(outward * length).tolist())
        tries += 1
        current, _ = advance(name, solids, others, s, distances)
        if current is None:
            continue
        found = exit_from(current, [s])
        if found:
            return found
        reachable.append((current, [s], center + outward * length))
    for axis in axes:
        for current, steps, p in reversed(reachable):
            if tries >= budget:
                break
            s = dict(axis=axis.tolist(), pivot_mm=p.tolist(), angle_deg=90)
            tries += 1
            turned, _ = advance(name, current, others, s, distances)
            if turned is None:
                continue
            found = exit_from(turned, steps + [s])
            if found:
                return found
    return dict(
        state="unknown", attempts=tries, reason="No certified detour in bounded search"
    )


def approach(step, outward, others, solids, distances):
    from .connector_retention import withdraw

    name = step["part"]
    if "route" in step:
        return replay(name, step["route"], others, solids, distances)
    direct = withdraw(name, outward, others, solids, distances)
    if direct["state"] == "clear" or not step.get("auto_route"):
        return direct
    if direct.get("travel_mm") == 0:
        return direct
    alternative = search(name, outward, others, solids, distances)
    if alternative["state"] == "clear":
        return dict(alternative, direct=direct)
    return dict(direct, detour_search=alternative)
