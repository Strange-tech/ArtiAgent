"""Look for ways around a stop while keeping hardware in its assigned group.

All submitted paths start at rest. A checked escape disproves a travel limit.
Exhausting this finite family of detours gives no upper bound on travel.
"""

import math

import numpy as np
from scipy.spatial.transform import Rotation

from .finite_motion.multi_paths import MultiScene
from .finite_motion.paths import Exhausted, edge, vec
from .finite_motion.search import group
from .solids import unit


def path_travel(joint, path):
    """Signed child travel at path vertices, including zero at the seat.

    A slider measures the moving pivot's axial translation. A hinge measures
    twist about the source axis, with winding. A winding cannot be recovered
    from the endpoint matrix alone. Split each world rotation into arcs of at
    most pi/2. The quaternion on each arc is a positive linear combination of
    its ends, with coefficients summing to at least one. The same holds after
    projection onto (scalar, axial vector component). If that chord stays away
    from zero, the argument follows the short arc and its change is unambiguous.
    A transverse half-turn can make the twist undefined. Abstain in that case.
    """
    axis = unit(joint["axis"])
    kind = joint["type"]
    if kind not in ("revolute", "continuous", "prismatic"):
        raise ValueError("Unsupported range coordinate")
    values = [0.0]
    q = Rotation.identity()
    z = 1.0 + 0j
    for step in path:
        value = values[-1]
        child = step.get("child")
        if child is not None and kind == "prismatic":
            value += float(vec(child["shift_mm"]) @ axis)
        elif child is not None:
            w = vec(child["rotvec_rad"])
            count = max(1, math.ceil(np.linalg.norm(w) / (math.pi / 2)))
            dr = Rotation.from_rotvec(w / count)
            for _ in range(count):
                q = dr * q
                x = q.as_quat()
                end = complex(x[3], x[:3] @ axis)
                delta = end - z
                t = min(1.0, max(0.0, -(z.conjugate() * delta).real / abs(delta)**2)) if delta else 0.0
                if abs(z + t * delta) <= 1e-8:
                    raise ValueError("Ambiguous hinge twist near a transverse half-turn")
                ratio = z.conjugate() * end
                value += 2 * math.atan2(ratio.imag, ratio.real)
                z = end
        values.append(value)
    return values


def _detours(joint, limit, tolerance, sign, radius):
    """Try lifting, shifting, tilting and advancing together or in sequence."""
    z = unit(joint["axis"])
    u = unit(np.cross(z, np.eye(3)[np.argmin(abs(z))]))
    v = np.cross(z, u)
    zero = np.zeros(3)
    slider = joint["type"] == "prismatic"
    forward, shift = (zero, z) if slider else (z, zero)
    directions = (u, v) if slider else (z, u, v)
    # Interleave directions, sizes and approach poses. These scales guide the
    # search only. Neither the physical tolerance nor the nominal limits change.
    setback = 0.5 if slider else math.radians(2)
    inside = limit - sign * min(abs(limit), setback) if sign * limit > 0 else limit
    plans = [
        (inside, 0.5, False),
        (limit, 0.15, False),
        (inside, 1.5, False),
        (0.0, 0.5, True),
        (inside, 0.04, True),
        (0.0, 3.0, False),
        (limit, 0.5, True),
        (0.0, 1.5, True),
        (inside, 3.0, False),
        (limit, 0.04, False),
        (0.0, 6.0, False),
        (inside, 0.15, True),
    ]
    for start, size, simultaneous in plans:
        target = limit + sign * (tolerance + min(size / 4, 0.25) * (1 if slider else 1 / radius))
        approach = [{"child": edge(forward * start, shift * start)}] if start else []
        dw, dx = forward * (target - start), shift * (target - start)
        offsets = [(zero, d * size) for d in directions]
        offsets.extend((d * min(0.2, size / radius), zero) for d in (u, v))
        for rotation, translation in offsets:
            for direction in (1, -1):
                w, x = direction * rotation, direction * translation
                if simultaneous:
                    yield approach + [{"child": edge(w + dw, x + dx)}]
                else:
                    yield approach + [{"child": edge(w, x)}, {"child": edge(dw, dx)}]


def _clear(scene, path, prefixes):
    """Cache only continuously checked prefixes, never isolated poses."""
    state = scene.rest()
    key = ()
    for step in path:
        move = step["child"]
        key += (tuple(move["rotvec_rad"] + move["shift_mm"]),)
        if key not in prefixes:
            checked = scene.check(state, step)
            prefixes[key] = scene.move(state, step) if checked["status"] == "clear" else None
        state = prefixes[key]
        if state is None:
            return False
    return True


def _search_end(scene, joint, side, endpoint, radius, trials):
    sign = -1 if side == "lower" else 1
    limit = float(endpoint["limit"])
    tol = float(endpoint["tolerance"])
    result = dict(status="unknown", limit=limit, tolerance=tol, attempts=0,
                  reason="no_replayed_escape", replays=0)
    if not (math.isfinite(limit) and math.isfinite(tol) and tol >= 0):
        raise ValueError("Expected a finite limit and nonnegative finite tolerance")
    prefixes = {}
    for path in _detours(joint, limit, tol, sign, radius):
        if result["attempts"] >= trials:
            result["reason"] = "trial_budget"
            break
        result["attempts"] += 1
        try:
            if not _clear(scene, path, prefixes):
                continue
        except Exhausted:
            result["reason"] = "distance_budget"
            break
        try:
            values = path_travel(joint, path)
        except ValueError:
            continue
        extra = sign * (values[-1] - limit)
        if extra <= tol + 1e-9 * max(1, abs(limit), tol):
            continue
        result["replays"] += 1
        replay = scene.recheck(path)
        if replay["status"] != "clear":
            continue
        result.update(status="fail", reason="replayed_overtravel", path=path,
                      replay=replay, travel=values[-1], travel_path=values, extra=extra)
        break
    return result


def search_escape(meshes, owners, source, bodies, distances, joint, nominal, *, budget=240):
    """Search both limits independently. Budget counts candidate paths in total.

    Triangle distance queries have a separate exploration cap of 128 per
    allocated trial, pooled per side. Rest checks, box tests and the independent
    replay are outside that cap. Bodies and distances belong to the nominal
    checker. Build fresh geometry from meshes here to avoid trusting its cache.
    """
    if not isinstance(budget, int) or budget < 0:
        raise ValueError("Expected a nonnegative integer trial budget")
    out = dict(stage="range_escape", joint=joint["name"], unit=nominal["unit"],
               status="not_applicable", budget=budget, moving=[],
               scope="Rigid child subtree with assigned hardware. Other groups fixed. "
                     "Signed pivot travel or unwrapped twist. No operational or global bound.",
               stats=dict(attempts=0, distance_queries=0, distance_budget=128*budget,
                          replays=0, replay_outside_budget=True))
    pending = []
    for side in ("lower", "upper"):
        e = nominal.get(side)
        if e is None or joint["type"] == "continuous":
            out[side] = dict(status="not_applicable", reason="no_bound")
        elif e["status"] == "fail":
            out[side] = dict(status="not_applicable", reason="already_witnessed")
        else:
            pending.append(side)
            out[side] = dict(status="unknown", reason="not_searched")
    if not pending:
        return out
    out["status"] = "unknown"
    if nominal["coverage"] != "pass":
        out["reason"] = "coverage_not_established"
        return out
    if not budget:
        out["reason"] = "trial_budget"
        return out
    if (set(meshes) != set(owners) or set(bodies) != set(meshes)
            or joint["parent"] not in owners.values() or joint["child"] not in owners.values()):
        out["reason"] = "missing_geometry"
        return out
    pivot = vec(joint["origin_mm"])
    moving = group({"parts": owners}, source, joint, None)
    out["moving"] = sorted(moving)
    scene = MultiScene(meshes, moving, pivot, 0)
    if scene.issues:
        out.update(reason="invalid_rest", rest_issues=scene.issues)
        return out
    radius = max(1.0, max(float(np.linalg.norm(meshes[k].vertices-pivot, axis=1).max())
                          for k in moving))
    for i, side in enumerate(pending):
        trials = budget // len(pending) + int(i < budget % len(pending))
        scene.budget = scene.calls + 128 * trials
        row = _search_end(scene, joint, side, nominal[side], radius, trials)
        out[side] = row
        for key in ("attempts", "replays"):
            out["stats"][key] += row[key]
        if row["status"] == "fail":
            out["status"] = "fail"
    out["stats"]["distance_queries"] = scene.calls
    return out
