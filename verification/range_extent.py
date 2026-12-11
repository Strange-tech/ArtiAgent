"""Continue a replayed range violation along its displaced joint axis."""
import math

from .analysis import current
from .finite_motion.multi_paths import MultiScene
from .finite_motion.search import group
from .range_escape import path_travel
from .solids import unit


def measure(work, witness):
    if witness["kind"] not in ("detour", "axial", "independent_range") or witness.get("connector"):
        raise ValueError("Expected a fixed-group range witness")
    meshes, plan, src = current(work)
    j = next(j for j in src["joints"] if j["name"] == witness["joint"])
    scene = MultiScene(meshes, group(plan, src, j, None), j["origin_mm"], 0)
    path = list(witness["path"])
    checked = scene.recheck(path)
    if checked["status"] != "clear":
        return dict(status="unavailable", original_path=checked["status"])
    rotary = j["type"] == "revolute"
    scale = math.pi / 180 if rotary else 1.0
    start = path_travel(j, path)[-1] / scale
    sign = 1 if witness["side"] == "upper" else -1
    axis = unit(j["axis"])
    horizon = 360.0 if rotary else max(10., abs(j["limits"][1] - j["limits"][0]))
    lo, hi, step = 0., None, min(2., horizon)
    pair = None
    for _ in range(32):
        q = min(horizon, lo + step) if hi is None else (lo + hi)/2
        delta = (sign*(q-lo)*scale*axis).tolist()
        zero = [0.,0.,0.]
        edge = dict(child=dict(rotvec_rad=delta if rotary else zero,
                               shift_mm=zero if rotary else delta))
        r = scene.recheck(path + [edge])
        if r["status"] == "clear":
            path.append(edge)
            lo = q
            step *= 2
        elif r["status"] == "blocked" and r.get("fraction") is not None:
            hi = lo + (q-lo)*r["fraction"]
            pair = r["parts"]
        else:
            break
        if lo == horizon or (hi is not None and hi-lo <= 0.02):
            break
    return dict(status="bracketed" if hi is not None else "lower_bound_only",
                joint=j["name"], side=witness["side"], unit="deg" if rotary else "mm",
                original_reach=start, reachable=start+sign*lo,
                blocked_at=None if hi is None else start+sign*hi, blocking_parts=pair,
                scope="This replayed path and its straight continuation only, nominal rigid solids.")
