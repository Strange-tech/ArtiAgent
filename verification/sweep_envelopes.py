"""Full-box clearance certificates for rotating and translating rigid meshes.

Each certificate covers *all* pairs of boundary triangles. It is only usable
after ruling out solid containment at rest. Projection tests are sufficient,
not necessary: overlapping intervals leave the pair for further subdivision
or for the normal mesh-distance and intersection checks in dof._pair.
"""


import numpy as np


def _unit(v):
    return v / np.linalg.norm(v)


def _triangle_min(tri):
    """Lower-bound distance from the origin using supporting directions.

    The nearest vertex is not a valid bound for triangle interiors. Instead
    project the entire face onto a normal or a ray to a nearest edge point.
    Each projected interval bounds every convex combination of its vertices.
    """
    def support(normal):
        normal /= np.maximum(1e-15, np.linalg.norm(normal, axis=1, keepdims=True))
        return np.einsum("ijk,ik->ij", tri, normal).min(axis=1)

    normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    normal *= np.sign((tri[:, 0] * normal).sum(axis=1, keepdims=True))
    inner = support(normal).clip(min=0)
    for k in range(3):
        x = tri[:, k]
        d = tri[:, k - 1] - x
        u = -(x * d).sum(axis=1) / np.maximum(1e-30, (d * d).sum(axis=1))
        inner = np.maximum(inner, support(x + d * u.clip(0, 1)[:, None]))
    return inner


def _turn_bounds(points, axis, angle):
    """Coordinate extrema of Rodrigues rotations, including interior extrema."""
    constant = (points @ axis)[..., None] * axis
    c, s = points - constant, np.cross(axis, points)
    lo, hi = angle
    amp = np.hypot(c, s)
    if hi - lo >= 2 * np.pi:
        return constant - amp, constant + amp
    a, b = (c * np.cos(t) + s * np.sin(t) for t in (lo, hi))
    phase = np.arctan2(s, c)

    def has(theta):
        return np.mod(theta - lo + 1e-12, 2 * np.pi) <= hi - lo + 2e-12

    return (constant + np.where(has(phase + np.pi), -amp, np.minimum(a, b)),
            constant + np.where(has(phase), amp, np.maximum(a, b)))


def _vertex_boxes(tri, axes, units, limits):
    """Enclose vertices under the same ordered product as dof.transform.

    Rotate the center of each interval box and propagate its half-width
    using componentwise bounds on |R|. Intrinsic rotation factors act from
    right to left. Translation coordinates are in the world frame.
    """
    center = tri
    span = np.zeros_like(tri)
    for axis, unit, bound in reversed(list(zip(axes, units, limits, strict=True))):
        if unit == "rad" and np.any(bound):
            axis = _unit(axis)
            lo, hi = _turn_bounds(center, axis, bound)
            a, b = _turn_bounds(np.eye(3), axis, bound)
            center = (lo + hi) * 0.5
            span = (hi - lo) * 0.5 + span @ np.maximum(abs(a), abs(b))
    for axis, unit, bound in zip(axes, units, limits, strict=True):
        if unit == "mm":
            center = center + axis * bound.mean()
            span = span + abs(axis) * (bound[1] - bound[0]) * 0.5
    return center, span


def _intervals(tri, axes, units, limits, axial):
    # Radius and projections are all 1-Lipschitz. In a cylindrical or
    # planar pair the rotation axis is local Z, so use transverse radius.
    radial = tri.copy()
    if axial:
        radial[..., 2] = 0.0
    delta = sum(
        np.linalg.norm(axis[:2]) * np.max(abs(bound))
        for axis, unit, bound in zip(axes, units, limits, strict=True) if unit == "mm"
    )
    inner = _triangle_min(radial) - delta
    outer = np.linalg.norm(radial, axis=2).max(axis=1) + delta
    c, h = _vertex_boxes(tri, axes, units, limits)
    return (np.column_stack((inner, (c - h).min(axis=1))),
            np.column_stack((outer, (c + h).max(axis=1))))


def _pairs(a, b, eps, stats):
    """Cull against whole-mesh bounds, then compare surviving boxes in batches."""
    low, high = a
    floor, roof = b
    empty = np.empty(0, int)
    margin = np.maximum(low - roof.max(axis=0), floor.min(axis=0) - high).max(axis=1)
    keep = np.flatnonzero(margin <= eps)
    good = margin[margin > eps].min(initial=np.inf)
    if not len(keep):
        return good, empty, empty
    margin = np.maximum(floor - high[keep].max(axis=0), low[keep].min(axis=0) - roof).max(axis=1)
    other = np.flatnonzero(margin <= eps)
    good = min(good, margin[margin > eps].min(initial=np.inf))
    if not len(other):
        return good, empty, empty
    stats["broad_pairs"] = int(len(keep) * len(other))
    if stats["broad_pairs"] > 64 * stats["pair_budget"]:
        return None
    m, n = [], []
    blocks = max(1, 65536 // len(other))
    for i in range(0, len(keep), blocks):
        sl = keep[i:i+blocks]
        margins = np.maximum(low[sl, None] - roof[other], floor[other] - high[sl, None]).max(axis=2)
        good = min(good, margins[margins > eps].min(initial=np.inf))
        x, y = np.nonzero(margins <= eps)
        stats["retained_pairs"] += len(x)
        if stats["retained_pairs"] > min(stats["pair_budget"], 65536):
            return None
        if x.size:
            m.append(sl[x])
            n.append(other[y])
    return good, np.concatenate(m) if m else empty, np.concatenate(n) if n else empty


def _margins(c, h, t):
    """Seek a separating direction per triangle pair, valid over its entire box."""
    def margin(normal):
        normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-12)
        w = np.einsum("ilk,ik->il", c, normal)
        radius = np.einsum("ilk,ik->il", h, abs(normal))
        f = np.einsum("ilk,ik->il", t, normal)
        return np.maximum((w - radius).min(axis=1) - f.max(axis=1),
                          f.min(axis=1) - (w + radius).max(axis=1))

    def face(vertices):
        return np.cross(vertices[:, 1] - vertices[:, 0], vertices[:, 2] - vertices[:, 0])

    # The azimuthal direction bounds tangential motion past a key or slot.
    radial = t.mean(axis=1)
    radial[:, 2] = 0.
    tangent = np.cross(radial, np.array([0., 0., 1.]))
    return np.maximum.reduce((margin(face(t)), margin(tangent), margin(radial), margin(face(c))))


def adaptive_clearance(joint, moving, fixed, limits, budget):
    """Return a positive lower bound in mm, or zero to request the fallback."""
    w = _unit(np.asarray(joint["axes"][-1], float))
    hint = (np.eye(3)[np.argmin(abs(w))] if joint["type"] == "cylindrical"
            else np.asarray(joint["axes"][0]))
    v = _unit(np.cross(w, hint))
    basis = np.column_stack((_unit(np.cross(v, w)), v, w))
    axes = np.asarray(joint["axes"]) @ basis
    units = joint["coordinate_units"]
    axial = joint["type"] in {"cylindrical", "planar"}

    def points(body):
        mesh = body.to_mesh64()
        return (mesh.vert_properties[mesh.tri_verts, :3] - joint["origin_mm"]) @ basis

    a, b = points(moving), points(fixed)
    stats = dict(pair_budget=256 * budget, initial_pairs=len(a) * len(b),
                 broad_pairs=0, retained_pairs=0,
                 tested_pairs=0, cell_splits=0)
    # Numerical guard only. Grow it for large coordinates and long translations.
    size = max(abs(a).max(), abs(b).max(), abs(limits).max(), np.max(np.abs(joint["origin_mm"])))
    eps = max(1e-6, 1024 * np.spacing(max(1.0, size)))
    aa = _intervals(a, axes, units, limits, axial)
    bb = _intervals(b, axes, units, np.zeros_like(limits), axial)
    if not all(np.isfinite(v).all() for v in (*aa, *bb)):
        return 0.0, dict(stats, reason="nonfinite_interval")
    pairs = _pairs(aa, bb, eps, stats)
    if pairs is None:
        return 0.0, dict(stats, reason="broad_pair_budget")
    gap, m, n = pairs
    queue = [(m, n, limits, 0)] if m.size else []
    while queue:
        x, y, box, level = queue.pop()
        if stats["tested_pairs"] + x.size > stats["pair_budget"]:
            return 0.0, dict(stats, reason="refinement_pair_budget")
        stats["tested_pairs"] += x.size
        u, inv = np.unique(x, return_inverse=True)
        center, span = _vertex_boxes(a[u], axes, units, box)
        gaps = _margins(center[inv], span[inv], b[y])
        if not np.isfinite(gaps).all():
            return 0.0, dict(stats, reason="nonfinite_projection")
        todo = gaps <= eps
        gap = min(gap, gaps[~todo].min(initial=np.inf))
        if not todo.any():
            continue
        # Spend further work only on ambiguous pairs, splitting the
        # coordinate with the largest local point-displacement influence.
        radius = np.linalg.norm(a[x[todo]], axis=2).max()
        scale = [radius if u == "rad" else 1. for u in units]
        i = int(np.argmax((box[:, 1] - box[:, 0]) * scale))
        mid = box[i].mean()
        if level >= 20 or not box[i, 0] < mid < box[i, 1]:
            return 0.0, dict(stats, reason="inconclusive_projection")
        left, right = box.copy(), box.copy()
        left[i, 1] = right[i, 0] = mid
        xi, yi = x[todo], y[todo]
        queue.extend([(xi, yi, left, level + 1), (xi, yi, right, level + 1)])
        stats["cell_splits"] += 1
    if not np.isfinite(gap) or gap <= eps:
        return 0.0, dict(stats, reason="inconclusive_interval")
    return float(gap - eps), stats
