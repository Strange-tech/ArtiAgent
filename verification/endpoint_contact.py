"""Continuous rigid translation with first or last pose contact.

The interior of the sweep must have disjoint boundaries. With this condition
and disjoint solids at one interior pose, positive-volume overlap is impossible
anywhere, including either endpoint, by continuity. Persistent surface contact
or unresolved intersections are intentionally left to other methods.
"""

from fractions import Fraction

import manifold3d as md
import numpy as np


def _sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _axes(a, b):
    yield from ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    e, f = [[_sub(t[i], t[i - 1]) for i in range(3)] for t in (a, b)]
    na, nb = _cross(e[0], e[1]), _cross(f[0], f[1])
    yield na
    yield nb
    for u in e:
        for v in f:
            yield _cross(u, v)
    # In-plane edge normals are also needed for coplanar triangles.
    if not any(_cross(na, nb)):
        for u in e + f:
            yield _cross(na, u)


def _window(moving, fixed, start, end):
    # All supplied floats are dyadics. Express these eight points in one
    # integer lattice so coincident boundaries and tiny gaps stay distinct.
    ratios = [float(x).as_integer_ratio() for v in (*moving, *fixed, start, end) for x in v]
    scale = max(d for _, d in ratios)
    coords = (n * (scale // d) for n, d in ratios)
    a, b, c, d, e, f, p, q = zip(coords, coords, coords)
    moving, fixed = (a, b, c), (d, e, f)
    velocity = _sub(q, p)
    enter, leave = 0, 1
    for axis in _axes(moving, fixed):
        if not any(axis):
            continue
        left = [_dot(axis, x) for x in moving]
        right = [_dot(axis, x) for x in fixed]
        offset = _dot(axis, p)
        lo = min(right) - max(left) - offset
        hi = max(right) - min(left) - offset
        speed = _dot(axis, velocity)
        if speed:
            t0, t1 = sorted((Fraction(lo, speed), Fraction(hi, speed)))
            enter, leave = max(enter, t0), min(leave, t1)
            if enter > leave:
                return None
        elif lo > 0 or hi < 0:
            return None
    return enter, leave


def _triangles(body):
    mesh = body.to_mesh64()
    points = mesh.vert_properties[:, :3]
    if not np.isfinite(points).all():
        raise ValueError("nonfinite vertices")
    return points[mesh.tri_verts]


def _candidates(moving, fixed, start, end):
    # Round the swept AABBs outwards. Include boundary equality in the
    # broad phase. Clip both sets against the opposite object's extent first.
    lo = np.nextafter(moving.min(1) + np.minimum(start, end), -np.inf)
    hi = np.nextafter(moving.max(1) + np.maximum(start, end), np.inf)
    low, high = fixed.min(1), fixed.max(1)
    sel = np.flatnonzero(np.all((hi >= low.min(0)) & (lo <= high.max(0)), axis=1))
    other = np.flatnonzero(np.all((high >= lo.min(0)) & (low <= hi.max(0)), axis=1))
    if len(sel) * len(other) > 50_000_000:
        raise OverflowError("broad phase budget")
    low, high = low[other], high[other]
    for i in sel:
        active = np.all((high >= lo[i]) & (low <= hi[i]), axis=1)
        for j in other[active]:
            yield moving[i], fixed[j]


def translation_contact(moving, fixed, delta_start, delta_end):
    """Certify isolated endpoint contact for one translating pair in world mm."""
    info = dict(method="continuous_translation_sat", triangle_pairs=0)
    try:
        start, end = (np.asarray(v, dtype=float) for v in (delta_start, delta_end))
        if any(v.shape != (3,) or not np.isfinite(v).all() for v in (start, end)):
            raise ValueError("invalid translation")
        if any(
            not isinstance(b, md.Manifold) or b.status() != md.Error.NoError or b.is_empty()
            for b in (moving, fixed)
        ):
            raise ValueError("invalid solid")
        # One reference pose rules out containment without boundary crossings.
        hit = moving.translate(start * 0.5 + end * 0.5) ^ fixed
        if hit.status() != md.Error.NoError or not np.isfinite(hit.volume()):
            raise ValueError("invalid midpoint intersection")
        if hit.volume() > 1e-7:
            return dict(info, status="blocked", fraction=0.5, overlap_mm3=hit.volume())
        if not hit.is_empty():
            raise ValueError("midpoint contact")
        first = last = False
        for a, b in _candidates(_triangles(moving), _triangles(fixed), start, end):
            info["triangle_pairs"] += 1
            if info["triangle_pairs"] > 25000:
                raise OverflowError("triangle pair budget")
            interval = _window(a, b, start, end)
            if interval is None:
                continue
            lo, hi = interval
            if hi == 0:
                first = True
            elif lo == 1:
                last = True
            else:
                return dict(
                    info,
                    status="unknown",
                    reason="interior contact",
                    contact_interval=[float(lo), float(hi)],
                )
        return dict(
            info, status="clear", contact_allowed=True, contact_at_start=first, contact_at_end=last
        )
    except (ValueError, TypeError, ArithmeticError, RuntimeError) as exc:
        return dict(info, status="unknown", reason=str(exc))
