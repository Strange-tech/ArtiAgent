"""One-axis endpoint contacts certified by a separating plane over an arc."""

import math

import manifold3d as md
import numpy as np
import trimesh

from .solids import path_check, unit


def _supports(mesh, vertices):
    # World axes and a bounded selection of outward face normals. Missing a
    # separating plane only makes the result inconclusive.
    yield from np.eye(3)
    yield from -np.eye(3)
    a, b, c = vertices[mesh.tri_verts].transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    lengths = np.linalg.norm(normals, axis=1)
    for i in np.argsort(-lengths)[:64]:
        if lengths[i] > 0:
            yield normals[i] / lengths[i]


def _arc(m, f, xyz, wall, axis, start, sign, angle):
    # Rodrigues' formula in the pivot frame. Use exact quadrantal coefficients
    # for intended quarter-turn endpoints instead of cos(pi/2) residue.
    quarter = round(start / (math.pi / 2))
    if abs(quarter) <= 8 and start == quarter * (math.pi / 2):
        c, s = [(1, 0), (0, 1), (-1, 0), (0, -1)][quarter % 4]
    else:
        c, s = math.cos(start), math.sin(start)
    tangent = np.cross(axis, xyz)
    radial = np.cross(tangent, axis)
    v = xyz + (c - 1) * radial + s * tangent
    dv = sign * (c * tangent - s * radial)
    r = c * radial + s * tangent
    scale = max(1.0, np.abs(v).max(), np.abs(wall).max())
    guard = 128 * np.finfo(float).eps * scale
    normals = list(_supports(f, wall)) + [-n for n in _supports(m, v)]
    for n in normals:
        d = v @ n - (wall @ n).max()
        # No tolerance allowance for penetration, even at the endpoint.
        if not np.isfinite(d).all() or d.min() < 0:
            continue
        a, b = r @ n, dv @ n
        # For u measured inward from the endpoint and t=tan(u/2),
        # (1+t²) gap = d + 2*b*t + (d-2*a)*t². Its Bernstein coefficients
        # on [0,h] are d, d+b*h and the value at h. Strict interior
        # separation is required, so a sliding planar contact cannot pass.
        for i in range(10):
            width = angle / 2**i
            h = math.tan(width / 2)
            if (d + h * b > guard).all() and (d + 2 * h * b + h * h * (d - 2 * a) > guard).all():
                return dict(width_rad=width, normal=n.tolist(), endpoint_gap_mm=float(d.min()))
    return None


def rotation_contact(moving, fixed, axis, pivot, lo, hi, distances):
    """Prove nonpenetrating endpoint arcs and a strictly separated interior."""
    info = dict(method="rotation_support_bernstein")
    try:
        axis, pivot = unit(axis), np.asarray(pivot, dtype=float)
        lo, hi = float(lo), float(hi)
        if pivot.shape != (3,) or not np.isfinite(pivot).all() or not 0 < hi - lo <= math.tau:
            raise ValueError("Invalid pivot or rotation interval")
        if any(v.status() != md.Error.NoError or v.is_empty() for v in (moving, fixed)):
            raise ValueError("Invalid solid")
        m, f = moving.to_mesh64(), fixed.to_mesh64()
        xyz, wall = (v.vert_properties[:, :3] - pivot for v in (m, f))
        if not np.isfinite(xyz).all() or not np.isfinite(wall).all():
            raise ValueError("Nonfinite vertices")
        width = min((hi - lo) / 4, math.pi / 4)
        left, right = lo, hi
        for q, sign, tag in [(lo, 1, "start"), (hi, -1, "end")]:
            pose = trimesh.transformations.rotation_matrix(q, axis, pivot)
            if distances.gap(moving, fixed, pose) > 1e-6:
                continue
            proof = _arc(m, f, xyz, wall, axis, q, sign, width)
            if not proof:
                raise ValueError("No separating endpoint plane")
            info[tag] = proof
            if sign == 1:
                left += proof["width_rad"]
            else:
                right -= proof["width_rad"]
        if (lo, hi) == (left, right):
            raise ValueError("No endpoint contact certificate")

        def move(t):
            return trimesh.transformations.rotation_matrix(left + (right - left) * t, axis, pivot)

        trace = {}
        speed = (right - left) * float(np.linalg.norm(xyz, axis=1).max())
        state, _ = path_check(
            moving,
            fixed,
            move,
            speed,
            distances=distances,
            extensions=((16, 4096), (18, 16384), (20, 65536)),
            trace=trace,
        )
        info.update(interior_rad=[left, right], interior_trace=trace)
        if state != "clear":
            raise ValueError("Interior sweep " + state)
        return dict(
            info,
            status="clear",
            contact_allowed=True,
            contact_at_start="start" in info,
            contact_at_end="end" in info,
        )
    except (ValueError, TypeError, ArithmeticError, RuntimeError) as exc:
        return dict(info, status="unknown", reason=str(exc))
