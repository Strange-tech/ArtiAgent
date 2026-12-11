"""Sweep a straight path in translation and rotation-vector coordinates.

All bodies must already be expressed in the frame whose origin is the rotation
pivot. The row gives local translation in mm and a rotation vector in degrees.
Both scale linearly with the normalized path parameter. This is a per-path
rigid screen. Unknown results include tangencies and query budget exhaustion.
"""

from itertools import product

import manifold3d as md
import numpy as np
from trimesh.transformations import rotation_matrix

from .solids import path_check


def checked(body):
    if body.status() != md.Error.NoError or not np.isfinite(body.volume()):
        raise ValueError("Solid operation failed")
    return body


def sweep(bodies, pairs, distances, row, *, budget):
    """A point at radius r from the rotation axis travels at most |t|+|w|r."""
    # Replays can receive a previous path result. Never retain stale witnesses.
    row = {
        k: v
        for k, v in row.items()
        if k not in ("state", "witness", "unresolved_pairs", "reason")
    }
    t = np.asarray(row["translation_mm"], dtype=float)
    w = np.radians(np.asarray(row["rotation_deg"], dtype=float))
    if any(v.shape != (3,) or not np.isfinite(v).all() for v in (t, w)):
        raise ValueError("Expected finite translation and rotation vectors of length 3")
    pairs = tuple(pairs)
    if not pairs:
        return dict(row, state="unknown", reason="No moving and fixed body pair")

    angle = np.linalg.norm(w)
    axis = w / angle if angle else np.zeros(3)

    def pose(s):
        m = rotation_matrix(s * angle, axis) if angle else np.eye(4)
        m[:3, 3] = s * t
        return m

    unknown = []
    for a, b in pairs:
        moving, fixed = bodies[a], bodies[b]
        bounds = np.reshape(moving.bounding_box(), (2, 3))
        corners = np.asarray(list(product(*bounds.T)))
        radius = np.linalg.norm(np.cross(corners, axis), axis=1).max()
        speed = float(np.linalg.norm(t) + angle * radius)
        # A pure turn preserves local z. Separate axial intervals certify
        # the whole pair path even when the requested revolution is long.
        if not t.any() and not w[:2].any():
            amin, amax = bounds[:, 2]
            bmin, bmax = fixed.bounding_box()[2::3]
            if max(amin - bmax, bmin - amax) > 1e-6:
                continue
        state, s = path_check(
            moving, fixed, pose, speed, distances=distances, budget=budget
        )
        if state == "blocked":
            cut = checked(checked(moving.transform(pose(s)[:3])) ^ fixed)
            return dict(
                row,
                state=state,
                witness={
                    "parts": [a, b],
                    "fraction": float(s),
                    "overlap_mm3": float(cut.volume()),
                    "local_bounds_mm": np.reshape(cut.bounding_box(), (2, 3)).tolist(),
                },
            )
        if state == "unknown":
            unknown.append([a, b])
    if unknown:
        return dict(row, state="unknown", unresolved_pairs=unknown)
    return dict(row, state="clear")
