"""Single-pose numerical minimax distance to a common ideal hinge angle."""

import itertools
import math

import numpy as np
from scipy.spatial.transform import Rotation

from ..solids import unit

FULL = (-math.pi, math.pi)
TAU = 2 * math.pi


def interval(raw):
    a, b = map(float, raw)
    if not np.isfinite([a, b]).all() or a > b:
        raise ValueError("Supply increasing unwrapped angles in radians")
    return a, b


def contains_travel(required, allowed):
    a, b = interval(required)
    c, d = interval(allowed)
    return d - c >= TAU or b + math.ceil((c - a) / TAU) * TAU <= d


def points(raw):
    v = np.asarray(raw, dtype=float)
    if (
        v.ndim != 2
        or v.shape[1] != 3
        or not np.isfinite(v).all()
        or len(v) < 3
        or np.linalg.matrix_rank(v - v[0]) < 2
    ):
        raise ValueError("Need at least three finite non-collinear landmarks")
    return v


def landmarks(vertices, boxes=()):
    """Deterministic support points in 26 directions, fixed before candidate edits."""
    v = np.unique(np.asarray(vertices), axis=0)
    for lo, hi in boxes:
        v = v[~np.all((v >= lo) & (v <= hi), axis=1)]
    points(v)
    directions = [d for d in itertools.product((-1, 0, 1), repeat=3) if any(d)]
    ids = np.unique(np.argmax(v @ np.asarray(directions).T, axis=0))
    return points(v[ids]).tolist()


def feasible(phase, floor2, scale, radius, allowed):
    # Each constraint excludes an open gap between successive periodic arcs.
    # Jump across one violated gap at a time. No skipped angle could satisfy it.
    margin = radius * radius - floor2
    if np.any(margin < 0):
        return None
    mask = margin < scale
    a, b = allowed
    if not mask.any():
        return a
    half = 2 * np.arcsin(np.sqrt(margin[mask] / scale[mask]))
    center = phase[mask]
    # Only the first full period matters. Build closed allowed intervals explicitly.
    stop = min(b, a + TAU)
    left = center - half
    right = center + half
    shift = TAU * np.ceil((a - right) / TAU)
    left, right = left + shift, right + shift
    t = a
    while t <= stop:
        ahead = t < left
        expired = t > right
        if not (ahead | expired).any():
            return float(t)
        if expired.any():
            old_right = right[expired]
            left[expired] += TAU
            right[expired] += TAU
            if np.any(right[expired] <= old_right):
                raise ValueError("Insufficient angular precision")
        # An advanced arc can already contain t. Recheck it before jumping.
        t = float(max(t, left.max()))
    return None


def pose_error(
    landmarks_mm, origin_mm, axis, pose, allowed_rad=FULL, precision_mm=1e-6
):
    """pose maps rest world coordinates to world. Bounds are numerical, not outward rounded."""
    v, p, z = points(landmarks_mm), np.asarray(origin_mm, float), unit(axis)
    t = np.asarray(pose, float)
    if p.shape != (3,) or not np.isfinite(p).all() or not 0 < precision_mm < math.inf:
        raise ValueError("Invalid origin or precision")
    if (
        t.shape != (4, 4)
        or not np.isfinite(t).all()
        or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-9, rtol=0)
        or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-8, rtol=0)
        or np.linalg.det(t[:3, :3]) < 0
    ):
        raise ValueError("Expected a rigid transform")
    allowed = interval(allowed_rad)
    x, y = v - p, v @ t[:3, :3].T + t[:3, 3] - p
    h, k = x @ z, y @ z
    u, w = x - h[:, None] * z, y - k[:, None] * z
    r, s = np.linalg.norm(u, axis=1), np.linalg.norm(w, axis=1)
    floor2, scale = (h - k) ** 2 + (r - s) ** 2, 4 * r * s
    phase = np.arctan2(np.cross(u, w) @ z, (u * w).sum(axis=1))

    def residual(angle):
        return np.linalg.norm(Rotation.from_rotvec(angle * z).apply(x) - y, axis=1)

    theta = allowed[0]
    lo, hi = 0.0, float(residual(theta).max())
    for _ in range(80):
        if hi - lo <= precision_mm:
            break
        mid = (lo + hi) / 2
        angle = feasible(phase, floor2, scale, mid, allowed)
        if angle is None:
            lo = mid
        else:
            hi, theta = mid, angle
    errors = residual(theta)
    i = int(errors.argmax())
    hi = float(errors[i])
    if hi + precision_mm < lo or hi - lo > 2 * precision_mm:
        raise ValueError("Inconsistent numerical pose interval")
    return dict(
        lower_mm=min(lo, hi),
        upper_mm=hi,
        shared_angle_rad=theta,
        landmark_index=i,
        rest_mm=v[i].tolist(),
        actual_mm=(y[i] + p).tolist(),
        ideal_mm=(Rotation.from_rotvec(theta * z).apply(x[i]) + p).tolist(),
    )
