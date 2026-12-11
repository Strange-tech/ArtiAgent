"""Instantaneous motion under supplied contact normals."""

import math

import numpy as np
from scipy.linalg import null_space
from scipy.optimize import linprog

from verification.explore import vec
from verification.solids import unit


def mobility(
    contacts, axis, pivot_mm=(0, 0, 0), radius_mm=1.0, one_way=False, tolerance=1e-8
):
    """One free rigid body relative to ground, supplied active inward normals."""
    if not (0 < tolerance < 1e-3 and 0 < radius_mm < math.inf):
        raise ValueError("Invalid tolerance or scale")
    pivot = vec(pivot_mm)
    target = np.r_[np.zeros(3), unit(vec(axis))]
    rows = []
    for c in contacts:
        n = unit(vec(c["normal"]))
        rows.append(np.r_[n, np.cross((vec(c["point_mm"]) - pivot) / radius_mm, n)])
    B = np.array(rows).reshape(-1, 6)
    rates = B @ target
    sliding = abs(rates) <= tolerance
    separating = rates > tolerance
    blocking = rates < -tolerance
    E = null_space(target[None, :])
    A = B[sliding] @ E
    rank = int(np.linalg.matrix_rank(A, tol=tolerance)) if len(A) else 0
    result = dict(
        scope="Numerical instantaneous cone of supplied active contacts only",
        rank=rank,
        sliding=np.flatnonzero(sliding).tolist(),
        separating=np.flatnonzero(separating).tolist(),
        blocking=np.flatnonzero(blocking).tolist(),
    )
    if blocking.any() or separating.any() != bool(one_way):
        return dict(
            result,
            status="fail",
            reason="Target direction or reverse condition violated",
        )
    # Box-normalized coordinate extrema detect lineality as well as pointed rays.
    for c in np.vstack((np.eye(5), -np.eye(5))):
        lp = linprog(c, A_ub=-A, b_ub=np.zeros(len(A)), bounds=(-1, 1), method="highs")
        if not lp.success:
            return dict(result, status="unknown", reason=lp.message)
        if -lp.fun > tolerance:
            v = E @ lp.x
            if separating.any():
                v += target * max(
                    0.0, float(np.max(-(B[separating] @ v) / rates[separating]))
                )
            if np.any(B @ v < -tolerance):
                return dict(
                    result, status="unknown", reason="Numerically inconsistent witness"
                )
            return dict(
                result,
                status="fail",
                extra_velocity_mm_s=(radius_mm * v[:3]).tolist(),
                extra_omega_rad_s=v[3:].tolist(),
            )
    return dict(result, status="pass" if rank == 5 else "unknown")
