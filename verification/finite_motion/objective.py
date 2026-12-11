"""Distance to one shared target pose. Lengths in mm and angles in radians."""
import numpy as np
from scipy.spatial.transform import Rotation
from .pose_error import FULL, interval, points, pose_error
from ..solids import unit


def ideal(c, q):
    z = unit(c["axis"])
    t = np.eye(4)
    if c["type"] == "prismatic":
        t[:3, 3] = z * q
    else:
        r = Rotation.from_rotvec(z * q).as_matrix()
        t[:3, :3] = r
        t[:3, 3] = (np.eye(3) - r) @ c["origin_mm"]
    return t


def slider_error(landmarks_mm, axis, pose, allowed=None, precision_mm=1e-6):
    """Intersect all admissible displacement intervals at each trial radius."""
    v, z, t = points(landmarks_mm), unit(axis), np.asarray(pose, float)
    r = t[:3, :3]
    if (t.shape != (4, 4) or not np.isfinite(t).all()
            or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-10, rtol=0)
            or not np.allclose(r.T @ r, np.eye(3), atol=1e-8, rtol=0)
            or np.linalg.det(r) < 0 or not 0 < precision_mm < np.inf):
        raise ValueError("Expected a rigid transform and positive precision")
    a, b = interval(allowed) if allowed is not None else (-np.inf, np.inf)
    actual = v @ r.T + t[:3, 3]
    delta = actual - v
    along = delta @ z
    side2 = ((delta - along[:, None] * z) ** 2).sum(axis=1)
    q = float(np.clip(along.mean(), a, b))
    lo = 0.
    hi = float(np.linalg.norm(delta - q * z, axis=1).max())
    for _ in range(80):
        if hi - lo <= precision_mm:
            break
        mid = (hi + lo) / 2
        margin = mid * mid - side2
        if margin.min() >= 0:
            h = np.sqrt(margin)
            left = max(a, (along - h).max())
            right = min(b, (along + h).min())
            if left <= right:
                q, hi = float((left + right) / 2), mid
                continue
        lo = mid
    target = v + q * z
    distances = np.linalg.norm(actual - target, axis=1)
    i = int(distances.argmax())
    upper = float(distances[i])
    return dict(lower_mm=min(lo, upper), upper_mm=upper, shared_slide_mm=q,
                shared_parameter=q, landmark_index=i, rest_mm=v[i].tolist(),
                actual_mm=actual[i].tolist(), ideal_mm=target[i].tolist())


def metric(c, T):
    if c["type"] == "prismatic":
        return slider_error(c["landmarks_mm"], c["axis"], T, c.get("allowed"))
    if c["type"] not in ("revolute", "continuous"):
        raise ValueError("Unsupported joint type")
    r = pose_error(c["landmarks_mm"], c["origin_mm"], c["axis"], T,
                   c.get("allowed") or FULL)
    return dict(r, shared_parameter=r["shared_angle_rad"])
