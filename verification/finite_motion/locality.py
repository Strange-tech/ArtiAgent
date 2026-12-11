"""Conditional obstruction to local repairs, for one rigid group against ground."""

from itertools import product
import math
import numpy as np
from scipy.spatial.transform import Rotation
from .coverage import joint_data
from .paths import transform, vec, edge
from .search import replay_path, group

SCOPE = (
    "Conditional on unchanged rigid grouping, target and landmarks, all additions "
    "(including hardware) inside the tested box, and every added point initially "
    "at least gap_mm from the opposite group. Removal cannot block a clear path. "
    "Other editable boxes or extra independent bodies are outside this claim."
)


def corners(box):
    b = np.asarray(box, float)
    if b.shape != (2, 3) or not np.isfinite(b).all() or np.any(b[1] <= b[0]):
        raise ValueError("Expected a finite nonempty box")
    return np.array(list(product(*b.T)))


def displacement(box, pivot, path):
    """Max of convex displacement over corners. Bound each curved edge by
    endpoint chord plus sup norm of its second derivative divided by 8."""
    pts = corners(box)
    pose = np.eye(4)
    start = pts.copy()
    worst = 0.0
    for step in path:
        omega = vec(step["rotvec_rad"])
        offset = (pts - vec(pivot)) @ pose[:3, :3].T
        accel = np.linalg.norm(np.cross(omega, np.cross(omega, offset)), axis=1)
        pose = transform(pose, vec(pivot), step)
        end = pts @ pose[:3, :3].T + pose[:3, 3]
        bound = (
            np.maximum(
                np.linalg.norm(end - pts, axis=1), np.linalg.norm(start - pts, axis=1)
            )
            + accel / 8
        )
        if not np.isfinite(bound).all():
            raise ValueError("Non-finite displacement enclosure")
        worst = max(worst, float(bound.max()))
        start = end
    return worst + 1e-7


def probes(box, p, z, gap, points):
    center = np.mean(box, axis=0)
    x = np.cross(z, np.eye(3)[np.argmin(abs(z))])
    x /= np.linalg.norm(x)
    # Rank perpendicular tilts by leverage before spending collision queries.
    trials = []
    for i in range(32):
        a = i * math.tau / 32
        axis = x * math.cos(a) + np.cross(z, x) * math.sin(a)
        rad = np.linalg.norm(np.cross(axis, corners(box) - center), axis=1).max()
        for fraction in (0.995, 0.95, 0.86, 0.72):
            angle = min(0.2, gap * fraction / rad)
            v = axis * angle
            R = Rotation.from_rotvec(v)
            step = edge(v, R.apply(p - center) - (p - center))
            score = float(
                np.abs((R.apply(points - center) - (points - center)) @ z).max()
            )
            trials.append((score, [step]))
    return sorted(trials, key=lambda t: -t[0])


def locality(
    meshes,
    plan,
    source,
    joint,
    landmarks_mm,
    tolerance_mm,
    box_mm,
    gap_mm,
    moving=None,
    allowed_rad=(-math.pi, math.pi),
    path=None,
):
    j, p, z = joint_data(source, joint)
    corners(box_mm)
    if not 0 < gap_mm < math.inf or not 0 < tolerance_mm < math.inf:
        raise ValueError("Need positive gap and tolerance")
    names = sorted(group(plan, source, j, moving))
    out = dict(
        stage="locality",
        joint=joint,
        status="unknown",
        scope=SCOPE,
        moving=names,
        box_mm=np.asarray(box_mm).tolist(),
        gap_mm=gap_mm,
        tolerance_mm=tolerance_mm,
        trials=0,
    )
    if path is not None and not 1 <= len(path) <= 512:
        raise ValueError("Invalid path length")
    trials = (
        [(None, path)]
        if path is not None
        else probes(box_mm, p, z, gap_mm, np.asarray(landmarks_mm, float))
    )
    for _, steps in trials:
        d = displacement(box_mm, p, steps)
        if d >= gap_mm and path is None:
            continue
        row = replay_path(
            meshes,
            plan,
            source,
            joint,
            steps,
            landmarks_mm,
            tolerance_mm,
            names,
            allowed_rad,
        )
        out["trials"] += 1
        if path is not None:
            out.update(displacement_upper_mm=d, replay_status=row["status"])
        if row["status"] != "clear" or not row.get("endpoint_exceeds"):
            continue
        out.update(
            path=steps, lower_mm=row["error"]["lower_mm"], displacement_upper_mm=d
        )
        if d < gap_mm:
            # A point closer than this to the box cannot move by the gap either.
            speed = sum(np.linalg.norm(vec(s["rotvec_rad"])) for s in steps)
            return dict(
                out,
                status="conditionally_infeasible",
                necessary_reach_beyond_box_mm=float((gap_mm - d) / speed)
                if speed
                else None,
            )
    return out
