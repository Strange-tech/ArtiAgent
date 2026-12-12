"""Numerical outer enclosures. Only exclude cells with a strict collision witness."""

import itertools
import math
from collections import deque

import numpy as np
import trimesh
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from ..solids import solid, unit
from .paths import rest_issues, vec
from .pose_error import interval, points, pose_error

PAD = 1e-7


def inscribed(mesh, center, radius):
    """Validate an embedded open ball by winding and nearest boundary distance."""
    p = vec(center)
    if not mesh.is_volume or not 0 < radius < math.inf:
        raise ValueError("Expected a closed volume and positive material radius")
    tri = mesh.triangles
    near = trimesh.triangles.closest_point(tri, np.broadcast_to(p, (len(tri), 3)))
    distance = float(np.linalg.norm(near - p, axis=1).min())
    if distance <= radius + PAD:
        raise ValueError("Material ball crosses or touches a boundary")
    a, b, c = (tri - p).transpose(1, 0, 2)
    x, y, z = [np.linalg.norm(v, axis=1) for v in (a, b, c)]
    dot = lambda u, v: np.einsum("ij,ij->i", u, v)
    winding = np.arctan2(
        dot(a, np.cross(b, c)),
        x * y * z + dot(a, b) * z + dot(b, c) * x + dot(c, a) * y,
    ).sum() / (2 * math.pi)
    if not abs(winding - 1) < 1e-5:
        raise ValueError("Ball center is not inside material")
    return distance


class Surface:
    """Any point on a fixed triangle suffices to establish penetration of a moving ball."""

    def __init__(self, meshes):
        self.tri = np.vstack([m.triangles for m in meshes])
        self.centers = self.tri.mean(axis=1)
        self.tree = cKDTree(self.centers)
        self.long = np.linalg.norm(self.tri - self.centers[:, None, :], axis=2).max(
            axis=1
        )

    def blocks(self, p, r):
        if r <= PAD:
            return False
        ids = np.asarray(self.tree.query_ball_point(p, r + self.long.max()), int)
        ids = ids[np.linalg.norm(self.centers[ids] - p, axis=1) < r + self.long[ids]]
        if not len(ids):
            return False
        near = trimesh.triangles.closest_point(
            self.tri[ids], np.broadcast_to(p, (len(ids), 3))
        )
        return bool(np.any(np.linalg.norm(near - p, axis=1) < r - PAD))


def connected(shape, origin, visit, budget, periodic=()):
    """Closed grid cells. At a corner all incident cells contain that pose.
    Thus a feasible corner cannot be cut off by a strictly excluded face neighbor.
    """
    queue = deque([origin])
    seen = {origin}
    kept = removed = 0
    upper = 0.0
    while queue:
        if kept + removed >= budget:
            return dict(
                reason="cell_budget", kept=kept, excluded=removed, upper_mm=None
            )
        index = queue.popleft()
        value = visit(np.asarray(index))
        if value is None:
            removed += 1
            if index == origin:
                return dict(
                    reason="inconsistent_rest",
                    kept=kept,
                    excluded=removed,
                    upper_mm=None,
                )
            continue
        kept += 1
        upper = max(upper, value)
        for i, n in enumerate(shape):
            for delta in (-1, 1):
                nxt = list(index)
                nxt[i] += delta
                if i in periodic:
                    nxt[i] %= n
                elif not 0 <= nxt[i] < n:
                    return dict(
                        reason="open_domain",
                        exit_cell=list(index),
                        kept=kept,
                        excluded=removed,
                        upper_mm=None,
                    )
                key = tuple(nxt)
                if key not in seen:
                    seen.add(key)
                    queue.append(key)
    return dict(
        reason="enclosed", kept=kept, excluded=removed, upper_mm=float(upper) + PAD
    )


def grid_args(extent_mm, cells, budget):
    if (
        not 0 < extent_mm < math.inf
        or type(cells) != int
        or not 3 <= cells <= 257
        or cells % 2 != 1
        or type(budget) != int
        or not 1 <= budget <= 500000
    ):
        raise ValueError(
            "Need positive half extent, odd cell count 3..257 and finite cell budget"
        )
    return extent_mm / cells


def cage(
    mesh,
    obstacles,
    center_mm,
    radius_mm,
    extent_mm=2.0,
    cells=17,
    budget=20000,
    refine=1,
):
    """Project the full reachable component onto a material ball center in R3."""
    center = vec(center_mm)
    distance = inscribed(mesh, center, radius_mm)
    surface = Surface(obstacles)
    grid_args(extent_mm, cells, budget)
    if type(refine) != int or not 0 <= refine <= 3:
        raise ValueError("Expected 0..3 refinement levels")
    history = []
    best = None
    for level in range(refine + 1):
        n = (cells - 1) * 2**level + 1
        h = extent_mm / n
        rad = math.sqrt(3) * h

        def visit(index):
            offset = (index - n // 2) * (2 * h)
            if surface.blocks(center + offset, radius_mm - rad):
                return None
            return np.linalg.norm(offset) + rad

        row = connected((n,) * 3, (n // 2,) * 3, visit, budget)
        history.append(dict(row, cells=n, half_cell_mm=h))
        budget -= row["kept"] + row["excluded"]
        if row["upper_mm"] is not None:
            best = min(best or math.inf, row["upper_mm"])
        if not budget:
            break
    return dict(
        center_mm=center.tolist(),
        embedded_radius_mm=radius_mm,
        surface_distance_mm=distance,
        upper_mm=best,
        levels=history,
        reason="enclosed" if best is not None else history[-1]["reason"],
    )


def capture(meshes, part, max_drift_mm, **ball):
    if not 0 < max_drift_mm < math.inf:
        raise ValueError("Need positive capture tolerance")
    result = cage(meshes[part], [m for n, m in meshes.items() if n != part], **ball)
    upper = result["upper_mm"]
    return dict(
        result,
        status="pass" if upper is not None and upper <= max_drift_mm else "unknown",
        max_drift_mm=max_drift_mm,
        scope="Specified material point remains captured with other bodies fixed",
    )


def guides(
    meshes,
    moving,
    origin_mm,
    axis,
    landmarks_mm,
    allowed_rad,
    balls,
    inverse=False,
    **grid,
):
    """Two continuously captured on-axis material centers bound swing and drift.
    Relative inverse motion preserves swing magnitude and displacement at axis points.
    """
    if len(balls) != 2:
        raise ValueError("Specify two material balls on the target axis")
    p, z, pts = vec(origin_mm), unit(axis), points(landmarks_mm)
    names = (set(meshes) - set(moving)) if inverse else set(moving)
    fixed = [m for n, m in meshes.items() if n not in names]
    rows = []
    centers = []
    for ball in balls:
        if ball["part"] not in names:
            raise ValueError("Both guide centers must belong to the same rigid group")
        center = p + float(ball["height_mm"]) * z
        centers.append(center)
        rows.append(
            cage(meshes[ball["part"]], fixed, center, ball["radius_mm"], **grid)
        )
    span = np.linalg.norm(centers[1] - centers[0])
    if not span > PAD:
        raise ValueError("Distinct guide stations required")
    out = dict(
        method="two_enclosed_guides", guides=rows, inverse=inverse, upper_mm=None
    )
    if any(r["upper_mm"] is None for r in rows):
        return dict(out, reason="guide_escape_not_excluded")
    d = np.asarray([r["upper_mm"] for r in rows])
    tilt = 2 * math.asin(min(1.0, d.sum() / span))
    a, b = interval(allowed_rad)
    # An arbitrary twist lies at most half the omitted arc from an allowed angle.
    angular = min(math.pi, tilt + max(0.0, math.tau - (b - a)) / 2)
    errors = np.array(
        [
            drift + 2 * math.sin(angular / 2) * np.linalg.norm(pts - c, axis=1)
            for drift, c in zip(d, centers)
        ]
    )
    return dict(
        out,
        reason="enclosed",
        span_mm=float(span),
        tilt_upper_rad=tilt,
        upper_mm=float(errors.min(axis=0).max()) + PAD,
    )


def chart(
    meshes,
    moving,
    origin_mm,
    axis,
    landmarks_mm,
    allowed_rad,
    balls,
    extent_mm=1.0,
    cells=7,
    swing_rad=0.2,
    twist_cells=12,
    budget=30000,
    refine=0,
):
    """Outer flood in translation, two swing coordinates and periodic twist."""
    grid_args(extent_mm, cells, budget)
    if (
        not 0 < swing_rad < math.pi / math.sqrt(2)
        or type(twist_cells) != int
        or not 4 <= twist_cells <= 720
        or type(refine) != int
        or not 0 <= refine <= 3
    ):
        raise ValueError("Invalid swing chart, twist resolution or refinement")
    p, z, pts = vec(origin_mm), unit(axis), points(landmarks_mm)
    x = unit(np.cross(z, np.eye(3)[np.argmin(abs(z))]))
    y = np.cross(z, x)
    obstacles = Surface([m for n, m in meshes.items() if n not in moving])
    probes = []
    for b in balls:
        if b["part"] not in moving:
            raise ValueError("Probe ball must belong to moving material")
        q, r = vec(b["center_mm"]), float(b["radius_mm"])
        inscribed(meshes[b["part"]], q, r)
        probes.append((q - p, r))
    if not probes:
        raise ValueError("Supply at least one moving material ball")
    radius = float(np.linalg.norm(pts - p, axis=1).max())
    a, b = interval(allowed_rad)
    levels = []
    best = None
    for level in range(refine + 1):
        n = (cells - 1) * 2**level + 1
        k = twist_cells * 2**level
        h = extent_mm / n
        s = swing_rad / n
        delta = math.sqrt(3) * h
        # Exponential map on rotations is nonexpansive in angular distance.
        swing_err = math.sqrt(2) * s

        def visit(idx):
            shift = (idx[:3] - n // 2) * 2 * h
            u, v = (idx[3:5] - n // 2) * 2 * s
            twist = math.tau * idx[5] / k
            R = (
                Rotation.from_rotvec(x * u + y * v) * Rotation.from_rotvec(z * twist)
            ).as_matrix()
            for q, r in probes:
                uncertainty = (
                    delta
                    + np.linalg.norm(q) * swing_err
                    + np.linalg.norm(np.cross(z, q)) * math.pi / k
                )
                if obstacles.blocks(p + R @ q + shift, r - uncertainty):
                    return None
            if b - a >= math.tau:
                # Match twist at every pose, leaving only swing and translation.
                return float(
                    np.linalg.norm(shift)
                    + delta
                    + radius * (math.hypot(u, v) + swing_err)
                )
            pose = np.eye(4)
            pose[:3, :3] = R
            pose[:3, 3] = p + shift - R @ p
            return (
                pose_error(pts, p, z, pose, [a, b])["upper_mm"]
                + delta
                + radius * (swing_err + math.pi / k)
            )

        row = connected(
            (n,) * 5 + (k,), (n // 2,) * 5 + (0,), visit, budget, periodic=(5,)
        )
        levels.append(dict(row, cells=n, twist_cells=k))
        budget -= row["kept"] + row["excluded"]
        if row["upper_mm"] is not None:
            best = min(best or math.inf, row["upper_mm"])
        if not budget:
            break
    return dict(
        method="swing_twist_cells",
        levels=levels,
        upper_mm=best,
        reason="enclosed" if best is not None else levels[-1]["reason"],
    )


def bound(
    meshes,
    plan,
    source,
    joint,
    landmarks_mm,
    tolerance_mm=None,
    method="auto",
    balls=None,
    moving=None,
    allowed_rad=(-math.pi, math.pi),
    **grid,
):
    from .coverage import joint_data
    from .search import group

    j, p, z = joint_data(source, joint)
    names = group(plan, source, j, moving)
    if (tolerance_mm is not None and not 0 < tolerance_mm < math.inf) or method not in (
        "guides",
        "chart",
        "annular",
        "sleeve",
        "auto",
    ):
        raise ValueError("Invalid bound specification")
    out = dict(
        stage="bound",
        joint=joint,
        status="unknown",
        moving=sorted(names),
        global_upper_mm=None,
        scope="Numerical conservative enclosure for this rigid group and nominal meshes only. Floating point, no directed rounding. Other bodies fixed.",
    )
    issues = rest_issues({n: solid(m) for n, m in meshes.items()})
    if issues:
        return dict(out, reason="invalid_rest", rest_issues=issues)
    if method in ("annular", "sleeve", "auto"):
        from .sleeve import sleeve
        from .annular import annular

        if balls is not None:
            raise ValueError("Automatic discovery takes no manual probes")
        args = (meshes, names, p, z, landmarks_mm, allowed_rad)
        if method == "sleeve":
            proof = sleeve(*args, **grid)
        elif method == "annular":
            proof = annular(*args, **grid)
        else:
            first = sleeve(*args)
            second = annular(*args, **grid)
            proof, other = sorted(
                (first, second),
                key=lambda x: x["upper_mm"] if x["upper_mm"] is not None else math.inf,
            )
            proof = dict(proof, other_attempt=other)
    else:
        if not balls:
            raise ValueError("Specify material probes")
        proof = (guides if method == "guides" else chart)(
            meshes, names, p, z, landmarks_mm, allowed_rad, balls, **grid
        )
    upper = proof["upper_mm"]
    status = "unknown"
    if upper is not None:
        if tolerance_mm is None:
            status = "measured"
        elif upper <= tolerance_mm:
            status = "pass"
    return dict(
        out,
        proof=proof,
        fixed=sorted(set(meshes) - set(names)),
        tolerance_mm=tolerance_mm,
        landmarks_mm=points(landmarks_mm).tolist(),
        allowed_rad=list(interval(allowed_rad)),
        global_upper_mm=upper,
        status=status,
    )


def discover(meshes, moving, origin_mm, axis, stations=19):
    """Suggest on-axis embedded material probes. Never infer a guide from a box alone."""
    p, z = vec(origin_mm), unit(axis)
    options = []
    for inverse, names in [(False, set(moving)), (True, set(meshes) - set(moving))]:
        probes = []
        for name in sorted(names):
            m = meshes[name]
            heights = (m.vertices - p) @ z
            for h in np.linspace(heights.min(), heights.max(), stations + 2)[1:-1]:
                center = p + h * z
                if np.any(center < m.bounds[0]) or np.any(center > m.bounds[1]):
                    continue
                try:
                    d = inscribed(m, center, 1e-5)
                except ValueError:
                    continue
                probes.append(dict(part=name, height_mm=float(h), radius_mm=0.97 * d))
        for a, b in itertools.combinations(probes, 2):
            span = abs(a["height_mm"] - b["height_mm"])
            if span > PAD:
                options.append(
                    (span * min(a["radius_mm"], b["radius_mm"]), inverse, [a, b])
                )
    if not options:
        return None
    _, inverse, balls = max(options, key=lambda row: row[0])
    return dict(method="guides", inverse=inverse, balls=balls)
