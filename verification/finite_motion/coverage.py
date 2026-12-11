"""Continuous coverage by a reachable monotone chain of translated hinge poses."""

import math
from collections import deque

import numpy as np

from ..solids import SurfaceDistances, overlap, unit
from .paths import Exhausted, Scene, edge, slide, transform, vec
from .pose_error import interval
from .search import group

ZERO = np.zeros(3)


def joint_data(source, joint):
    j = next((v for v in source["joints"] if v["name"] == joint), None)
    if not j or j["type"] not in ("revolute", "continuous"):
        raise ValueError("Expected a rotation joint")
    return j, vec(j["origin_mm"]), unit(j["axis"])


class PairPaths:
    """Midpoint separation certificate with per-body angular speed and explicit cost."""

    def __init__(self, meshes, moving, p, budget):
        self.scene = Scene(meshes, moving, p, budget)
        self.meshes = meshes
        self.dist = SurfaceDistances()
        self.calls = 0
        self.budget = budget
        self.last = None

    def check(self, start, step, margin=0.0):
        s = self.scene
        if s.issues:
            return dict(status="unknown", reason="invalid_rest")
        box = slide(s, start, step, independent=True)
        if not margin and box and box["status"] != "unknown":
            return box
        rot = vec(step["rotvec_rad"])
        angle = np.linalg.norm(rot)
        minimum = float("inf")
        for name in s.moving:
            speed = np.linalg.norm(step["shift_mm"])
            if angle:
                v = (self.meshes[name].vertices - s.p) @ start[:3, :3].T
                speed += angle * np.linalg.norm(np.cross(v, rot / angle), axis=1).max()
            for other in s.fixed:
                a, b = s.bodies[name], s.bodies[other]
                todo = [(0.0, 1.0, 0)]
                while todo:
                    lo, hi, depth = todo.pop()
                    if self.calls >= self.budget:
                        raise Exhausted
                    mid = (lo + hi) * 0.5
                    pose = transform(start, s.p, step, mid)
                    self.calls += 1
                    gap = self.dist.gap(a, b, pose)
                    lower = gap - margin - speed * (hi - lo) * 0.5
                    if lower > 1e-6:
                        minimum = min(minimum, float(lower))
                    elif gap <= margin + 1e-6 or depth >= 18:
                        vol = overlap(a.transform(pose[:3]), b)
                        self.last = dict(
                            parts=[name, other],
                            fraction=mid,
                            pose=pose.tolist(),
                            overlap_mm3=vol,
                            status="blocked" if vol > 1e-7 else "unknown",
                        )
                        return self.last
                    else:
                        todo.extend([(mid, hi, depth + 1), (lo, mid, depth + 1)])
        return dict(status="clear", gap_lower_mm=minimum)


def coverage(
    meshes,
    plan,
    source,
    joint,
    moving=None,
    required_rad=None,
    tracking_mm=0.0,
    steps=8,
    budget=80000,
    offsets_mm=None,
):
    j, p, z = joint_data(source, joint)
    low, high = interval(j["limits"] if required_rad is None else required_rad)
    if (
        not 0 <= tracking_mm < math.inf
        or type(steps) != int
        or not 1 <= steps <= 128
        or type(budget) != int
        or not 1 <= budget <= 1000000
    ):
        raise ValueError("Invalid tracking tolerance or coverage budget")
    names = group(plan, source, j, moving)
    checker = PairPaths(meshes, names, p, budget)
    result = dict(
        stage="coverage",
        joint=joint,
        status="unknown",
        moving=sorted(names),
        fixed=checker.scene.fixed,
        required_rad=[low, high],
        tracking_mm=tracking_mm,
        rest_issues=checker.scene.issues,
        scope="Rigid child group. Approach from rest, then continuous monotone required angle with bounded translation. Other bodies fixed.",
    )
    if checker.scene.issues:
        return dict(result, reason="invalid_rest")
    offsets = [ZERO]
    if tracking_mm:
        x = unit(np.cross(z, np.eye(3)[np.argmin(abs(z))]))
        basis = np.array([z, x, np.cross(z, x)])
        raw = (
            offsets_mm
            if offsets_mm is not None
            else [
                v * tracking_mm * s
                for s in (0.5, 1.0)
                for v in np.vstack([basis, -basis])
            ]
        )
        if len(raw) > 64:
            raise ValueError("At most 64 compensation offsets")
        for v in raw:
            v = vec(v)
            if np.linalg.norm(v) > tracking_mm * (1 + 1e-13):
                raise ValueError("Offset exceeds tracking tolerance")
            offsets.append(v)
    grid = np.linspace(low, high, steps + 1).tolist() if high > low else [low]
    if low < 0 < high and 0.0 not in grid:
        grid = sorted(grid + [0.0])
    # Reversing a checked prefix is valid in this frictionless model. When
    # zero lies inside I, first connect to the lower end, then traverse I.
    prefix = [0.0] if low == 0 else np.linspace(0.0, low, steps + 1).tolist()
    angles = prefix + grid[1:]
    split = len(prefix) - 1
    identity = np.eye(4)
    start = (0, 0)
    parent = {start: None}
    todo = deque([start])
    blocked = None
    try:
        while todo:
            node = todo.popleft()
            i, k = node
            if i == len(angles) - 1:
                path = []
                while parent[node] is not None:
                    node, record = parent[node]
                    path.append(record)
                path.reverse()
                first = next(
                    (h for h, e in enumerate(path) if e["from_layer"] >= split),
                    len(path),
                )
                return dict(
                    result,
                    status="pass",
                    path=path,
                    approach_segments=first,
                    max_tracking_mm=max(
                        [0.0]
                        + [float(np.linalg.norm(e["offset_mm"])) for e in path[first:]]
                    ),
                    distance_queries=checker.calls,
                )
            pose = transform(identity, p, edge(z * angles[i], offsets[k]))
            candidates = (
                [(i + 1, k)]
                + [(i, l) for l in range(len(offsets)) if l != k]
                + [(i + 1, l) for l in range(len(offsets)) if l != k]
            )
            for dest in candidates:
                if dest in parent:
                    continue
                h, l = dest
                step = edge(z * (angles[h] - angles[i]), offsets[l] - offsets[k])
                check = checker.check(pose, step)
                if check["status"] != "clear":
                    if blocked is None:
                        blocked = dict(
                            check=check,
                            angle_interval_rad=[angles[i], angles[h]],
                            from_offset_mm=offsets[k].tolist(),
                            step=step,
                        )
                    # Exact tracking fixes the rigid pose. A positive-volume
                    # collision at a mandatory angle rules out every exact path.
                    if (
                        not tracking_mm
                        and check["status"] == "blocked"
                        and min(angles[i], angles[h]) >= low
                        and max(angles[i], angles[h]) <= high
                    ):
                        return dict(
                            result,
                            status="fail",
                            reason="mandatory_pose_intersects",
                            obstruction=dict(
                                check=check,
                                angle_interval_rad=[angles[i], angles[h]],
                                step=step,
                            ),
                            distance_queries=checker.calls,
                        )
                    continue
                parent[dest] = (
                    node,
                    dict(
                        step=step,
                        from_layer=i,
                        angle_rad=angles[h],
                        offset_mm=offsets[l].tolist(),
                        check=check,
                    ),
                )
                # Follow a constant offset cheaply before exploring alternatives.
                if l == k and h > i:
                    todo.appendleft(dest)
                    # Keep alternatives available by revisiting this node.
                    todo.append(node)
                    break
                todo.append(dest)
        reason = "no_checked_chain"
    except Exhausted:
        reason = "distance_budget"
    return dict(
        result,
        reason=reason,
        obstruction=blocked,
        distance_queries=checker.calls,
        reached_nodes=len(parent),
    )
