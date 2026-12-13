"""Piecewise world rotation about the moving pivot plus linear pivot translation."""

import itertools

import fcl
import numpy as np
from scipy.spatial.transform import Rotation

from ..solids import SurfaceDistances, solid, intersection_state
from .sliding import boxes, exact, slide

EPS = 1e-6


class Exhausted(Exception):
    pass


def vec(raw):
    v = np.asarray(raw, float)
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError("Expected a finite 3-vector")
    return v


def edge(rotation, shift):
    return dict(rotvec_rad=vec(rotation).tolist(), shift_mm=vec(shift).tolist())


def transform(start, pivot, step, t=1.0):
    if not np.any(vec(step["rotvec_rad"])):
        out = start.copy()
        out[:3, 3] += t * vec(step["shift_mm"])
        return out
    r = Rotation.from_rotvec(t * vec(step["rotvec_rad"])).as_matrix()
    out = np.eye(4)
    out[:3, :3] = r @ start[:3, :3]
    out[:3, 3] = (
        start[:3, :3] @ pivot
        + start[:3, 3]
        + t * vec(step["shift_mm"])
        - out[:3, :3] @ pivot
    )
    return out


def rest_issues(bodies):
    issues = []
    for a, b in itertools.combinations(sorted(bodies), 2):
        intersection = bodies[a] ^ bodies[b]
        volume = float(intersection.volume())
        state = intersection_state(intersection)
        if state not in {"clear", "contact"}:
            issues.append(
                dict(
                    parts=[a, b], state=state, volume_mm3=volume if np.isfinite(volume) else None,
                    boolean=intersection.status().name
                )
            )
    return issues


class Scene:
    def __init__(self, meshes, moving, pivot, budget, depth=16):
        self.p = vec(pivot)
        self.moving = sorted(moving)
        self.fixed = sorted(set(meshes) - set(moving))
        if not self.fixed or not set(moving) < meshes.keys():
            raise ValueError("Need moving and grounded geometry")
        self.radius = max(
            float(np.linalg.norm(meshes[n].vertices - self.p, axis=1).max())
            for n in moving
        )
        self.bodies = {n: solid(m) for n, m in meshes.items()}
        raw = {n: boxes(m) for n, m in meshes.items()}
        self.enclosed = {n for n, v in raw.items() if v is None}
        self.boxes = {
            n: [(exact(a), exact(b)) for a, b in (v or [meshes[n].bounds])]
            for n, v in raw.items()
        }
        self.box_pairs = 0
        self.issues = rest_issues(self.bodies)
        cache = SurfaceDistances()
        self.models = {n: cache.model(v) for n, v in self.bodies.items()}
        self.blockers = {n: fcl.CollisionObject(self.models[n]) for n in self.fixed}
        self.budget, self.depth, self.calls = budget, depth, 0

    def nearest(self, pose):
        best = None
        tf = fcl.Transform(pose[:3, :3].copy(), pose[:3, 3].copy())
        for a in self.moving:
            obj = fcl.CollisionObject(self.models[a], tf)
            for b, other in self.blockers.items():
                if self.calls >= self.budget:
                    raise Exhausted
                self.calls += 1
                result = fcl.DistanceResult()
                d = fcl.distance(
                    obj, other, fcl.DistanceRequest(enable_nearest_points=True), result
                )
                if not np.isfinite(d) or d >= np.finfo(float).max:
                    raise ValueError("Invalid FCL distance")
                if d <= EPS:
                    return dict(parts=[a, b], gap_mm=max(0.0, float(d)))
                if best is None or d < best["gap_mm"]:
                    x, y = map(vec, result.nearest_points)
                    best = dict(
                        parts=[a, b],
                        gap_mm=float(d),
                        moving_mm=x.tolist(),
                        fixed_mm=y.tolist(),
                    )
        return best

    def check(self, start, step):
        # Given a non-overlapping start, containment cannot appear without a
        # surface crossing. Prove positive separation throughout each interval.
        if self.issues:
            return dict(status="unknown", reason="invalid_rest")
        contact = slide(self, start, step)
        if contact is not None:
            self.box_pairs += contact["box_pairs"]
            if contact["status"] == "clear":
                return contact
        speed = np.linalg.norm(step["shift_mm"]) + self.radius * np.linalg.norm(
            step["rotvec_rad"]
        )
        todo = [(0.0, 1.0, 0)]
        minimum = float("inf")
        closest = None
        while todo:
            a, b, depth = todo.pop()
            t = (a + b) / 2
            near = self.nearest(transform(start, self.p, step, t))
            if closest is None or near["gap_mm"] < closest["gap_mm"]:
                closest = dict(near, t=t)
            lower = near["gap_mm"] - speed * (b - a) / 2
            if lower > EPS:
                minimum = min(minimum, float(lower))
            elif near["gap_mm"] <= EPS or depth >= self.depth:
                return dict(
                    status="unknown",
                    reason="contact_or_unresolved",
                    interval=[a, b],
                    near=closest,
                )
            else:
                todo.extend([(t, b, depth + 1), (a, t, depth + 1)])
        return dict(status="clear", gap_lower_mm=minimum, near=closest)


def replay(scene, path):
    pose, checks = np.eye(4), []
    if scene.issues:
        return dict(status="unknown", rest_issues=scene.issues)
    for step in path:
        check = scene.check(pose, step)
        checks.append(check)
        if check["status"] != "clear":
            return dict(status="unknown", segments=checks)
        pose = transform(pose, scene.p, step)
    return dict(status="clear", segments=checks, pose=pose.tolist())


def recheck(meshes, moving, origin_mm, path):
    """Recompute every segment with the existing pair checker, including endpoint booleans."""
    from ..solids import path_check

    scene = Scene(meshes, moving, origin_mm, 1)
    if scene.issues or not path:
        return dict(status="unknown", rest_issues=scene.issues)
    distances = SurfaceDistances()
    start, pairs, sliding = np.eye(4), 0, []
    for i, step in enumerate(path):
        contact = slide(scene, start, step, independent=True)
        if contact is not None and contact["status"] != "unknown":
            sliding.append(contact)
            if contact["status"] != "clear":
                return dict(contact, segment=i)
            start = transform(start, scene.p, step)
            continue
        speed = np.linalg.norm(step["shift_mm"]) + scene.radius * np.linalg.norm(
            step["rotvec_rad"]
        )

        def move(t):
            return transform(start, scene.p, step, t)

        for a, b in itertools.product(scene.moving, scene.fixed):
            status, t = path_check(
                scene.bodies[a],
                scene.bodies[b],
                move,
                speed,
                depth=18,
                budget=65536,
                distances=distances,
            )
            pairs += 1
            if status != "clear":
                return dict(status=status, segment=i, parts=[a, b], fraction=t)
        start = move(1.0)
    return dict(status="clear", pairs=pairs, sliding=sliding, pose=start.tolist())
