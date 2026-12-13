import fcl
import manifold3d as md
import numpy as np
import trimesh


def load_volume(path):
    mesh = trimesh.load(path, force="mesh")
    # Binary STL can repeat vertices at a pole. Keep collinear faces with distinct indices.
    a, b, c = mesh.faces.T
    valid = (a != b) & (b != c) & (c != a)
    removed = int((~valid).sum())
    if removed:
        mesh.update_faces(valid)
        mesh.remove_unreferenced_vertices()
    if mesh.is_empty or not mesh.is_volume:
        raise ValueError(f"{path.name}: expected a closed, consistently wound solid")
    return mesh, removed


def solid(mesh):
    value = md.Manifold(
        md.Mesh64(
            np.asarray(mesh.vertices, dtype=np.float64).copy(),
            np.asarray(mesh.faces, dtype=np.uint64).copy(),
        )
    )
    if value.status() != md.Error.NoError or value.is_empty():
        raise ValueError(f"Invalid solid: {value.status()}")
    return value


def unit(raw):
    v = np.asarray(raw, dtype=float)
    if v.shape != (3,) or not np.isfinite(v).all() or np.linalg.norm(v) == 0:
        raise ValueError("Expected a nonzero direction vector")
    return v / np.linalg.norm(v)


# Volume in mm³. This is a numerical guard for boolean residuals, never a
# manufacturing clearance or a limit on permitted motion.
VOLUME_EPS = 1e-7


def _flat_component(piece):
    """Recognise collapsed contact faces, even on an oblique support plane."""
    points = piece.to_mesh64().vert_properties[:, :3]
    if not len(points) or not np.isfinite(points).all():
        return False
    span = np.ptp(points, axis=0)
    if np.min(span) == 0:
        return True
    # The tolerance below scales only with the arithmetic precision of the
    # coordinates. A small but resolved 3D sliver is not evidence of contact.
    eps = 32 * np.spacing(max(1., float(np.max(np.abs(points)))))
    v = points - points[0]
    edge = v[np.argmax(np.linalg.norm(v, axis=1))]
    normals = np.cross(edge, v)
    normal = normals[np.argmax(np.linalg.norm(normals, axis=1))]
    length = np.linalg.norm(normal)
    if length <= eps * np.linalg.norm(edge):
        return True
    return bool(np.max(np.abs(v @ normal)) <= eps * length)


def intersection_state(cut):
    """Classify a rest-pose Boolean without treating a tiny volume as a gap."""
    if cut.status() != md.Error.NoError:
        return "unknown"
    if cut.is_empty():
        return "clear"
    volume = float(cut.volume())
    if not np.isfinite(volume) or volume < -VOLUME_EPS:
        return "unknown"
    if volume > VOLUME_EPS:
        return "penetration"
    pieces = cut.decompose()
    if pieces and all(_flat_component(piece) for piece in pieces):
        return "contact"
    # Check small positive intersections independently of flat cancellation
    # artifacts. Ambiguous 3D remnants must never certify a clear path.
    return "unknown"


def overlap(a, b):
    return max(0.0, (a ^ b).volume())


class SurfaceDistances:
    """Build one triangle BVH per solid. Rigid poses only change the query transform."""

    def __init__(self, cache=None):
        self.models = {}
        self.cache = cache
        self.ids = {}

    def reuse(self, kind, a, b, params, fn):
        if self.cache is None:
            return fn()
        from .incremental import digest

        for obj in (a, b):
            if obj not in self.ids:
                m = obj.to_mesh64()
                self.ids[obj] = digest(
                    m.vert_properties.tobytes() + m.tri_verts.tobytes()
                )
        return self.cache.pair(kind, self.ids[a], self.ids[b], params, fn)

    def model(self, body):
        if body not in self.models:
            mesh = body.to_mesh64()
            bvh = fcl.BVHModel()
            bvh.beginModel(len(mesh.tri_verts), len(mesh.vert_properties))
            bvh.addSubModel(
                np.ascontiguousarray(mesh.vert_properties[:, :3], dtype=float),
                np.ascontiguousarray(mesh.tri_verts, dtype=np.int32),
            )
            bvh.endModel()
            self.models[body] = bvh
        return self.models[body]

    def gap(self, a, b, pose=None):
        tf = (
            fcl.Transform()
            if pose is None
            else fcl.Transform(pose[:3, :3].copy(), pose[:3, 3].copy())
        )
        distance = fcl.distance(
            fcl.CollisionObject(self.model(a), tf),
            fcl.CollisionObject(self.model(b)),
            fcl.DistanceRequest(),
            fcl.DistanceResult(),
        )
        if not np.isfinite(distance) or distance >= np.finfo(float).max:
            raise ValueError("Invalid FCL surface distance")
        return max(0.0, float(distance))


def path_check(
    moving,
    fixed,
    transform,
    speed,
    depth=13,
    *,
    distances=None,
    budget=1024,
    motion_key=None,
    extensions=(),
    trace=None,
):
    """Bound between samples by maximum point displacement. Unresolved contact stays unknown."""
    distances = distances or SurfaceDistances()
    if (
        motion_key is not None
        and distances.cache is not None
        and trace is None
        and not extensions
    ):
        return distances.reuse(
            "path",
            moving,
            fixed,
            [motion_key, speed, depth, budget],
            lambda: path_check(
                moving,
                fixed,
                transform,
                speed,
                depth,
                distances=distances,
                budget=budget,
            ),
        )
    pending = [(0.0, 1.0, 0)]
    deferred = []
    levels = iter(extensions)
    used = 0
    if trace is not None:
        trace.clear()
        trace.update(queries=0, budgets=[budget], depth=depth)
    for t in (0.0, 1.0):
        if overlap(moving.transform(transform(t)[:3]), fixed) > 1e-7:
            return "blocked", t
    while pending or deferred:
        if not pending or used >= budget:
            nxt = next(levels, None)
            if nxt is None:
                if trace is not None:
                    trace["reason"] = (
                        "query_limit" if pending else "depth_limit_or_contact"
                    )
                return "unknown", None
            depth, budget = nxt
            pending.extend(deferred)
            deferred = []
            if trace is not None:
                trace["budgets"].append(budget)
                trace["depth"] = depth
        used += 1
        if trace is not None:
            trace["queries"] = used
        lo, hi, level = pending.pop()
        mid = (lo + hi) / 2
        pose = transform(mid)
        bound = speed * (hi - lo) / 2 + 1e-6
        gap = distances.gap(moving, fixed, pose)
        if gap > bound:
            continue
        if gap <= 1e-6 and overlap(moving.transform(pose[:3]), fixed) > 1e-7:
            return "blocked", mid
        if level >= depth:
            deferred.extend([(lo, mid, level + 1), (mid, hi, level + 1)])
            continue
        pending.extend([(lo, mid, level + 1), (mid, hi, level + 1)])
    return "clear", None
