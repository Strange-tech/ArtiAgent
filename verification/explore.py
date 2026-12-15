"""Finite path diagnostics. A failed search never establishes uniqueness."""

import itertools
import math

import numpy as np
from trimesh import transformations as tf

from .solids import SurfaceDistances, overlap, path_check, solid, unit
from .thread_motion import check_thread
from .dof import MULTI, scalar_factors


def vec(x):
    a = np.asarray(x, float)
    if a.shape != (3,) or not np.isfinite(a).all():
        raise ValueError("Expected finite XYZ")
    return a


class _OrderLimit(Exception):
    pass


class _OrderCache:
    """Local to one search. Repeated obstacle/pose pairs share certified results."""

    def __init__(self):
        self.rows = {}
        self.hits = 0

    def pair(self, kind, a, b, params, compute):
        from .incremental import key

        token = key([kind, a, b, params])
        if token in self.rows:
            self.hits += 1
            return self.rows[token]
        result = compute()
        self.rows[token] = result
        return result


class _OrderDistances(SurfaceDistances):
    def __init__(self, seconds):
        import time

        if not 0 <= seconds <= 900:
            raise ValueError("time_limit_s must be between 0 and 900")
        super().__init__(_OrderCache())
        self.clock = time.monotonic
        self.deadline = self.clock() + seconds
        self.queries = 0

    def check_time(self):
        if self.clock() >= self.deadline:
            raise _OrderLimit()

    def gap(self, a, b, pose=None):
        self.check_time()
        self.queries += 1
        return super().gap(a, b, pose)


def order(
    meshes, plan, directions=None, budget=300, multi_stage=True, time_limit_s=180
):
    """Search backwards. Memoize remaining sets and respect screw prerequisites."""
    from .manufacturing.route import groups
    if groups(plan):
        return dict(status="unknown", reason="Order search enumerates loose parts. Supply a build-unit sequence for replay.", assembly=None)
    solids = {k: solid(v) for k, v in meshes.items()}
    d = _OrderDistances(time_limit_s)
    steps = {s["part"]: s for s in plan.get("assembly", [])}
    axes = [unit(vec(x)) for x in (directions or list(np.eye(3)) + list(-np.eye(3)))]
    tried, dead = [], set()

    def visit(left):
        if not left:
            return []
        if left in dead:
            return None
        receivers = {
            steps[n]["thread"]["receiver"] for n in left if "thread" in steps.get(n, {})
        }
        for n in sorted(
            left - receivers, key=lambda k: ("thread" not in steps.get(k, {}), k)
        ):
            others = sorted(left - {n})
            step = steps.get(n, {})
            candidates = (
                [step]
                if "thread" in step
                else (
                    [dict(part=n, insert=a.tolist()) for a in axes]
                    if others
                    else [dict(part=n)]
                )
            )
            if others and "thread" not in step and "insert" in step:
                candidates = [step] + list(candidates)
            for candidate in candidates:
                d.check_time()
                if len(tried) >= budget:
                    return None
                if others and multi_stage:
                    candidate = dict(candidate, auto_route=True)
                if "thread" in candidate:
                    result = next(
                        check_thread(
                            candidate, others, plan["parts"], meshes, solids, d
                        )
                    )
                    ok = result["status"] == "pass"
                elif others:
                    from .routes import approach

                    result = approach(
                        candidate, -unit(candidate["insert"]), others, solids, d
                    )
                    ok = result["state"] == "clear"
                else:
                    result, ok = {}, True
                tried.append(dict(candidate=candidate, result=result))
                if ok:
                    access = result.get("approach", result)
                    if "route" in access:
                        candidate = dict(candidate, route=access["route"])
                    prefix = visit(left - {n})
                    if prefix is not None:
                        return prefix + [candidate]
                    break  # All withdrawals leave exactly the same remaining assembly.
        dead.add(left)
        return None

    timed_out = False
    try:
        solution = visit(frozenset(solids))
    except _OrderLimit:
        solution = None
        timed_out = True
    return dict(
        status="found" if solution else "unknown",
        assembly=solution,
        attempts=len(tried),
        recent=tried[-8:],
        budget_reached=timed_out or len(tried) >= budget,
        time_limit_reached=timed_out,
        time_limit_s=time_limit_s,
        distance_queries=d.queries,
        cached_paths=d.cache.hits,
        scope="Bounded reverse search, including optional staged access and declared threads. Recompile the proposed plan.",
    )


def chains(source):
    parents = {j["child"]: j for j in source["joints"]}
    result = {}
    for child in source["links"]:
        name = child
        path, seen = [], set()
        while name in parents:
            if name in seen:
                raise ValueError("Cyclic joints")
            seen.add(name)
            path.append(parents[name])
            name = parents[name]["parent"]
        result[child] = path[::-1]
    return result


def pose(path, values):
    m = np.eye(4)
    for j in path:
        if j["type"] == "fixed":
            continue
        if j["type"] in MULTI:
            from .dof import transform
            m = m @ transform(j, values.get(j["name"], np.zeros(len(j["axes"]))))
            continue
        v = values.get(j["name"], 0.0)
        axis = unit(vec(j["axis"]))
        m = m @ (
            tf.translation_matrix(v * axis)
            if j["type"] == "prismatic"
            else tf.rotation_matrix(v, axis, vec(j["origin_mm"]))
        )
    return m


def _sweep_bounds(path, mesh, start, end):
    """Enclose the path in the common parent frame over one linear segment.

    Walk from child to root. The child's midpoint cloud inflated by half
    its speed bound contains all its poses over this unit-time interval.
    A revolute joint adds |dq| times the resulting *perpendicular* radius.
    This avoids charging a long lead screw for its length on every turn.
    """
    points = np.asarray(mesh.vertices)
    speed = 0.0
    for j in reversed(path):
        if j["type"] == "fixed":
            continue
        a, b = start.get(j["name"], 0.0), end.get(j["name"], 0.0)
        mid = (a + b) * .5
        axis = unit(j["axis"])
        if j["type"] == "prismatic":
            speed += abs(b-a)
            points = points + axis * mid
        else:
            pivot = vec(j["origin_mm"])
            radius = np.linalg.norm(np.cross(points - pivot, axis), axis=1).max()
            speed += abs(b-a) * (float(radius) + speed * .5)
            points = (points - pivot) @ tf.rotation_matrix(mid, axis)[:3,:3].T + pivot
    return speed, points.min(axis=0) - .5*speed, points.max(axis=0) + .5*speed


def _components(paths, joints, waypoints, stages):
    """Expand T1 T2 R or R1 R2 R3 in place, preserving tree ordering and pivots."""
    expanded = {}
    values = [dict(q) for q in waypoints]
    for j in joints:
        name = j["name"]
        expanded[name] = scalar_factors(j)
        if j["type"] not in MULTI:
            continue
        axes = j["axes"]
        for q in values:
            vector = q.pop(name, [0.] * len(axes))
            if (not isinstance(vector, (list, tuple)) or len(vector) != len(axes)
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in vector)):
                raise ValueError(f"Expected {len(axes)} coordinates for {name}")
            q.update({(name, i): value for i, value in enumerate(vector)})
    paths = {n: [c for j in path for c in
                 expanded[j["name"]][:stages.get(j["name"], {}).get(n)]] for n, path in paths.items()}
    limits = {j["name"]: j["limits"] for items in expanded.values()
              for j in items if j["type"] != "fixed"}
    return paths, limits, values


def coupled(meshes, plan, source, waypoints):
    """Piecewise linear simultaneous joint travel. Bound relative point speed."""
    paths = chains(source)
    paths = {n: paths[owner] for n, owner in plan["parts"].items()}
    if len(waypoints) < 2:
        raise ValueError("Supply two or more joint configurations")
    from .dof import validate_stages
    validate_stages(plan, source)
    paths, limits, coordinates = _components(paths, source["joints"], waypoints,
                                             plan.get("joint_stages", {}))
    for q in coordinates:
        if not q.keys() <= limits.keys() or any(
            not lo <= q.get(k, 0) <= hi for k, (lo, hi) in limits.items()
        ):
            raise ValueError("Unknown joint or position outside limits")
    solids = {k: solid(v) for k, v in meshes.items()}
    d = SurfaceDistances()
    findings = []
    for i, (a, b) in enumerate(zip(coordinates, coordinates[1:])):
        bounds = {}

        def envelope(name, path):
            key = name, len(path)  # only suffixes of a given part's chain
            if key not in bounds:
                bounds[key] = _sweep_bounds(path, meshes[name], a, b)
            return bounds[key]

        for x, y in itertools.combinations(meshes, 2):
            # Transform x into y's rest frame. Cancel the common prefix.
            left, right = paths[x], paths[y]
            while left and right and left[0] == right[0]:
                left, right = left[1:], right[1:]
            if not left and not right:
                if i == 0 and overlap(solids[x], solids[y]) > 1e-7:
                    findings.append(
                        dict(segment=i, parts=[x, y], state="blocked", fraction=0)
                    )
                continue

            def move(t, a=a, b=b, left=left, right=right):
                q = {k: (1 - t) * a.get(k, 0) + t * b.get(k, 0) for k in limits}
                return np.linalg.inv(pose(right, q)) @ pose(left, q)

            # Surface gap is invariant under the inverse right transform.
            # Its variation is bounded by the sum of the two point speeds.
            vx, lx, hx = envelope(x, left)
            vy, ly, hy = envelope(y, right)
            if np.any(lx > hy + 1e-6) or np.any(ly > hx + 1e-6):
                continue
            state, t = path_check(
                solids[x], solids[y], move, vx + vy, distances=d, depth=18, budget=16384
            )
            if state != "clear":
                q = None
                if t is not None:
                    # Restore the public coordinate chart. Internal multi-axis
                    # factors use tuple keys, which cannot be saved as JSON.
                    q = {}
                    for j in source["joints"]:
                        if j["type"] == "fixed":
                            continue
                        name = j["name"]
                        def at(k):
                            return (1-t)*a.get(k, 0) + t*b.get(k, 0)
                        q[name] = ([at((name,k)) for k in range(len(j["axes"]))]
                                   if j["type"] in MULTI else at(name))
                findings.append(dict(segment=i, parts=[x, y], state=state, fraction=t, coordinates=q))
    return dict(
        stage="coupled",
        status="fail"
        if any(f["state"] == "blocked" for f in findings)
        else "unknown"
        if findings
        else "pass",
        findings=findings,
        waypoints=waypoints,
        scope="Only these prescribed segments, with declared owners",
    )


def play(
    meshes, plan, source, joint, tolerance_mm=None, probes=None, moving=None, landmarks=None
):
    """Numerical lower bound for revolute play using axial/radial invariants."""
    j = next((x for x in source["joints"] if x["name"] == joint), None)
    if (
        not j
        or j["type"] not in ("continuous", "revolute")
        or (tolerance_mm is not None and not 0 <= tolerance_mm < math.inf)
    ):
        raise ValueError("Expected revolute joint and finite nonnegative tolerance")
    z, p = unit(vec(j["axis"])), vec(j["origin_mm"])
    child = [n for n, o in plan["parts"].items() if o == j["child"]]
    moving = set(child if moving is None else moving)
    if (
        not moving
        or not moving < meshes.keys()
        or not moving.intersection(child)
        or any(plan["parts"][n] == j["parent"] for n in moving)
    ):
        raise ValueError("Move child geometry and keep parent grounded")
    target = sorted(moving.intersection(child))
    pts = (
        np.vstack([meshes[n].vertices for n in target])
        if landmarks is None
        else np.array([vec(x) for x in landmarks])
    )
    if not len(pts):
        raise ValueError("Need a landmark")
    solids = {k: solid(v) for k, v in meshes.items()}
    if any(
        overlap(solids[x], solids[y]) > 1e-7
        for x, y in itertools.combinations(meshes, 2)
    ):
        return dict(stage="play", status="unknown", reason="Rest pose intersects")
    if probes is None:
        x = unit(np.cross(z, np.eye(3)[np.argmin(abs(z))]))
        axes = [x, -x, np.cross(z, x), -np.cross(z, x)]
        probes = [
            dict(shift_mm=(a * distance).tolist())
            for distance in (0.1, 0.5, 2.0)
            for a in [z, -z, *axes]
        ]
        probes.extend(
            dict(axis=a.tolist(), angle_deg=t, shift_mm=(z * s).tolist())
            for t in (1.0, 2.0, 4.0)
            for a in axes
            for s in (0.0, 0.02, -0.02)
        )

    def invariants(v):
        return np.column_stack(
            ((v - p) @ z, np.linalg.norm(np.cross(v - p, z), axis=1))
        )

    base = invariants(pts)
    best, witness = 0.0, None
    counts = dict(clear=0, blocked=0, unknown=0)
    d = SurfaceDistances()
    events = []
    for probe in probes:
        pivot = vec(probe.get("pivot_mm", p))
        axis = unit(vec(probe.get("axis", z)))
        shift = vec(probe.get("shift_mm", [0] * 3))
        angle = math.radians(float(probe.get("angle_deg", 0)))
        if not math.isfinite(angle):
            raise ValueError("Nonfinite rotation")

        def move(t, shift=shift, angle=angle, axis=axis, pivot=pivot):
            return tf.translation_matrix(t * shift) @ tf.rotation_matrix(
                t * angle, axis, pivot
            )

        state = "clear"
        for a, b in itertools.product(sorted(moving), sorted(meshes.keys() - moving)):
            r = np.linalg.norm(np.cross(meshes[a].vertices - pivot, axis), axis=1).max()
            s, t = path_check(
                solids[a],
                solids[b],
                move,
                np.linalg.norm(shift) + abs(angle) * r,
                depth=17,
                budget=8192,
                distances=d,
            )
            if s != "clear":
                state = s
                events.append(dict(probe=probe, parts=[a, b], state=s, fraction=t))
                break
        counts[state] += 1
        if state != "clear":
            continue
        end = tf.transform_points(pts, move(1))
        deviation = np.linalg.norm(invariants(end) - base, axis=1)
        i = int(deviation.argmax())
        if deviation[i] > best:
            best = float(deviation[i])
            witness = dict(
                probe=probe,
                pivot_mm=pivot.tolist(),
                landmark_mm=pts[i].tolist(),
                endpoint_mm=end[i].tolist(),
            )
    return dict(
        stage="play",
        joint=joint,
        status=("measured" if witness is not None else "unknown") if tolerance_mm is None
               else ("fail" if best > tolerance_mm else "unknown"),
        tolerance_mm=tolerance_mm,
        lower_bound_mm=best,
        upper_bound_mm=None,
        witness=witness,
        counts=counts,
        obstacles=events[:12],
        moving=sorted(moving),
        fixed=sorted(meshes.keys() - moving),
        scope="Nominal rigid straight twist probes from rest. Axial and radial invariants bound deviation from any ideal rotation. No containment or retention certificate.",
    )


def gravity(
    meshes,
    plan,
    source,
    density_kg_m3,
    positions=None,
    gravity_m_s2=(0, 0, -9.81),
    mirror_axis=None,
    plane_mm=0.0,
):
    """Static external loads from actual nominal meshes. Locked pose, uniform effective density."""
    positions = positions or {}
    if any(j["type"] in MULTI for j in source["joints"]):
        raise ValueError("Scalar axial load projections are undefined for a multi-coordinate joint")
    g = vec(gravity_m_s2)
    paths = chains(source)
    limits = {j["name"]: j["limits"] for j in source["joints"] if j["type"] != "fixed"}
    if not positions.keys() <= limits.keys() or any(
        not lo <= positions.get(k, 0) <= hi for k, (lo, hi) in limits.items()
    ):
        raise ValueError("Invalid joint position")
    bodies = {}
    if mirror_axis is not None:
        axis_index = ["x", "y", "z"].index(mirror_axis)
        if not math.isfinite(plane_mm):
            raise ValueError("Expected a finite mirror plane coordinate")
        normal = np.eye(3)[axis_index]
        reflect = tf.reflection_matrix(normal * plane_mm, normal)
    for n, m in meshes.items():
        rho = density_kg_m3[n] if isinstance(density_kg_m3, dict) else density_kg_m3
        if not 0 < rho < math.inf:
            raise ValueError("Positive effective density required")
        T = pose(paths[plan["parts"][n]], positions)
        com = T[:3, :3] @ m.center_mass + T[:3, 3]
        bodies[n] = dict(mass_kg=float(m.volume * rho * 1e-9), center_mm=com.tolist())
        if mirror_axis is not None:
            posed = m.copy().apply_transform(T)
            reflected = posed.copy().apply_transform(reflect)
            shared = overlap(solid(posed), solid(reflected))
            bodies[n]["unmatched_volume_fraction"] = max(
                0.0, 1.0 - shared / posed.volume
            )
            bodies[n]["offset_mm"] = float(com[axis_index] - plane_mm)
    mass = sum(b["mass_kg"] for b in bodies.values())
    center = (
        sum(b["mass_kg"] * np.array(b["center_mm"]) for b in bodies.values()) / mass
    )
    assembly = dict(mass_kg=mass, center_mm=center.tolist())
    if mirror_axis is not None:
        assembly.update(
            mirror_axis=mirror_axis,
            plane_mm=plane_mm,
            offset_mm=float(center[axis_index] - plane_mm),
        )
    loads = []
    for j in source["joints"]:
        if j["type"] == "fixed":
            continue
        T = pose(paths[j["parent"]], positions)
        axis = T[:3, :3] @ unit(vec(j["axis"]))
        p = T[:3, :3] @ vec(j["origin_mm"]) + T[:3, 3]
        force, moment = np.zeros(3), np.zeros(3)
        for n, b in bodies.items():
            if j in paths[plan["parts"][n]]:
                f = g * b["mass_kg"]
                force += f
                moment += np.cross((vec(b["center_mm"]) - p) * 0.001, f)
        loads.append(
            dict(
                joint=j["name"],
                force_N=force.tolist(),
                moment_Nm=moment.tolist(),
                axial_force_N=float(force @ axis),
                axial_moment_Nm=float(moment @ axis),
            )
        )
    return dict(
        bodies=bodies,
        assembly=assembly,
        loads=loads,
        positions=positions,
        scope="Gravity demand only at prescribed pose. Uniform effective density per part. No holding capacity inferred.",
    )
