"""Find reachable counterexamples. Absence of evidence never certifies bounded play."""

import math
from collections import Counter, deque

import numpy as np

from ..solids import unit
from .paths import Exhausted, Scene, edge, transform, vec
from .pose_error import FULL, contains_travel, interval, landmarks, points, pose_error


def task(
    source,
    joint,
    tolerance_mm=None,
    landmarks_mm=None,
    allowed_rad=FULL,
    required_rad=None,
    tracking_mm=0.0,
    moving=None,
    budget=8000,
    seed=0,
    attempts=180,
    guided=True,
):
    j = next((j for j in source["joints"] if j["name"] == joint), None)
    if not j or j["type"] not in ("revolute", "continuous"):
        raise ValueError("Expected a rotation joint")
    required = interval(j["limits"] if required_rad is None else required_rad)
    if not contains_travel(required, allowed_rad):
        raise ValueError("Allowed travel must contain required travel modulo one turn")
    if (tolerance_mm is not None and not 0 < tolerance_mm < math.inf) or not (
        0 <= tracking_mm < math.inf
    ):
        raise ValueError("Invalid tolerances")
    if any(
        type(x) != int or not 0 < x <= limit
        for x, limit in [(budget, 500000), (attempts, 5000)]
    ):
        raise ValueError("Invalid query or attempt budget")
    if type(seed) != int or seed < 0 or type(guided) != bool:
        raise ValueError("Invalid seed or guidance flag")
    if moving is not None and (
        not isinstance(moving, list)
        or not moving
        or not all(isinstance(n, str) for n in moving)
    ):
        raise ValueError("Expected explicit moving part names")
    return dict(
        joint=joint,
        origin_mm=vec(j["origin_mm"]).tolist(),
        axis=unit(j["axis"]).tolist(),
        required_rad=list(required),
        allowed_rad=list(interval(allowed_rad)),
        tolerance_mm=tolerance_mm,
        tracking_mm=tracking_mm,
        landmarks_mm=points(landmarks_mm).tolist(),
        moving=moving,
        budget=budget,
        attempts=attempts,
        seed=seed,
        guided=guided,
        assumptions="Nominal rigid meshes at rest. Other parts fixed. No loads, friction, compliance, winding or engagement test.",
    )


def group(plan, source, j, moving):
    links = {j["child"]}
    for _ in source["joints"]:
        links.update(k["child"] for k in source["joints"] if k["parent"] in links)
    names = (
        {n for n, o in plan["parts"].items() if o in links}
        if moving is None
        else set(moving)
    )
    owners = {plan["parts"][n] for n in names}
    if j["child"] not in owners or j["parent"] in owners:
        raise ValueError("Move the child and ground the parent")
    return names


def metric(c, pose):
    return pose_error(
        c["landmarks_mm"], c["origin_mm"], c["axis"], pose, c["allowed_rad"]
    )


def crossing(c, path):
    """Chronological subdivision. Prove safe prefixes by Lipschitz continuity.
    Bracket the first violation even if an earlier near-threshold interval is unresolved.
    """
    p = vec(c["origin_mm"])
    radius = np.linalg.norm(points(c["landmarks_mm"]) - p, axis=1).max()
    tol = c["tolerance_mm"]
    start, safe, observed, evaluations = np.eye(4), 0.0, None, 0
    for i, step in enumerate(path):
        speed = np.linalg.norm(step["shift_mm"]) + radius * np.linalg.norm(
            step["rotvec_rad"]
        )
        end = transform(start, p, step)
        val = metric(c, end)
        if val["lower_mm"] > tol:
            observed = dict(time=i + 1.0, error=val)
        todo = [(0.0, 1.0, 0)]
        while todo and evaluations < 512:
            a, b, depth = todo.pop()
            if observed and i + a >= observed["time"]:
                continue
            t = (a + b) / 2
            val = metric(c, transform(start, p, step, t))
            evaluations += 1
            if val["upper_mm"] + speed * (b - a) / 2 <= tol:
                if safe == i + a:
                    safe = i + b
                continue
            if val["lower_mm"] > tol:
                observed = dict(time=i + t, error=val)
            if depth < 16:
                todo.extend([(t, b, depth + 1), (a, t, depth + 1)])
        if observed:
            observed["pose"] = transform(start, p, step, observed["time"] - i).tolist()
            return dict(
                safe_until=safe,
                first_observed=observed,
                evaluations=evaluations,
                time_unit="segment index plus local fraction, zero based",
            )
        start = end
    return None


def guided_step(node, step, p):
    near = node["near"]
    if not near or "moving_mm" not in near:
        return None
    x, y = vec(near["moving_mm"]), vec(near["fixed_mm"])
    normal = unit(x - y)
    pose = node["pose"]
    pivot = pose[:3, :3] @ p + pose[:3, 3]
    rot, shift = vec(step["rotvec_rad"]), vec(step["shift_mm"])
    approach = np.dot(normal, shift + np.cross(rot, x - pivot))
    relief = max(0.0, -approach) + 0.18 * near["gap_mm"]
    return edge(rot * 0.75, (shift + normal * relief) * 0.75)


def search(meshes, plan, source, joint, tolerance_mm=None, landmarks_mm=None, **options):
    j = next((j for j in source["joints"] if j["name"] == joint), None)
    if not j:
        raise ValueError("Unknown joint")
    automatic = landmarks_mm is None
    if automatic:
        landmarks_mm = landmarks(
            np.vstack(
                [
                    meshes[n].vertices
                    for n, o in plan["parts"].items()
                    if o == j["child"]
                ]
            )
        )
    c = task(source, joint, tolerance_mm, landmarks_mm, **options)
    names = group(plan, source, j, c["moving"])
    c["moving"] = sorted(names)
    c["landmark_source"] = (
        "candidate support points (diagnostic)"
        if automatic
        else "supplied rest coordinates"
    )
    scene = Scene(meshes, names, c["origin_mm"], c["budget"])
    c["fixed"] = scene.fixed
    result = dict(
        stage="search",
        joint=joint,
        status="unknown",
        contract=c,
        lower_bound_mm=0.0,
        global_upper_mm=None,
        coverage="unknown",
        retention="unknown",
        rest_issues=scene.issues,
        distance_queries=0,
        attempts=0,
        reachable_seeds_rad=[],
        first_failure=None,
        witness=None,
    )
    if scene.issues:
        return dict(result, reason="invalid_rest")
    p, z = vec(c["origin_mm"]), unit(c["axis"])
    x = unit(np.cross(z, np.eye(3)[np.argmin(abs(z))]))
    y = np.cross(z, x)
    zero = np.zeros(3)
    rng = np.random.default_rng(c["seed"])
    lever = max(1.0, float(np.linalg.norm(points(landmarks_mm) - p, axis=1).max()))
    # Keep the historical proposal sizes for comparable measurements.
    step_mm = 1.0 if tolerance_mm is None else tolerance_mm
    c["search_scale_mm"] = step_mm
    angle = min(0.18, 1.45 * step_mm / lever)
    counts = Counter()
    nodes = [dict(pose=np.eye(4), path=[], checks=[], score=0.0)]
    roots = [0]
    pending = deque()
    result["reason"] = "attempt_budget"
    try:
        nodes[0]["near"] = scene.nearest(np.eye(4))
        result["rest_nearest"] = nodes[0]["near"]
        lo, hi = c["required_rad"]
        if lo <= 0 <= hi:
            result["reachable_seeds_rad"].append(0.0)
        # Try interior anchors near rest before more expensive longer sweeps.
        for a in sorted(
            set(np.clip([-angle, angle, lo * 0.5, hi * 0.5], lo, hi)),
            key=lambda v: (abs(v), -v),
        ):
            if abs(a) > 1e-10:
                pending.append((0, edge(z * a, zero), "seed", float(a)))
        if scene.boxes and nodes[0]["near"]["gap_mm"] <= 1e-6:
            for v in np.vstack([np.eye(3), -np.eye(3)]):
                pending.appendleft(
                    (0, edge(zero, v * 1.3 * step_mm), "slide", None)
                )
        for v in [x, -x, y, -y]:
            pending.append((0, edge(v * angle, zero), "tilt", None))
            for sign in [-1, 1]:
                pending.append(
                    (
                        0,
                        edge(
                            v * angle,
                            z
                            * sign
                            * min(
                                0.12 * step_mm, 0.35 * nodes[0]["near"]["gap_mm"]
                            ),
                        ),
                        "mixed",
                        None,
                    )
                )
        for v in [z, -z, x, -x, y, -y]:
            pending.append((0, edge(zero, v * 1.3 * step_mm), "translation", None))
        for v in [z, -z, x, -x, y, -y]:
            pending.append((0, edge(zero, v * 0.45 * step_mm), "approach", None))
        if c["allowed_rad"][1] - c["allowed_rad"][0] < 2 * math.pi:
            for a in (c["allowed_rad"][0] - angle, c["allowed_rad"][1] + angle):
                pending.append((0, edge(z * a, zero), "overtravel", None))
        for k in range(c["attempts"]):
            if pending:
                index, step, kind, anchor = pending.popleft()
            else:
                u = rng.random()
                if u < 0.28:
                    index = max(range(len(nodes)), key=lambda i: nodes[i]["score"])
                elif u < 0.58:
                    index = int(rng.choice(roots))
                else:
                    index = int(rng.integers(len(nodes)))
                parent = nodes[index]
                scale = float(rng.choice([0.08, 0.25, 0.55, 1.0, 1.6]))
                gap = parent["near"]["gap_mm"]
                shift = unit(rng.normal(size=3)) * rng.choice(
                    [gap * 0.5, step_mm * scale, 0.0]
                )
                rot = unit(rng.normal(size=3)) * angle * scale
                if rng.random() < 0.22:
                    rot = zero
                step, kind, anchor = edge(rot, shift), "explore", None
            parent = nodes[index]
            result["attempts"] += 1
            counts[kind] += 1
            # Reserve queries for non-ideal motion. A long nominal arc or
            # near-tangent edge must not consume the entire search budget.
            cap = max(
                len(scene.moving) * len(scene.fixed) * 3,
                c["budget"] // (16 if kind == "seed" else 6),
            )
            scene.budget = min(c["budget"], scene.calls + cap)
            try:
                check = scene.check(parent["pose"], step)
            except Exhausted:
                if scene.calls >= c["budget"]:
                    raise
                counts["capped_" + kind] += 1
                continue
            finally:
                scene.budget = c["budget"]
            if check["status"] != "clear":
                counts["unresolved"] += 1
                result["last_unresolved"] = dict(step=step, check=check)
                if c["guided"] and kind not in ("guide", "seed"):
                    correction = guided_step(parent, step, p)
                    if correction:
                        pending.appendleft((index, correction, "guide", None))
                continue
            pose = transform(parent["pose"], p, step)
            error = metric(c, pose)
            path, checks = parent["path"] + [step], parent["checks"] + [check]
            score = error["lower_mm"]
            evidence = dict(path=path, segments=checks, pose=pose.tolist(), error=error)
            if score > result["lower_bound_mm"] or result["witness"] is None:
                result.update(lower_bound_mm=score, witness=evidence)
            if tolerance_mm is None:
                result["status"] = "measured"
            elif score > tolerance_mm and result["status"] != "fail":
                result.update(
                    status="fail",
                    first_failure=dict(evidence, queries=scene.calls, attempt=k + 1),
                )
            if kind == "slide" and len(path) < 5:
                pending.append(
                    (len(nodes), edge(zero, 2 * vec(step["shift_mm"])), "slide", None)
                )
            if kind == "approach":
                for v in (x, -x, y, -y):
                    pending.append((len(nodes), edge(v * angle, zero), "turn", None))
            if kind == "seed":
                roots.append(len(nodes))
                result["reachable_seeds_rad"].append(anchor)
            counts["clear"] += 1
            nodes.append(
                dict(
                    pose=pose,
                    path=path,
                    checks=checks,
                    score=score,
                    near=scene.nearest(pose),
                )
            )
    except Exhausted:
        result["reason"] = "distance_budget"
    finally:
        result.update(
            distance_queries=scene.calls,
            box_pair_checks=scene.box_pairs,
            counts=dict(counts),
        )
    if not result["witness"] and nodes[0].get("near", {}).get("gap_mm", 1.0) <= 1e-6:
        result["reason"] = "rest_contact_unresolved"
    result["off_axis_attempts"] = (
        result["attempts"] - counts["seed"] - counts["overtravel"]
    )
    result["budget_policy"] = (
        "Per-edge caps of 1/16 for anchors and 1/6 otherwise, at least three pair sweeps, within total budget"
    )
    if result["status"] == "fail":
        bracket = crossing(c, result["witness"]["path"])
        observed = bracket["first_observed"]
        try:
            observed["near"] = scene.nearest(np.asarray(observed["pose"]))
        except Exhausted:
            observed["near"] = None
        result["distance_queries"] = scene.calls
        result["witness"]["crossing"] = bracket
    return result


def replay_path(
    meshes,
    plan,
    source,
    joint,
    path,
    landmarks_mm,
    tolerance_mm=None,
    moving=None,
    allowed_rad=FULL,
):
    from .paths import recheck

    c = task(
        source,
        joint,
        tolerance_mm,
        landmarks_mm,
        allowed_rad=allowed_rad,
        moving=moving,
    )
    j = next(j for j in source["joints"] if j["name"] == joint)
    if not isinstance(path, list) or not 1 <= len(path) <= 512:
        raise ValueError("Supply 1 to 512 segments")
    result = recheck(meshes, group(plan, source, j, moving), c["origin_mm"], path)
    if result["status"] == "clear":
        result["error"] = metric(c, result["pose"])
        result["endpoint_exceeds"] = (
            None if tolerance_mm is None else result["error"]["lower_mm"] > tolerance_mm
        )
    return result
