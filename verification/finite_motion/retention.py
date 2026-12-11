"""Separate commanded removal from operation-induced loss of engagement."""

import math

import numpy as np

from ..solids import unit
from .coverage import ZERO, PairPaths, joint_data
from .paths import Exhausted, edge, transform, vec


def projected(mesh, p, z):
    h = (mesh.vertices - p) @ z
    return [float(h.min()), float(h.max())]


def overlap_length(a, b, d):
    return max(0.0, min(a[1] + d, b[1]) - max(a[0] + d, b[0]))


def loss_distance(spec, lead):
    """Bands in the outward coordinate, relative to the seated pivot.
    Translation increases that coordinate. Overlap is piecewise linear.
    """
    events = []
    if "bands_mm" in spec:
        a, b = np.asarray(spec["bands_mm"], float)
        minimum = float(spec["min_overlap_mm"])
        if (
            a.shape != (2,)
            or b.shape != (2,)
            or not np.isfinite([a, b]).all()
            or not 0 < minimum < math.inf
            or min(a[1] - a[0], b[1] - b[0]) <= 0
        ):
            raise ValueError(
                "Supply two increasing bands and a positive engagement minimum"
            )
        events.append(
            (
                0.0
                if overlap_length(a, b, 0) < minimum
                else float(b[1] - a[0] - minimum),
                "axial_engagement",
            )
        )
    if "max_unwind_turns" in spec:
        turns = float(spec["max_unwind_turns"])
        if not lead or not 0 <= turns < math.inf:
            raise ValueError("A winding limit requires a thread and nonnegative turns")
        events.append((turns * lead, "winding"))
    if "max_withdrawal_mm" in spec:
        d = float(spec["max_withdrawal_mm"])
        if not 0 <= d < math.inf:
            raise ValueError("Invalid withdrawal limit")
        events.append((d, "withdrawal"))
    return min(events) if events else (math.inf, None)


def features(plan, part, spec):
    step = next((s for s in plan.get("assembly", []) if s["part"] == part), {})
    thread = step.get("thread")
    if thread:
        z = -unit(step["insert"])
        p = vec(thread["origin_mm"])
        lead, turns = float(thread["lead_mm"]), float(thread["turns"])
        if (
            thread["hand"] not in ("right", "left")
            or not 0 < lead < math.inf
            or not 0 < turns < math.inf
        ):
            raise ValueError("Invalid helical installation")
        return p, z, lead, turns, 1 if thread["hand"] == "right" else -1
    pin = next((s for s in plan.get("pins", []) if s["part"] == part), {})
    axis = spec.get("outward", pin.get("axis"))
    if axis is None:
        raise ValueError("Specify outward for a non-threaded connector")
    return vec(spec.get("origin_mm", ZERO)), unit(axis), 0.0, 0.0, 0


def operating_states(meshes, source, coverage, max_states):
    yield meshes, [], np.eye(4), set()
    if not coverage or coverage["status"] != "pass" or not max_states:
        return
    _, p, _ = joint_data(source, coverage["joint"])
    path = coverage["path"]
    ids = set(
        np.linspace(
            max(0, coverage["approach_segments"] - 1),
            len(path) - 1,
            max_states,
            dtype=int,
        )
    )
    moving = set(coverage["moving"])
    pose = np.eye(4)
    for i, e in enumerate(path):
        pose = transform(pose, p, e["step"])
        if i in ids:
            yield (
                {
                    n: m.copy().apply_transform(pose) if n in moving else m
                    for n, m in meshes.items()
                },
                [x["step"] for x in path[: i + 1]],
                pose,
                moving,
            )


def disassembly(
    meshes,
    plan,
    source,
    part,
    budget=100000,
    operating=None,
    max_states=2,
    origin_mm=None,
    outward=None,
):
    """Drive the connector deliberately. Only full separation counts here."""
    spec = {
        k: v
        for k, v in dict(origin_mm=origin_mm, outward=outward).items()
        if v is not None
    }
    if (
        part not in meshes
        or len(meshes) < 2
        or type(budget) != int
        or not 1 <= budget <= 1000000
        or type(max_states) != int
        or not 0 <= max_states <= 16
    ):
        raise ValueError("Invalid connector or budget")
    p, z, lead, turns, hand = features(plan, part, spec)
    out = dict(
        stage="disassembly",
        part=part,
        status="unknown",
        attempts=[],
        distance_queries=0,
        scope="Deliberate removal on prescribed paths. Tool access and required torque untested.",
    )
    for bodies, prefix, pose, moving in operating_states(
        meshes, source, operating, max_states
    ):
        origin = pose[:3, :3] @ p + pose[:3, 3] if part in moving else p
        axis = pose[:3, :3] @ z if part in moving else z
        checker = PairPaths(bodies, [part], origin, budget - out["distance_queries"])
        if checker.scene.issues:
            return dict(out, reason="invalid_rest", rest_issues=checker.scene.issues)
        for sign in [1] if lead else [1, -1]:
            direction = sign * axis
            # Clearing the outermost projection proves separation from every other part.
            far = (
                max(
                    projected(m, origin, direction)[1]
                    for n, m in bodies.items()
                    if n != part
                )
                - projected(bodies[part], origin, direction)[0]
            )
            far = max(0.0, far)
            helix = lead * turns
            stop = max(helix, far + 1e-4)
            steps = []
            if helix:
                steps.append(edge(axis * hand * math.tau * helix / lead, axis * helix))
            if stop > helix:
                steps.append(edge(ZERO, direction * (stop - helix)))
            record = dict(
                approach=prefix,
                approach_moving=sorted(moving),
                approach_joint=operating.get("joint") if prefix else None,
                origin_mm=origin.tolist(),
                outward=direction.tolist(),
                path=steps,
                checks=[],
                status="unknown",
            )
            out["attempts"].append(record)
            current = np.eye(4)
            before = checker.calls
            try:
                for e in steps:
                    check = checker.check(current, e)
                    record["checks"].append(check)
                    if check["status"] != "clear":
                        break
                    current = transform(current, origin, e)
                else:
                    record.update(
                        status="clear",
                        endpoint="complete_separation",
                        observed_withdrawal_mm=stop,
                        unwind_turns=helix / lead if lead else 0.0,
                    )
                    out.update(
                        status="pass", reason="removal_path_found", witness=record
                    )
                    return out
            except Exhausted:
                out.update(reason="distance_budget")
                return out
            finally:
                out["distance_queries"] += checker.calls - before
    return dict(out, reason="no_checked_removal")


def retention(
    meshes,
    plan,
    source,
    part,
    mode="free",
    budget=100000,
    operating=None,
    max_states=2,
    operation_profile=None,
    **spec,
):
    """Operational loss requires an admissible cause. Removal is separate evidence."""
    from .operation import gravity_trial, profile

    allowed = {
        "bands_mm",
        "min_overlap_mm",
        "max_unwind_turns",
        "max_withdrawal_mm",
        "origin_mm",
        "outward",
        "capture",
    }
    if (
        set(spec) - allowed
        or ("min_overlap_mm" in spec) != ("bands_mm" in spec)
        or mode not in ("free", "locked")
    ):
        raise ValueError("Invalid connector mode or engagement specification")
    p, z, lead, turns, hand = features(plan, part, spec)
    loss_distance(spec, lead)
    config = profile(operation_profile)
    removal = disassembly(
        meshes,
        plan,
        source,
        part,
        budget,
        operating,
        max_states,
        spec.get("origin_mm"),
        spec.get("outward"),
    )
    out = dict(
        stage="retention_path",
        part=part,
        status="unknown",
        mode=mode,
        criteria=spec,
        disassembly=removal,
        operation_profile=config,
        gravity_trials=[],
        evidence="unresolved",
        scope="Seated, initially stationary passive connector. Other bodies held during each dwell. Deliberate release cannot refute operational retention.",
    )
    if removal.get("reason") == "invalid_rest":
        return dict(out, reason="invalid_rest")
    if "bands_mm" in spec:
        initial = overlap_length(*spec["bands_mm"], 0.0)
        if initial < spec["min_overlap_mm"]:
            return dict(
                out,
                status="fail",
                reason="initial_engagement",
                evidence="violation",
                witness=dict(
                    path=[], remaining_overlap_mm=initial, operation="initial_state"
                ),
            )
    if mode == "locked":
        return dict(out, reason="external_lock_assumed")
    if spec.get("capture"):
        from .bounds import capture

        out["capture"] = capture(meshes, part, **spec["capture"])
        if (
            out["capture"]["status"] == "pass"
            and not operating
            and not lead
            and set(spec) <= {"capture", "outward", "origin_mm"}
            and not config.get("cycle")
        ):
            return dict(
                out,
                status="pass",
                reason="fixed_obstacles_capture_point_only",
                evidence="bounded",
            )
    if not config:
        return dict(out, reason="no_operation_profile")
    for g in config["gravity_m_s2"]:
        trial = gravity_trial(meshes, part, p, z, spec, g, config["hold_s"], budget)
        out["gravity_trials"].append(trial)
        if trial["status"] == "fail" and "witness" not in out:
            out.update(
                status="fail", reason=trial["loss"], witness=trial, evidence="violation"
            )
    if config.get("cycle"):
        from ..physics.passive import screen

        try:
            out["cycles"] = screen(
                meshes, plan, source, part, p, z, hand, operating, config, spec
            )
        except (RuntimeError, ValueError, ImportError, OSError) as exc:
            out["cycles"] = dict(status="unknown", reason=str(exc))
    trials = out.get("cycles", {}).get("trials", []) + out.get("cycles", {}).get(
        "controls", []
    )
    if trials:
        out["screen_outcome"] = (
            "candidate_loss"
            if any(t.get("first_crossing") for t in trials)
            else "inconclusive"
            if any(t["outcome"] == "inconclusive" for t in trials)
            else "no_sampled_crossing"
            if all(t["outcome"] == "no_sampled_crossing" for t in trials)
            else "diagnostics_only"
        )
    out.setdefault("reason", "operational_loss_not_excluded")
    return out
