"""Combine independent predicates without confusing search exhaustion with proof."""

import math

import numpy as np

from .bounds import bound, discover
from .coverage import PairPaths, coverage, joint_data
from .paths import Exhausted, edge, recheck, transform
from .pose_error import FULL
from .retention import features, retention
from .search import search, task


def combined(states):
    states = list(states)
    return (
        "fail"
        if "fail" in states
        else "pass"
        if states and all(s == "pass" for s in states)
        else "unknown"
    )


def connectors_for(plan, joint, source):
    j, _, _ = joint_data(source, joint)
    owners = {j["parent"], j["child"]}
    parts = plan["parts"]
    # Include all adjacent hardware conservatively. The host can narrow the list.
    names = {x["part"] for x in plan.get("assembly", []) if "thread" in x}
    names.update(x["part"] for x in plan.get("pins", []))
    return [dict(part=n) for n in sorted(names) if parts[n] in owners]


def displaced_search(meshes, plan, source, args, connector, fraction, budget):
    """Move a screw independently, hold it in the new pose, then seek child deviation."""
    part = connector["part"]
    p, z, lead, turns, hand = features(plan, part, connector)
    if not lead or not 0 < fraction <= 1:
        raise ValueError("Supply a threaded part and a release fraction in (0,1]")
    step = edge(z * hand * math.tau * turns * fraction, z * lead * turns * fraction)
    check = PairPaths(meshes, [part], p, budget)
    out = dict(
        part=part,
        origin_mm=p.tolist(),
        release=step,
        unwind_turns=turns * fraction,
        status="unknown",
    )
    try:
        proof = check.check(np.eye(4), step)
    except Exhausted:
        return dict(out, reason="release_budget")
    if proof["status"] != "clear":
        return dict(out, release_check=proof)
    pose = transform(np.eye(4), p, step)
    moved = dict(meshes)
    moved[part] = meshes[part].copy().apply_transform(pose)
    moving = sorted(set(args["moving"]) - {part})
    if not moving:
        return dict(out, reason="empty_child_group")
    report = search(moved, plan, source, **dict(args, moving=moving, budget=budget))
    if report["status"] == "fail":
        replay = recheck(
            moved, moving, report["contract"]["origin_mm"], report["witness"]["path"]
        )
        out["child_replay"] = replay
        if replay["status"] == "clear":
            out["status"] = "fail"
    return dict(out, release_check=proof, search=report)


def physical(
    meshes,
    plan,
    source,
    joint,
    landmarks_mm,
    tolerance_mm=None,
    moving=None,
    required_rad=None,
    allowed_rad=FULL,
    tracking_mm=0.0,
    budget=16000,
    attempts=180,
    seed=0,
    guided=True,
    traversal=None,
    enclosure=None,
    connectors=None,
    release_fractions=(),
    operation_profile=None,
):
    args = dict(
        joint=joint,
        landmarks_mm=landmarks_mm,
        tolerance_mm=tolerance_mm,
        moving=moving,
        required_rad=required_rad,
        allowed_rad=allowed_rad,
        tracking_mm=tracking_mm,
        budget=budget,
        attempts=attempts,
        seed=seed,
        guided=guided,
    )
    task(source, **args)
    cov = coverage(
        meshes,
        plan,
        source,
        joint,
        moving,
        required_rad,
        tracking_mm,
        **(traversal or {}),
    )
    lower = search(meshes, plan, source, **args)
    args["moving"] = lower["contract"]["moving"]
    upper = dict(
        status="unknown", global_upper_mm=None, reason="no_enclosure_specified"
    )
    auto_bound = enclosure is None and not lower["rest_issues"]
    if auto_bound:
        enclosure = discover(
            meshes,
            args["moving"],
            lower["contract"]["origin_mm"],
            lower["contract"]["axis"],
        )
        if enclosure:
            enclosure.update(cells=9, refine=0, budget=2500)
    if enclosure:
        try:
            upper = bound(
                meshes,
                plan,
                source,
                joint,
                landmarks_mm,
                tolerance_mm,
                moving=args["moving"],
                allowed_rad=allowed_rad,
                **enclosure,
            )
        except (ValueError, TypeError, KeyError) as exc:
            upper = dict(
                status="unknown",
                global_upper_mm=None,
                reason="invalid_enclosure",
                detail=str(exc),
            )
    if auto_bound and upper["status"] != "pass":
        # Try a joint enclosure when individual ball centers can escape along the bore.
        alternative = bound(
            meshes, plan, source, joint, landmarks_mm, tolerance_mm,
            moving=args["moving"], allowed_rad=allowed_rad, method="auto",
        )
        old_u, new_u = upper["global_upper_mm"], alternative["global_upper_mm"]
        if new_u is not None and (old_u is None or new_u < old_u):
            upper = dict(alternative, previous_attempt=upper)
            enclosure = dict(method="auto")
        else:
            upper["first_exit_attempt"] = alternative
    L, U = lower["lower_bound_mm"], upper["global_upper_mm"]
    inconsistent = U is not None and L > U + 2e-6
    play = (
        "unknown"
        if inconsistent
        else "fail"
        if lower["status"] == "fail"
        else upper["status"]
    )
    if tolerance_mm is None and not inconsistent and (lower.get("witness") or U is not None):
        play = "measured"
    auto = connectors is None
    connectors = connectors_for(plan, joint, source) if auto else connectors
    if not isinstance(connectors, list) or len(release_fractions) > 8:
        raise ValueError("Expected connector list and up to eight release fractions")
    checks = []
    coupled = []
    for spec in connectors:
        checks.append(
            retention(
                meshes,
                plan,
                source,
                operating=cov,
                operation_profile=operation_profile,
                **spec,
            )
        )
        if spec.get("mode", "free") == "free" and any(
            x["part"] == spec["part"] and "thread" in x
            for x in plan.get("assembly", [])
        ):
            for fraction in release_fractions:
                coupled.append(
                    displaced_search(
                        meshes, plan, source, args, spec, float(fraction), budget
                    )
                )
    keep = combined(r["status"] for r in checks)
    for row in coupled:
        row.update(
            scope="Sensitivity after imposed partial removal. No operating cause established.",
            diagnostic_only=True,
        )
    # A fixed-hardware upper bound cannot certify the freely moving assembly.
    free = any(c.get("mode", "free") == "free" for c in connectors)
    system_play = "fail" if play == "fail" else "unknown" if free else play
    return dict(
        stage="physical",
        joint=joint,
        status=combined([cov["status"], keep] + ([] if system_play == "measured" else [system_play])),
        coverage=cov,
        search=lower,
        enclosure_spec=enclosure,
        enclosure=upper,
        connector_selection="adjacent owners" if auto else "explicit",
        imposed_release_sensitivity=coupled,
        disassembly=[r["disassembly"] for r in checks],
        retention=checks,
        retention_status=keep,
        fixed_group_play=dict(
            status=play,
            lower_mm=L,
            upper_mm=None if inconsistent else U,
            inconsistent=inconsistent,
        ),
        system_play=system_play,
        lower_bound_mm=L,
        scope="Operating coverage, fixed-group numerical bracket and passive connector evidence. No joint upper bound across free hardware.",
    )
