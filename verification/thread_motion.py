"""Rigid, single-axis screw assembly. No contact forces or friction model."""

import math
import numpy as np
import trimesh

from .solids import intersection_state


def screw_path(step, vertices):
    """Reverse installation from the exact seated mesh pose, including thread phase."""
    spec = step["thread"]
    axis = np.asarray(step["insert"], dtype=float)
    origin = np.asarray(spec["origin_mm"], dtype=float)
    lead, turns = float(spec["lead_mm"]), float(spec["turns"])
    hand = spec["hand"]
    if (
        axis.shape != (3,)
        or origin.shape != (3,)
        or not np.isfinite([axis, origin]).all()
        or not 0 < np.linalg.norm(axis) < math.inf
        or hand not in ("right", "left")
        or not 0 < lead < math.inf
        or not 0 < turns < math.inf
        or not math.isfinite(lead * turns)
    ):
        raise ValueError(
            "Expected finite screw origin, axis, positive lead/turns and right or left hand"
        )
    axis = axis / np.linalg.norm(axis)
    travel = lead * turns
    angle = (-1 if hand == "right" else 1) * math.tau * turns
    radius = np.linalg.norm(np.cross(vertices - origin, axis), axis=1).max()
    speed = math.hypot(travel, radius * angle)
    if not math.isfinite(speed):
        raise ValueError("Nonfinite screw path bound")

    def pose(t):
        m = trimesh.transformations.rotation_matrix(angle * t, axis, origin)
        m[:3, 3] -= axis * travel * t
        return m

    return axis, pose, speed


def refine_pull(pull, screw, receiver, direction, lead):
    """A single strict overlap refutes straight withdrawal. Misses stay unknown.

    The long bounding-box ray can exhaust subdivision without resolving a
    narrow threaded contact. Probe fractions of one lead near the seat. Never
    label the sample the first collision, and never infer clearance from samples.
    """
    if pull["state"] != "unknown" or not np.isfinite(lead) or lead <= 0:
        return pull
    from .solids import unit

    axis = unit(direction)
    start = screw ^ receiver
    if intersection_state(start) not in {"clear", "contact"}:
        return pull
    for fraction in (0.5, 0.25, 0.75, 0.125, 0.375, 0.625, 0.875):
        travel = float(fraction * lead)
        moved = screw.translate((travel * axis).tolist())
        hit = moved ^ receiver
        volume = float(hit.volume())
        if hit.status().name == "NoError" and np.isfinite(volume) and volume > 1e-7:
            return dict(
                pull,
                state="blocked",
                travel_mm=travel,
                original_withdrawal=pull,
                overlap_mm3=volume,
                witness="positive overlap at sampled axial displacement",
                first_contact=False,
            )
    return pull


def check_thread(step, installed, owners, meshes, solids, distances):
    from .solids import path_check
    from .connector_retention import withdraw

    name = step["part"]
    receiver = step["thread"]["receiver"]
    if receiver not in installed:
        raise ValueError(f"{name}: install the threaded receiver first")
    if owners[name] != owners[receiver]:
        raise ValueError(f"{name}: seated screw should follow its threaded receiver")
    axis, pose, speed = screw_path(step, meshes[name].vertices)
    results = []
    for obstacle in installed:
        state, t = path_check(
            solids[name],
            solids[obstacle],
            pose,
            speed,
            depth=17,
            distances=distances,
            budget=16384,
            motion_key=["helix", step],
        )
        if state != "clear":
            results.append(dict(obstacle=obstacle, state=state, reverse_fraction=t))
    # A short declared helix must still reach a pose from which straight removal
    # is clear. Check the approach against every installed part, including the nut.
    released = dict(solids)
    released[name] = solids[name].transform(pose(1)[:3])
    from .routes import approach as check_access

    approach = check_access(step, -axis, installed, released, distances)
    states = [approach["state"]] + [r["state"] for r in results]
    status = (
        "fail" if "blocked" in states else "unknown" if "unknown" in states else "pass"
    )
    yield dict(
        stage="assembly",
        status=status,
        part=name,
        insertion=step["insert"],
        thread=step["thread"],
        helical_findings=results,
        straight_approach=approach.get("direct", approach)
        if "route" not in approach or "direct" in approach
        else None,
        approach=approach,
    )
    # Reject a loose cylinder passing through an oversized bore. Blocking a
    # straight pull is only evidence of interference, never proof of load capacity.
    pull = withdraw(name, -axis, [receiver], solids, distances)
    pull = refine_pull(
        pull, solids[name], solids[receiver], -axis, step["thread"]["lead_mm"]
    )
    yield dict(
        stage="thread_pull",
        part=name,
        receiver=receiver,
        status={"clear": "fail", "blocked": "pass", "unknown": "unknown"}[
            pull["state"]
        ],
        scope="Straight extraction without rotation against receiver only",
        **pull,
    )
    yield dict(
        stage="thread_fit",
        status="unknown",
        part=name,
        reason="Actual engaged flanks, torque, loosening, wear, printed fit and stripping strength unverified",
    )
