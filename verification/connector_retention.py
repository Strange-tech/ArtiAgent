"""Axial probes and finite escape paths.

The path checker also supports assembly planning. A blocked straight pull only
rules out that translation. Use retention for passive escape under the specified
operation and disassembly for intentional removal.
"""

import numpy as np
import trimesh

from .finite_motion.retention import disassembly as disassembly
from .finite_motion.retention import retention as retention
from .solids import path_check, unit


def withdraw(name, direction, others, solids, distances=None):
    """Move past every obstacle's bounding box along a straight ray."""
    axis = unit(direction)
    a = solids[name]

    def corners(m):
        return trimesh.bounds.corners(np.asarray(m.bounding_box()).reshape(2, 3))

    distance = (
        max(
            [0.0]
            + [
                float(np.max(corners(solids[b]) @ axis) - np.min(corners(a) @ axis))
                for b in others
            ]
        )
        + 1
    )
    unknown = None
    for b in others:
        state, t = path_check(
            a,
            solids[b],
            lambda s: trimesh.transformations.translation_matrix(axis * distance * s),
            distance,
            motion_key=["linear", axis.tolist(), distance],
            distances=distances,
        )
        event = {
            "state": state,
            "obstacle": b,
            "travel_mm": None if t is None else t * distance,
        }
        if state == "blocked":
            return event
        if state == "unknown":
            unknown = event
    return unknown or {"state": "clear", "distance_mm": distance}


def axial_checks(plan, solids, distances):
    checks = []

    def add(stage, status, **details):
        checks.append(dict(stage=stage, status=status, **details))

    for pin in plan.get("pins", []):
        name = pin["part"]
        for sign in (-1, 1):
            axis = unit(pin["axis"]) * sign
            result = withdraw(
                name, axis, sorted(set(solids) - {name}), solids, distances
            )
            add(
                "axial_escape",
                {"clear": "fail", "blocked": "pass", "unknown": "unknown"}[
                    result["state"]
                ],
                part=name,
                direction=axis.tolist(),
                **result,
            )
    # The compiler resolves operational retention per joint after it has both
    # an independent hardware inventory and the requested operating evidence.
    return checks
