"""Pair a replayable unintended-motion lower bound with an independent enclosure.

Keep motion grouping, landmarks and target arc identical. Conflicting bounds
suppress the upper certificate. Exhausted searches leave unresolved cases.
"""

from .finite_motion.bounds import bound
from .finite_motion.search import replay_path as replay_path
from .finite_motion.search import search as search


def enclose_searches(rows, meshes, plan, source, progress=None):
    # Keep the raw search status, tests and permitted arc unchanged.
    for row in rows:
        if row.get("stage") != "search" or "contract" not in row:
            continue
        c = row["contract"]
        args = {
            k: c[k]
            for k in (
                "joint",
                "moving",
                "landmarks_mm",
                "tolerance_mm",
                "allowed_rad",
            )
        }
        try:
            if progress:
                progress("enclosure/" + c["joint"])
            proof = bound(meshes, plan, source, **args)
            L, U = row.get("lower_bound_mm"), proof["global_upper_mm"]
            conflict = L is not None and U is not None and L > U
            state = (
                "unknown"
                if conflict
                else ("fail" if row["status"] == "fail" else proof["status"])
            )
            row["fixed_group_bracket"] = dict(
                status=state,
                lower_mm=L,
                upper_mm=None if conflict else U,
                inconsistent=conflict,
                required_rad=c["required_rad"],
                allowed_rad=c["allowed_rad"],
                enclosure=proof,
            )
        except (ValueError, KeyError, TypeError, RuntimeError) as exc:
            row["fixed_group_bracket"] = dict(
                status="fail" if row["status"] == "fail" else "unknown",
                lower_mm=row.get("lower_bound_mm"),
                upper_mm=None,
                error=str(exc),
            )
