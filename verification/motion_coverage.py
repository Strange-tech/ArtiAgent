"""Check a prescribed single joint sweep with other joints at rest."""

import numpy as np
import trimesh

from .finite_motion.coverage import coverage as coverage
from .solids import path_check, unit
from .finite_motion.search import group


def check_motion(meshes, owners, source, solids, distances, *, progress=None):
    checks = []

    def add(stage, status, **details):
        checks.append(dict(stage=stage, status=status, **details))

    joints = source["joints"]
    for j in joints:
        if j["type"] == "fixed":
            continue
        if progress:
            progress("motion/" + j["name"])
        # Imported joints need not be listed in parent-first order.
        moving = group({"parts": owners}, source, j, None)
        axis, pivot = unit(j["axis"]), np.asarray(j["origin_mm"])
        lo, hi = j["limits"]
        findings = []
        sweeps = []
        for a in sorted(moving):
            if j["type"] == "prismatic":
                speed = hi - lo

                def move(t, axis=axis, lo=lo, hi=hi):
                    return trimesh.transformations.translation_matrix(
                        axis * (lo + t * (hi - lo))
                    )
            else:
                speed = (hi - lo) * float(
                    np.linalg.norm(meshes[a].vertices - pivot, axis=1).max()
                )

                def move(t, axis=axis, pivot=pivot, lo=lo, hi=hi):
                    mat = trimesh.transformations.rotation_matrix(
                        lo + t * (hi - lo), axis, pivot
                    )
                    return mat

            for b in sorted(set(solids) - moving):

                def sweep(a=a, b=b, move=move, speed=speed):
                    trace = {}
                    state, t = path_check(
                        solids[a],
                        solids[b],
                        move,
                        speed,
                        distances=distances,
                        extensions=((16, 4096), (18, 16384), (20, 65536)),
                        trace=trace,
                    )
                    return state, t, trace

                state, t, trace = distances.reuse(
                    "adaptive_sweep", solids[a], solids[b], [j, speed], sweep
                )
                sweeps.append(dict(parts=[a, b], state=state, **trace))
                if state != "clear":
                    findings.append(
                        {
                            "parts": [a, b],
                            "state": state,
                            **trace,
                            "position": None if t is None else lo + t * (hi - lo),
                        }
                    )
        status = (
            "fail"
            if any(f["state"] == "blocked" for f in findings)
            else ("unknown" if findings else "pass")
        )
        add(
            "motion",
            status,
            joint=j["name"],
            limits=[lo, hi],
            findings=findings,
            sweeps=sweeps,
            scope="One prescribed joint at a time, other joints at rest",
        )
    if not any(j["type"] != "fixed" for j in joints):
        add("motion", "unknown", reason="No movable source joint")

    return checks
