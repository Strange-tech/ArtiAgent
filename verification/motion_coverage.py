"""Check shared operating paths and any remaining independent joint sweeps."""

import numpy as np
import trimesh

from .finite_motion.coverage import coverage as coverage
from .solids import path_check, unit
from .endpoint_contact import translation_contact
from .rotation_contact import rotation_contact
from .finite_motion.search import group
from .dof import MULTI, check_joint, validate_stages


def check_motion(meshes, owners, source, solids, distances, *, progress=None, subdivisions=2,
                 joint_stages=None, mechanisms=()):
    from .mechanism import joint_index, operating_paths
    checks = []
    if joint_stages is not None:
        validate_stages(dict(parts=owners, joint_stages=joint_stages), source)

    def add(stage, status, **details):
        checks.append(dict(stage=stage, status=status, **details))

    index = joint_index(mechanisms)
    paths = operating_paths(meshes, dict(parts=owners, joint_stages=joint_stages or {}),
                            source, mechanisms, progress)
    checks.extend(paths)
    results = {r["mechanism"]:r for r in paths}
    joints = source["joints"]
    for j in joints:
        if j["type"] == "fixed":
            continue
        if j["name"] in index:
            loop = index[j["name"]]
            path = results[loop["name"]]
            add("motion", path["status"], joint=j["name"], limits=j["limits"],
                mechanism=loop["name"], driver=loop["driver"],
                role="driver" if j["name"] == loop["driver"] else "follower",
                reason=path.get("reason", "Shared prescribed path: " + path["status"]),
                findings=path["findings"][:3], sweeps=[],
                scope="Shared operating path; no isolated drive assumed")
            continue
        if progress:
            progress("motion/" + j["name"])
        if j["type"] in MULTI:
            checks.append(check_joint(meshes, owners, source, solids, distances, j,
                                      subdivisions=subdivisions, stages=(joint_stages or {}).get(j["name"])))
            continue
        if j["type"] not in ("revolute", "continuous", "prismatic"):
            raise ValueError(f"Unsupported joint type {j['type']}")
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
                    if state == "unknown":
                        if j["type"] == "prismatic":
                            proof = translation_contact(solids[a], solids[b], axis * lo, axis * hi)
                        else:
                            proof = rotation_contact(
                                solids[a], solids[b], axis, pivot, lo, hi, distances
                            )
                        trace["contact_evidence"] = proof
                        if proof["status"] in {"blocked", "clear"}:
                            trace["initial_reason"] = trace.pop("reason", None)
                            state, t = proof["status"], proof.get("fraction")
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
        add("motion", "not_applicable" if joints else "unknown", reason="No movable source joint")

    return checks
