"""Replay finite C1 paths on actual candidate solids with declared link ownership.

This diagnostic cannot replace an independent search. In particular a connector
may move relative to its declared link, and removing stock can open new paths.
"""

from itertools import product

import numpy as np
from scipy.spatial.transform import Rotation

from .path_probe import checked, sweep
from .solids import SurfaceDistances, solid


def landmark_bound(meshes, moving, frame, path, slide):
    """Distance from one moved vertex to its entire ideal line/circle.

    Every admissible common joint coordinate lies on that orbit for the same
    material point. Ignoring travel limits weakens the bound safely.
    """
    rot = Rotation.from_rotvec(np.deg2rad(path["rotation_deg"])).as_matrix()
    best = None
    for name in moving:
        world = np.asarray(meshes[name].vertices)
        p = (world - frame[:3, 3]) @ frame[:3, :3]
        q = p @ rot.T + path["translation_mm"]
        if slide:
            distance = np.linalg.norm((p - q)[:, :2], axis=1)
        else:
            dr = np.linalg.norm(p[:, :2], axis=1) - np.linalg.norm(q[:, :2], axis=1)
            distance = np.hypot(dr, p[:, 2] - q[:, 2])
        i = int(np.argmax(distance))
        if best is None or distance[i] > best["lower_bound_mm"]:
            best = dict(
                part=name,
                vertex=i,
                rest_world_mm=world[i].tolist(),
                moved_world_mm=(frame[:3, :3] @ q[i] + frame[:3, 3]).tolist(),
                lower_bound_mm=float(distance[i]),
            )
    return best


def replay(meshes, owners, analysis):
    if set(meshes) != set(owners):
        return dict(state="unknown", reason="Need every declared part", joints=[])
    solids = {k: solid(v) for k, v in meshes.items()}
    out = dict(
        state="diagnostic",
        joints=[],
        verified=False,
        scope="Rigid declared ownership at rest. A surviving off-target path is a possible lead for refinement at probe scale. Overtravel matters only if stops are required. Blocked excludes this path only. Landmark bounds measure distance to the full ideal orbit of the same vertex, ignoring limits. Check new escapes, connector motion and travel independently.",
    )
    for j in analysis["joints"]:
        m = j.get("motion", {})
        row = dict(joint=j["joint"], state="unknown", paths=[])
        out["joints"].append(row)
        if m.get("state") != "screened":
            row["reason"] = "No usable source paths"
            continue
        moving = [p for p, k in owners.items() if k in m["moving"]]
        fixed = [p for p, k in owners.items() if k in m["stationary"]]
        pairs = list(product(moving, fixed))
        if not pairs or len(moving) + len(fixed) != len(owners):
            row["reason"] = "Unresolved source link partition"
            continue
        matrix = np.linalg.inv(j["local_to_world"])[:3]
        bodies = {k: checked(v.transform(matrix)) for k, v in solids.items()}
        if any(checked(bodies[a] ^ bodies[b]).volume() > 1e-7 for a, b in pairs):
            row["reason"] = (
                "Resolve rest intersections before interpreting blocked paths"
            )
            continue
        distances = SurfaceDistances()
        for p in m["paths"]:
            if p["state"] != "clear" or p["role"] == "requested":
                continue
            path = {k: p[k] for k in ("id", "role", "translation_mm", "rotation_deg")}
            test = sweep(bodies, pairs, distances, path, budget=64)
            if test["state"] == "clear" and test["role"] == "off_target":
                test["landmark"] = landmark_bound(
                    meshes,
                    moving,
                    np.asarray(j["local_to_world"]),
                    test,
                    j["joint_type"] == "prismatic",
                )
            row["paths"].append(test)
        row["state"] = "replayed" if row["paths"] else "no_source_witness"
    return out


def feedback(result):
    rows = []
    for j in result.get("joints", []):
        rows.append(
            dict(
                joint=j["joint"],
                state=j["state"],
                reason=j.get("reason"),
                surviving=[
                    p["id"]
                    for p in j["paths"]
                    if p["state"] == "clear" and p["role"] == "off_target"
                ],
                counterexamples=[
                    dict(path=p["id"], landmark=p["landmark"])
                    for p in j["paths"]
                    if "landmark" in p
                ],
                overtravel=[
                    p["id"]
                    for p in j["paths"]
                    if p["state"] == "clear" and p["role"] == "extends_beyond_limits"
                ],
                blocked=[p["id"] for p in j["paths"] if p["state"] == "blocked"],
                unknown=[p["id"] for p in j["paths"] if p["state"] == "unknown"],
            )
        )
    return dict(
        state=result["state"],
        scope=result.get("scope"),
        reason=result.get("reason"),
        joints=rows,
    )
