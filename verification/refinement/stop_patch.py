"""Search small grounded stops against an observed excess-travel path.

Proposals are conservative about the requested sweep. A successful proposal
still needs a native rebuild, full assembly checks and a fresh bypass search.
"""

from collections import Counter
import numpy as np
import trimesh
from scipy.spatial import cKDTree

from synthesis.parameters import stock_allowance
from verification.analysis import current, read
from verification.finite_motion.coverage import PairPaths
from verification.finite_motion.paths import Exhausted, edge, transform
from verification.finite_motion.search import group
from verification.preflight import link_boxes
from verification.solids import solid, unit, overlap
from .constraint_analysis import apply_box
from ..range_witnesses import passed, travel

ZERO = np.zeros(3)


def motion(j, q):
    v = unit(j["axis"]) * q
    return edge(ZERO, v) if j["type"] == "prismatic" else edge(v, ZERO)


def pose(j, q):
    return transform(np.eye(4), np.asarray(j["origin_mm"]), motion(j, q), 1.0)


def samples(mesh, boxes):
    """Include face interiors so a flat wall is useful even without local vertices."""
    pts = np.vstack(
        [
            mesh.vertices,
            mesh.triangles_center,
            trimesh.sample.sample_surface(mesh, 4500, seed=19)[0],
        ]
    )
    mask = np.zeros(len(pts), bool)
    for a, b in boxes:
        mask |= np.all((pts >= a) & (pts <= b), axis=1)
    return pts[mask]


def boxes_for(j, sign, q, moving, grounded, boxes, wall):
    """Connect a leading moving surface to nearby fixed stock, outside its path."""
    fixed = samples(grounded, boxes)
    if not len(fixed):
        return []
    tree = cKDTree(fixed)
    pts = samples(moving.copy().apply_transform(pose(j, q)), boxes)
    if not len(pts):
        return []
    axis = unit(j["axis"])
    velocity = sign * (
        np.tile(axis, (len(pts), 1))
        if j["type"] == "prismatic"
        else np.cross(axis, pts - np.array(j["origin_mm"]))
    )
    _, nearest = tree.query(pts, k=min(8, len(fixed)))
    nearest = np.reshape(nearest, (len(pts), -1))
    options = {}
    for k in range(3):
        for direction in (-1, 1):
            ids = np.flatnonzero(
                direction * velocity[:, k] > 0.33 * np.linalg.norm(velocity, axis=1)
            )
            if not len(ids):
                continue
            p = np.repeat(pts[ids], nearest.shape[1], axis=0)
            a = fixed[nearest[ids].ravel()]
            lo = np.minimum(p, a) - wall * 0.65
            hi = np.maximum(p, a) + wall * 0.65
            if direction > 0:
                lo[:, k] = p[:, k]
                hi[:, k] = np.maximum(hi[:, k], p[:, k] + wall)
            else:
                hi[:, k] = p[:, k]
                lo[:, k] = np.minimum(lo[:, k], p[:, k] - wall)
            ok = np.zeros(len(p), bool)
            for start, end in boxes:
                ok |= np.all((lo >= start) & (hi <= end), axis=1)
            # A small local pad can bridge nearby surfaces. Leave large changes
            # to the designer instead of automatically growing long supports.
            ok &= np.max(hi - lo, axis=1) <= 8 * wall
            for i in np.flatnonzero(ok):
                size = float(np.prod(hi[i] - lo[i]))
                cell = (k, direction, *np.floor(p[i] / wall).astype(int))
                if cell not in options or size < options[cell][0]:
                    options[cell] = (size, lo[i], hi[i])
    return sorted(options.values(), key=lambda r: r[0])


def propose(work, joint, side, target, limit=2, budget=240):
    if side not in ("lower", "upper") or type(limit) != int or not 1 <= limit <= 6:
        raise ValueError("Supply lower or upper and 1..6 proposals")
    if type(budget) != int or not 1 <= budget <= 800:
        raise ValueError("Use a candidate budget of 1..800")
    meshes, plan, src = current(work)
    report = read(work / "report.json")
    row = travel(report)[joint]
    end = row.get(side) or {}
    if (
        not passed(report, "geometry")
        or row["coverage"] != "pass"
        or end.get("status") != "fail"
    ):
        raise ValueError(
            "Need valid geometry, full travel and an observed axial overshoot on this side"
        )
    j = next(j for j in src["joints"] if j["name"] == joint)
    moving = group(plan, src, j, None)
    if plan["parts"].get(target) != j["parent"] or target in moving:
        raise ValueError("Choose grounded stock assigned to the parent")
    boxes = link_boxes(read(work / "edit_region.json"), [j["parent"]])
    c = read(work / "constraints.json")
    wall = stock_allowance(c["fixed_plan"])
    gap = float(c["gap_mm"][0])
    tol = end["tolerance"]
    out = dict(
        joint=joint,
        side=side,
        target=target,
        proposals=[],
        tested=0,
        rejected={},
        scope="Small grounded pads only. Checks attachment, original swept clearance and overlap beyond the requested travel. Recompile to check actual contacts, edits, assembly, appearance and bypass.",
    )
    if tol <= 0:
        return dict(
            out,
            reason="No positive placement window. Exact endpoint contact needs a contact-aware design.",
        )
    sign = 1 if side == "upper" else -1
    limit_q = end["limit"]
    # Collide by the allowed outer edge. Prefer a contact in the middle of the margin.
    stop_pose = pose(j, limit_q + sign * tol)
    solids = {n: solid(m) for n, m in meshes.items()}
    requested = [pose(j, q) for q in j["limits"]]
    posed = [solids[n].transform(t[:3]) for n in sorted(moving) for t in requested]
    options = []
    for n in sorted(moving):
        for fraction in (0.55, 0.8):
            q = limit_q + sign * tol * fraction
            for size, lo, hi in boxes_for(
                j, sign, q, meshes[n], meshes[target], boxes, wall
            ):
                options.append((size, n, lo, hi))
    rejected = Counter()
    seen = set()
    from verification.solids import SurfaceDistances

    distances = SurfaceDistances()
    # Mix positions and sizes so near-duplicate pads do not exhaust the budget.
    ordered = sorted(options, key=lambda x: x[0])
    if len(ordered) > budget:
        ordered = [
            ordered[i] for i in np.linspace(0, len(ordered) - 1, budget, dtype=int)
        ]
    for _, n, lo, hi in ordered:
        token = tuple(np.round(np.r_[lo, hi], 5))
        if token in seen:
            continue
        seen.add(token)
        pad = trimesh.creation.box(hi - lo).apply_translation((hi + lo) / 2)
        b = solid(pad)
        if overlap(b, solids[target]) < 0.02 * wall**3:
            rejected["weak_or_missing_attachment"] += 1
            continue
        if overlap(b, solids[n].transform(stop_pose[:3])) <= 1e-7:
            rejected["missed_outer_limit"] += 1
            continue
        if any(overlap(b, v) > 1e-7 or distances.gap(b, v) < gap for v in posed):
            rejected["requested_endpoint"] += 1
            continue
        if any(
            overlap(b, s) > 1e-7 or distances.gap(b, s) < gap
            for k, s in solids.items()
            if k != target
        ):
            rejected["rest_gap"] += 1
            continue
        pair = PairPaths(
            {**{k: meshes[k] for k in moving}, "__pad": pad},
            moving,
            np.array(j["origin_mm"]),
            12000,
        )
        try:
            ok = all(
                pair.check(np.eye(4), motion(j, q), gap)["status"] == "clear"
                for q in (min(0.0, *j["limits"]), max(0.0, *j["limits"]))
                if q
            )
        except Exhausted:
            ok = False
        if not ok:
            rejected["sweep_unresolved_or_blocked"] += 1
            continue
        out["proposals"].append(
            dict(
                kind="add",
                part=target,
                box_mm=[lo.tolist(), hi.tolist()],
                moving=n,
                added_mm3=float(b.volume() - overlap(b, solids[target])),
            )
        )
        if len(out["proposals"]) >= limit:
            break
    out.update(tested=len(seen), rejected=dict(rejected))
    if not out["proposals"]:
        out["reason"] = (
            "No screened pad found. Keep the current design or consider another local mechanism."
        )
    return out


def edit(work, design, *, joint, side, target, index=0):
    if type(index) != int or not 0 <= index < 6:
        raise ValueError("Expected proposal index 0..5")
    result = propose(work, joint, side, target, limit=index + 1)
    if len(result["proposals"]) <= index:
        raise ValueError("No such screened proposal")
    patch = result["proposals"][index]
    return apply_box(design, patch), patch
