"""Host-owned edits inferred from protected collision witnesses and fixed contacts."""

import copy
import json

import manifold3d as md
import numpy as np
import trimesh

from modeling.export import save
from verification.preflight import link_body, link_region, screen
from verification.solids import overlap


def mesh(body):
    m = body.to_mesh64()
    return trimesh.Trimesh(m.vert_properties[:, :3], m.tri_verts, process=False)


def bridge(a, b, others, origin, width):
    """Find a short overlapping material bridge near opposing surfaces."""
    x, y = mesh(a), mesh(b)
    pairs = []
    for left, right in ((x, y), (y, x)):
        v = left.vertices
        idx = np.unique(
            np.r_[
                np.argsort(np.linalg.norm(v - origin, axis=1))[:64],
                np.linspace(0, len(v) - 1, min(96, len(v)), dtype=int),
            ]
        )
        for chunk in np.array_split(v[idx], max(1, len(idx) // 6)):
            pts, dist, _ = trimesh.proximity.closest_point_naive(right, chunk)
            for p, q, d in zip(chunk, pts, dist):
                if d <= 2 * width:
                    pairs.append(
                        (float(d), float(np.linalg.norm((p + q) / 2 - origin)), p, q)
                    )
    candidates = sorted(pairs, key=lambda x: x[:2])[:64]
    # When a line is the entire contact, bridging only one end leaves
    # a non-manifold shared edge. Span all sampled coincident endpoints.
    contacts = np.asarray([p for dist, _, p, q in pairs if dist <= 1e-6])
    if (
        len(contacts) > 1
        and np.linalg.matrix_rank(contacts - contacts[0], tol=1e-6) == 1
    ):
        candidates = [(0.0, 0.0, contacts.min(axis=0), contacts.max(axis=0))]
    for _, __, p, q in candidates:
        lo = np.minimum(p, q) - width / 2
        hi = np.maximum(p, q) + width / 2
        box = md.Manifold.cube(hi - lo).translate(lo)
        if min(overlap(box, a), overlap(box, b)) < 0.01 * width**3:
            continue
        if any(overlap(box, c) > 1e-7 for c in others):
            continue
        return [lo.tolist(), hi.tolist()]
    return None


def adapt(work, *, padding_mm=0.8, max_fraction=0.30, rounds=12, bridge_mm=5.0):
    if not (
        0 < padding_mm <= 5
        and 0 < max_fraction <= 0.5
        and type(rounds) == int
        and 1 <= rounds <= 32
        and 1 <= bridge_mm <= 12
    ):
        raise ValueError("Invalid host region policy")
    read = lambda name: json.loads((work / name).read_text())
    original = read("edit_region.json")
    if (work / "original_region.json").exists():
        raise ValueError("Adapt only once before freezing")
    save(work / "original_region.json", original)
    region = copy.deepcopy(original)
    boxes = region.setdefault("link_boxes_mm", {})
    src = read("source.json")
    initial = screen(work)
    bodies = {
        k: link_body(work, v)
        for k, v in src["links"].items()
        if k not in initial["invalid_links"]
    }
    protected = {k: v - link_region(original, [k]) for k, v in bodies.items()}
    policy = dict(
        original_screen=initial,
        padding_mm=padding_mm,
        max_fraction=max_fraction,
        rounds=rounds,
        bridge_mm=bridge_mm,
        edits=[],
        fixed=[],
        skipped=[],
    )

    def cost(k, box):
        lo, hi = np.array(box)
        if np.any(hi <= lo):
            return None
        candidate = link_region(region, [k]) + md.Manifold.cube(hi - lo).translate(lo)
        exposed = overlap(protected[k], candidate)
        fraction = exposed / bodies[k].volume()
        if fraction > max_fraction:
            return None
        return fraction

    for i, j in enumerate(src["joints"]):
        if j["type"] != "fixed":
            continue
        a, b = j["parent"], j["child"]
        row = dict(joint=j["name"], parent=a, child=b)
        policy["fixed"].append(row)
        if not {a, b} <= bodies.keys():
            row["reason"] = "Invalid source"
            continue
        box = bridge(
            bodies[a],
            bodies[b],
            [v for k, v in bodies.items() if k not in (a, b)],
            np.array(j["origin_mm"]),
            bridge_mm,
        )
        if box is None or cost(a, box) is None:
            row["reason"] = "No bounded bridge found"
            continue
        boxes.setdefault(a, []).append(box)
        name = f"aa_fixed_{i}"
        lo, hi = map(np.asarray, box)
        connector = trimesh.creation.box(extents=hi - lo).apply_translation(
            (lo + hi) / 2
        )
        path = work / "inputs" / (name + ".stl")
        if path.exists():
            raise ValueError(f"Fixed bridge would replace an existing input {name}")
        connector.export(path)
        row.update(
            bridge_box_mm=box,
            bridge_asset=name,
            child_assets=[v["module"] for v in src["links"][b]["visuals"]],
            scope="The bridge asset contains only the proposed connector. Union the bridge AND child visuals with the parent. Map the fused child in the plan. Recheck connectivity, preservation, motion and clearance.",
        )
    save(work / "edit_region.json", region)
    for iteration in range(rounds):
        conflicts = screen(work)["protected_conflicts"]
        changed = False
        for hit in conflicts:
            choices = []
            for k, bounds in zip(hit["parts"], hit["rest_bounds_mm"]):
                lo, hi = np.reshape(bounds, (2, 3))
                box = [(lo - padding_mm).tolist(), (hi + padding_mm).tolist()]
                if box in boxes.get(k, []):
                    continue
                fraction = cost(k, box)
                if fraction is not None:
                    choices.append((fraction, k, box))
            if not choices:
                continue
            fraction, k, box = min(choices)
            boxes.setdefault(k, []).append(box)
            policy["edits"].append(
                dict(iteration=iteration, link=k, box_mm=box, witness=hit)
            )
            changed = True
        save(work / "edit_region.json", region)
        if not changed:
            break
    policy["skipped"] = screen(work)["protected_conflicts"]
    policy["additional_material_mm3"] = {
        k: overlap(protected[k], link_region(region, [k])) for k in boxes if k in bodies
    }
    save(work / "region_policy.json", policy)
    return region
