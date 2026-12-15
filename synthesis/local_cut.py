"""C1. Find local residual stock on newly cut surfaces in the assembly frame.

A ray from the finished part measures a *solid* chord, never a hollow gap.
The frozen input must have had material beyond the new surface at that location.
Operator records are useful for attribution but cannot establish the geometry.
"""

import json
from pathlib import Path

import manifold3d as md
import numpy as np
import trimesh

from modeling.sandbox import IDENT
from verification.fixed import groups
from verification.solids import load_volume, solid


def _body(directory, name):
    if not isinstance(name, str) or not IDENT.fullmatch(name):
        raise ValueError("Invalid mesh name")
    return load_volume(directory / (name + ".stl"))[0]


def _stock(inputs, links, names):
    stock = md.Manifold()
    for link in names:
        for visual in links[link]["visuals"]:
            stock += solid(_body(inputs, visual["module"]))
    if stock.status() != md.Error.NoError or stock.is_empty():
        raise ValueError("No valid reference stock")
    return stock


def _samples(mesh, width):
    """Area-stratified deterministic barycentric samples, including small facets."""
    area = mesh.area_faces
    spacing2 = max((width * 0.6) ** 2, area.sum() / 50000)
    counts = np.ceil(np.minimum(area / spacing2, 1024)).astype(int)
    face = np.repeat(np.arange(len(area)), counts)
    i = np.arange(1, len(face) + 1, dtype=float)
    uv = (0.5 + i[:, None] * [0.754877666, 0.569840291]) % 1
    uv[uv.sum(axis=1) > 1] = 1 - uv[uv.sum(axis=1) > 1]
    a, b, c = mesh.triangles[face].transpose(1, 0, 2)
    pts = a + (b - a) * uv[:, :1] + (c - a) * uv[:, 1:]
    return face, pts, counts


def _residuals(mesh, stock, width):
    now = solid(mesh)
    ids, points, counts = _samples(mesh, width)
    lo, hi = np.reshape(stock.bounding_box(), (2, 3))
    reach = float(np.linalg.norm(hi - lo)) + width
    eps = max(1e-7, 1e-6 * width)
    inside = np.flatnonzero(((points >= lo) & (points <= hi)).all(axis=1))
    normals = mesh.face_normals
    records = []
    for i in inside:
        p, n = points[i], normals[ids[i]]
        # Look inward from the new face. Reject grazing neighboring triangles.
        hits = now.ray_cast(p - eps * n, p - width * n)
        if not hits or np.dot(hits[0].normal, n) > -0.8:
            continue
        thickness = eps + hits[0].distance * (width - eps)
        if thickness <= eps or thickness >= width:
            continue
        # A preexisting thin skin is not a new remnant. Confirm that the cut
        # face lies inside the source and the entire thin chord was in stock.
        plus = stock.ray_cast(p, p + reach * n)
        if (
            not plus
            or np.dot(plus[0].normal, n) <= 0
            or plus[0].distance * reach < width * 0.01
        ):
            continue
        minus = stock.ray_cast(p, p - reach * n)
        if (
            not minus
            or np.dot(minus[0].normal, n) >= 0
            or minus[0].distance * reach < thickness - 5 * eps
        ):
            continue
        original = (plus[0].distance + minus[0].distance) * reach
        if original < width:
            continue
        # A chord between two new faces is measurable from both sides.
        # Orient the nearly parallel pair once to avoid double counting.
        if minus[0].distance * reach - thickness > width * 0.01:
            axis = n - hits[0].normal
            if axis[np.argmax(abs(axis))] < 0:
                continue
        records.append((i, thickness, original, -np.dot(hits[0].normal, n)))
    return records, ids, points, counts


def _patches(mesh, stock, width):
    records, ids, points, counts = _residuals(mesh, stock, width)
    if not records:
        return
    ii, t, old, alignment = np.array(records).T
    ii = ii.astype(int)
    face, p = ids[ii], points[ii]
    n = mesh.face_normals[face]
    mask = np.zeros(len(counts), bool)
    mask[face] = True
    edges = mesh.face_adjacency
    edges = edges[mask[edges].all(axis=1)]
    normals = mesh.face_normals[edges]
    edges = edges[(normals[:, 0] * normals[:, 1]).sum(axis=1) > 0.8]
    for component in trimesh.graph.connected_components(
        edges, nodes=np.flatnonzero(mask)
    ):
        rows = np.flatnonzero(np.isin(face, component))
        # A few short probes near a sharp corner do not make a sheet.
        area = (mesh.area_faces[face[rows]] / counts[face[rows]]).sum()
        if len(rows) < 4 or area < 2 * width**2:
            continue
        centers = p[rows] - n[rows] * t[rows, None] * 0.5
        offsets = centers - np.mean(centers, axis=0)
        directions = np.linalg.svd(offsets, full_matrices=False)[2]
        if np.ptp(offsets @ directions[1]) < width:
            continue
        # Keep a real witness inside the solid, even for curved patches.
        r = int(np.argmin(np.linalg.norm(offsets, axis=1)))
        k = rows[r]
        ends = p[rows] - n[rows] * t[rows, None]
        endpoints = np.vstack([p[rows], ends])
        if (
            len(rows) == counts[component].sum()
            and np.ptp(t[rows]) < width * 1e-4
            and np.min(n[rows] @ n[k]) > 0.99999
        ):
            # A flat constant-chord sheet can be localized to its triangle edges.
            vertices = mesh.triangles[component].reshape((-1, 3))
            endpoints = np.vstack([vertices, vertices - n[k] * t[k]])
        # An angled exit (e.g. the runout of a thread) can simply be an
        # edge, not a parallel-sided remnant. Report its local chord separately.
        aligned = float(np.median(alignment[rows]))
        yield {
            "kind": "residual_sheet" if aligned >= 0.95 else "tapered_edge",
            "median_opposition_cosine": round(aligned, 5),
            "bounds_mm": np.array([endpoints.min(0), endpoints.max(0)])
            .round(6)
            .tolist(),
            "point_mm": centers[r].round(6).tolist(),
            "normal": n[k].round(7).tolist(),
            "thickness_mm": round(float(t[k]), 6),
            "original_chord_mm": round(float(old[k]), 6),
            "estimated_area_mm2": round(float(area), 4),
            "hits": len(rows),
            "samples_mm": centers[
                np.linspace(0, len(rows) - 1, min(len(rows), 96), dtype=int)
            ]
            .round(6)
            .tolist(),
        }


def _trace(build, name):
    """AABB matches are hints only. Recover geometry even for untraced direct edits."""
    path = build / (name + ".booleans.json")
    if not path.exists():
        return []
    try:
        events = []
        for row in json.loads(path.read_text()):
            if row.get("operation") not in ("DIFFERENCE", "INTERSECT", "STACK"):
                continue
            box = np.asarray(row.get("operand_bounds_mm"), float)
            if box.shape == (2, 3) and np.isfinite(box).all():
                events.append(
                    (
                        box,
                        {key: row.get(key) for key in ("index", "operation", "lines")},
                    )
                )
        return events
    except (OSError, TypeError, ValueError, AttributeError):
        return []


def inspect_cuts(build, *, line_width_mm=0.42, inputs=None):
    """Read an immutable build. Results are sampled C1 advice, never a pass gate."""
    build = Path(build)
    inputs = Path(inputs) if inputs is not None else build.parent.parent / "inputs"
    report = {
        "stage": "local_cut_quality",
        "diagnostic_only": True,
        "status": "unknown",
        "findings": [],
        "parts": {},
        "scope": (
            "Sampled sub-line-width stock left by cuts into original material. "
            "Assembly coordinates in mm. Trace matches are possible sites only. "
            "Chords at a taper measure edge narrowing. Source overlap alone cannot attribute "
            "added hardware to a specific cut. Does not certify printing or strength."
        ),
    }
    try:
        width = float(line_width_mm)
        if not np.isfinite(width) or width <= 0:
            raise ValueError("Expected positive line width")
        report["line_width_mm"] = width
        source = json.loads((build / "source.json").read_text())
        plan = json.loads((build / "plan.json").read_text())
        owners = groups(source, plan)
        if not plan["parts"]:
            raise ValueError("No physical parts")
    except (OSError, ValueError, TypeError, KeyError, AttributeError) as exc:
        report["reason"] = str(exc)
        return report
    for name, owner in plan["parts"].items():
        try:
            mesh = _body(build, name)
            stock = _stock(inputs, source["links"], owners[owner])
            traces = _trace(build, name)
            patches = list(_patches(mesh, stock, width))
            report["parts"][name] = {
                "status": "review" if patches else "clear",
                "patches": len(patches),
                "trace_candidates": len(traces),
            }
            for patch in patches:
                p = np.asarray(patch["point_mm"]) + np.array([[0.5], [-0.5]]) * patch[
                    "thickness_mm"
                ] * np.asarray(patch["normal"])
                patch.update(
                    part=name,
                    operations=[
                        event
                        for (lo, hi), event in traces
                        if np.any(((p >= lo - 1e-4) & (p <= hi + 1e-4)).all(axis=1))
                    ],
                    suggestion=(
                        "Check the local toolpath. For a nonfunctional remnant, trim it through "
                        "or follow the motion envelope. Preserve load-bearing material and recheck travel."
                    ),
                )
                patch["attribution"] = (
                    "candidate_cut" if patch["operations"] else "source_overlap_only"
                )
                report["findings"].append(patch)
        except (
            OSError,
            ValueError,
            TypeError,
            KeyError,
            RuntimeError,
            IndexError,
            ArithmeticError,
            AttributeError,
        ) as exc:
            report["parts"][name] = {"status": "unknown", "reason": str(exc)}
    if report["findings"]:
        report["status"] = "review"
    elif all(r["status"] == "clear" for r in report["parts"].values()):
        report["status"] = "clear"
    return report
