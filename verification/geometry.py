"""Read-only probes on assembled millimetre meshes. Never substitute a failed solid."""

import itertools
import json
import math
import re
from pathlib import Path

import fcl
import numpy as np
import trimesh

from .incremental import revision
from .material import material_components
from .solids import SurfaceDistances, intersection_state, load_volume, solid, unit


def bounds(points):
    pts = np.asarray(points).reshape(-1, 3)
    return [pts.min(0).tolist(), pts.max(0).tolist()] if len(pts) else None


def topology(mesh, joints=(), offset=0):
    edges, counts = np.unique(mesh.edges_sorted, axis=0, return_counts=True)
    bad = mesh.vertices[edges[counts != 2]]
    box = bounds(bad)
    result = {
        "bounds_mm": mesh.bounds.tolist(),
        "triangles": len(mesh.faces),
        "watertight": bool(mesh.is_watertight),
        "winding": bool(mesh.is_winding_consistent),
        "is_volume": bool(mesh.is_volume),
        "boundary_edges": int(sum(counts == 1)),
        "overused_edges": int(sum(counts > 2)),
        "bad_edge_count": len(bad),
        "bad_bounds_mm": box,
        "bad_edges_mm": bad[offset : offset + 16].tolist(),
    }
    if box and joints:
        center = np.mean(box, axis=0)
        nearest = min(joints, key=lambda j: np.linalg.norm(center - j["origin_mm"]))
        result["nearest_joint_to_bad_bounds"] = nearest["name"]
    return result


def intersection_info(cut):
    return {
        "overlap_mm3": max(0.0, float(cut.volume())),
        "overlap_bounds_mm": None if cut.is_empty() else list(cut.bounding_box()),
    }


def pair(a, b):
    result = intersection_info(a ^ b)
    if result["overlap_mm3"] > 1e-7:
        return result
    tree = SurfaceDistances()
    answer = fcl.DistanceResult()
    gap = fcl.distance(
        fcl.CollisionObject(tree.model(a)),
        fcl.CollisionObject(tree.model(b)),
        fcl.DistanceRequest(enable_nearest_points=True),
        answer,
    )
    if not np.isfinite(gap) or gap >= np.finfo(float).max:
        raise ValueError("No finite closest distance")
    result["surface_gap_mm"] = max(0.0, float(gap))
    if gap > 0:
        result["nearest_points_mm"] = np.asarray(answer.nearest_points).tolist()
    return result


def vector(x):
    v = np.asarray(x, dtype=float)
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError("Expected a finite XYZ vector")
    return v


def clip(lines, box):
    """Clip plane segments to a local box, including crossings with both ends outside."""
    low, high = map(vector, box)
    if np.any(low >= high):
        raise ValueError("box_mm requires strictly increasing bounds")
    a, delta = lines[:, 0], lines[:, 1] - lines[:, 0]
    lo, hi = np.zeros(len(a)), np.ones(len(a))
    for i in range(3):
        parallel = delta[:, i] == 0
        hi[parallel & ((a[:, i] < low[i]) | (a[:, i] > high[i]))] = -1
        k = ~parallel
        x = (low[i] - a[k, i]) / delta[k, i]
        y = (high[i] - a[k, i]) / delta[k, i]
        lo[k] = np.maximum(lo[k], np.minimum(x, y))
        hi[k] = np.minimum(hi[k], np.maximum(x, y))
    keep = hi >= lo
    return np.stack([a[keep] + delta[keep] * t[keep, None] for t in (lo, hi)], axis=1)


def query(work, args, *, notify=None, solids=None):
    work = Path(work).resolve()
    source = json.loads((work / "source.json").read_text())
    op, domain = args["op"], args["domain"]
    if "box_mm" in args and op != "section":
        raise ValueError("box_mm clips section only. Pair distances are global.")
    offset = args.get("offset", 0)
    if not isinstance(offset, int) or offset < 0:
        raise ValueError("offset must be a nonnegative integer")
    meta = {"domain": domain, "frame": "assembled rest, XYZ mm, Z up"}
    if domain == "source":
        directory = work / "inputs"
        names = {
            v["module"] for link in source["links"].values() for v in link["visuals"]
        }
        rejected = set()
    elif domain == "build":
        report = json.loads((work / "report.json").read_text())
        directory = Path(report["directory"]).resolve()
        if directory.parent != work / "runs":
            raise ValueError("Latest report must belong to this workspace")
        names = {r["part"] for r in report.get("renders", [])}
        rejected = {f.stem for f in (directory / "rejected").glob("*.stl")}
        meta.update(
            build=directory.name,
            rejected=sorted(rejected),
            current=(
                revision(work) == report["input_revision"]
                if report.get("input_revision")
                else None
            ),
        )
    else:
        raise ValueError("domain must be source or build")
    if op == "booleans":
        # A stopped draft can have a C1 trace even when it has no final STL.
        if domain != "build":
            raise ValueError("Boolean traces require domain=build")
        parts = args.get("parts")
        if not isinstance(parts, list) or len(parts) != 1 or not isinstance(parts[0], str):
            raise ValueError("Specify a single compiled part")
        part = parts[0]
        if not re.fullmatch(r"[A-Za-z_][A-Za-z_0-9]*", part) or part not in report.get("c1_booleans", {}):
            raise ValueError("No Boolean trace for this part")
        path = directory / (part + ".booleans.json")
        if path.is_symlink():
            raise ValueError("Invalid Boolean trace")
        events = json.loads(path.read_text())
        return dict(meta, op=op, part=part, offset=offset, total=len(events),
                    result=events[offset:offset + 8])
    if op == "help":
        return dict(
            meta,
            parts=sorted(names),
            operations=dict(
                list="No parts required",
                pair="parts [a,b]",
                components="parts [a]",
                topology="parts [a]",
                **({"booleans": "parts [a], optional offset. Includes stopped drafts."}
                   if domain == "build" else {}),
                section="parts [a], origin_mm and direction, optional box_mm",
                ray="parts [a], origin_mm and end_mm",
                render_assembly="optional parts",
                render_joint="joint",
                render_section="joint",
                render_collision="parts [a,b]",
            ),
            example=dict(
                domain=domain,
                op="section",
                parts=sorted(names)[:1],
                origin_mm=[0, 0, 0],
                direction=[0, 0, 1],
            ),
        )
    if op == "list":
        return dict(meta, parts=sorted(names))
    from .views import OPS

    visual = op in OPS
    parts = args.get("parts", sorted(names) if visual else [])

    if (
        not isinstance(parts, list)
        or not parts
        or (not visual and len(parts) > 8)
        or len(set(parts)) != len(parts)
    ):
        raise ValueError("Specify 1 to 8 distinct parts")
    if op == "pair" and len(parts) != 2:
        raise ValueError("pair needs two parts")
    result, bodies = {}, []
    for name in parts:
        if name not in names | rejected or not re.fullmatch(
            r"[A-Za-z_][A-Za-z_0-9]*", name
        ):
            raise ValueError(f"Unknown part {name}. Use op=list for available names.")
        path = (directory / "rejected" if name in rejected else directory) / (
            name + ".stl"
        )
        if visual:
            result[name] = trimesh.load(path, force="mesh")
            continue
        if op in ("topology", "section"):
            m = trimesh.load(path, force="mesh")
            if op == "topology":
                result[name] = topology(m, source["joints"], offset)
            else:
                lines = trimesh.intersections.mesh_plane(
                    m, unit(vector(args["direction"])), vector(args["origin_mm"])
                ).reshape(-1, 2, 3)
                if "box_mm" in args:
                    lines = clip(lines, args["box_mm"])
                result[name] = {
                    "count": len(lines),
                    "bounds_mm": bounds(lines),
                    "segments_mm": lines[offset : offset + 48].round(6).tolist(),
                }
            continue
        if name in rejected:
            raise ValueError("Rejected geometry supports topology and section only")
        # Optional process-local cache for a single batch of read-only numeric probes.
        # Render views can translate meshes, so never share mutable display geometry.
        stat = path.stat()
        key = (path, stat.st_ino, stat.st_size, stat.st_mtime_ns)
        body = solids.get(key) if solids is not None else None
        if body is None:
            m, _ = load_volume(path)
            body = solid(m)
            if solids is not None:
                if len(solids) >= 32:
                    solids.pop(next(iter(solids)))
                solids[key] = body
        if op == "pair":
            bodies.append(body)
        elif op == "ray":
            start, end = vector(args["origin_mm"]), vector(args["end_mm"])
            if np.array_equal(start, end):
                raise ValueError("Ray endpoints must differ")
            hits = body.ray_cast(start, end)
            result[name] = {
                "count": len(hits),
                "hits_mm": [list(h.position) for h in hits[offset : offset + 48]],
            }
        elif op == "components":
            from .material import material_components

            islands = material_components(body)
            result[name] = dict(
                count=len(islands), components=islands[offset : offset + 32]
            )
        else:
            raise ValueError("Unknown geometry query")
    if visual:
        from .views import view

        return view(work, args, source, meta, result, notify)
    if op == "pair":
        result = pair(*bodies)
    return dict(meta, op=op, parts=parts, offset=offset, result=result)


def check_geometry(solids, distances, plan, partial=False, progress=None):
    """Validate rest-pose intersections, material connectivity and declared gaps."""
    owners = plan["parts"]
    checks = []

    def add(stage, status, **details):
        checks.append(dict(stage=stage, status=status, **details))

    collisions, contacts, uncertain = [], [], []
    for a, b in itertools.combinations(solids, 2):

        def intersect(left=solids[a], right=solids[b]):
            cut = left ^ right
            state = intersection_state(cut)
            v = float(cut.volume())
            return state, v if np.isfinite(v) else None, (
                list(cut.bounding_box()) if state in {"contact", "penetration"} else None
            )

        state, volume, box = distances.reuse("rest_intersection", solids[a], solids[b], None, intersect)
        if state == "contact":
            contacts.append(dict(parts=[a, b], bounds_mm=box, residual_mm3=volume))
        elif state == "unknown":
            uncertain.append(dict(parts=[a, b], volume_mm3=volume))
        elif state == "penetration":
            collisions.append(
                {
                    "parts": [a, b],
                    "overlap_mm3": round(volume, 7),
                    "bounds_mm": box,
                }
            )
    components, invalid = {}, {}
    for n, body in solids.items():
        try:
            components[n] = material_components(body)
        except ValueError as exc:
            invalid[n] = str(exc)
    islands = {n: len(c) for n, c in components.items() if len(c) != 1}
    add(
        "geometry",
        "fail"
        if collisions or islands or invalid
        else ("unknown" if partial or uncertain else "pass"),
        intersections=collisions,
        contact_faces=contacts,
        ambiguous_intersections=uncertain,
        disconnected=islands,
        material_components=components,
        invalid_shells=invalid,
        checked_parts=sorted(solids),
    )

    if progress:
        progress("interface")
    interfaces = plan.get("interfaces", [])
    if not interfaces:
        add("interface", "unknown", reason="No required pairwise gaps specified")
    for item in interfaces:
        a, b = item["parts"]
        if a not in owners or b not in owners:
            raise ValueError("Unknown interface part")
        if a not in solids or b not in solids:
            add("interface", "unknown", parts=[a, b], reason="Missing rendered part")
            continue
        low, high = map(float, item["gap_mm"])
        if a == b or not 0 <= low <= high or not math.isfinite(high):
            raise ValueError(
                "Specify distinct parts and finite ordered nonnegative gap limits"
            )
        gap = distances.reuse(
            "gap",
            solids[a],
            solids[b],
            None,
            lambda a=a, b=b: distances.gap(solids[a], solids[b]),
        )
        add(
            "interface",
            "pass" if low <= gap <= high else "fail",
            parts=[a, b],
            minimum_surface_gap_mm=gap,
            required_mm=[low, high],
        )

    return checks
