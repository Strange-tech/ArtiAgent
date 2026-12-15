"""Necessary feasibility test. Cut immutable material in rest coordinates before motion."""

import itertools
import json
from hashlib import sha256
from pathlib import Path

import manifold3d as md
import numpy as np
import trimesh

from .material import material_components, validate_volume_bound
from .solids import load_volume, solid, unit
from .dof import MULTI, samples as chart_samples, transform


def allowed_region(region):
    result = md.Manifold()
    for box in region["boxes_mm"]:
        lo, hi = np.asarray(box, dtype=float)
        if lo.shape != (3,) or not np.isfinite([lo, hi]).all() or np.any(hi <= lo):
            raise ValueError("Invalid edit box")
        result = result + md.Manifold.cube(hi - lo).translate(lo)
    tol = float(region.get("volume_tolerance_mm3", 0.01))
    if not np.isfinite(tol) or tol < 0:
        raise ValueError("Invalid edit tolerance")
    return result, tol


def link_boxes(region, names):
    """Use the same per-link permissions for proposing edits and checking preservation."""
    extra = region.get("link_boxes_mm", {})
    return region["boxes_mm"] + [box for n in names for box in extra.get(n, [])]


def link_region(region, names):
    return allowed_region(dict(region, boxes_mm=link_boxes(region, names)))[0]


def link_body(work, info):
    a = md.Manifold()
    for v in info["visuals"]:
        a = a + solid(load_volume(work / "inputs" / (v["module"] + ".stl"))[0])
    return a


def screen(work, samples=9):
    if samples < 2:
        raise ValueError("Include both range endpoints")
    work = Path(work)
    source = json.loads((work / "source.json").read_text())
    from synthesis.mechanisms import resolve_mechanisms
    from .mechanism import joint_index
    host = work / "constraints.json"
    groups = resolve_mechanisms(source, json.loads(host.read_text())) if host.exists() else []
    linked = joint_index(groups)
    region_path = work / "edit_region.json"
    region = json.loads(region_path.read_text()) if region_path.exists() else None
    allowed, tol = allowed_region(region) if region is not None else (None, 0.0)
    bodies = {}
    invalid = {}
    hits = []
    for name, info in source["links"].items():
        try:
            problems = []
            for visual in info["visuals"]:
                module = visual["module"]
                try:
                    mesh, _ = load_volume(work / "inputs" / (module + ".stl"))
                    validate_volume_bound(mesh)
                    material_components(solid(mesh))
                except (ValueError, RuntimeError, OSError) as exc:
                    problems.append(f"{module}: {exc}")
            if problems:
                invalid[name] = " | ".join(problems)
                continue
            body = link_body(work, info)
            material_components(body)
            if allowed is not None:
                frozen = body - link_region(region, [name])
                if frozen.status() != md.Error.NoError:
                    raise ValueError("Cannot subtract edit region")
                bodies[name] = frozen
        except (ValueError, RuntimeError, OSError) as exc:
            invalid[name] = str(exc)

    def check(a, b, transform, joint, position):
        x, y = bodies[a], bodies[b]
        if x.is_empty() or y.is_empty():
            return
        cut = x.transform(transform[:3]) ^ y
        if cut.status() != md.Error.NoError:
            raise ValueError("Protected intersection failed")
        volume = cut.volume()
        if volume > 2 * tol + 1e-7:
            hits.append(
                dict(
                    parts=[a, b],
                    joint=joint,
                    position=position,
                    overlap_mm3=volume,
                    excess_mm3=volume - 2 * tol,
                    bounds_mm=list(cut.bounding_box()),
                    rest_bounds_mm=[
                        list(
                            cut.transform(np.linalg.inv(transform)[:3]).bounding_box()
                        ),
                        list(cut.bounding_box()),
                    ],
                )
            )

    for a, b in itertools.combinations(bodies, 2):
        check(a, b, np.eye(4), None, 0.0)
    if groups and bodies:
        from .explore import chains, pose
        paths = chains(source)
        for group in groups:
            # Work in the second link's rest frame. Both owners follow the
            # same configuration, including ancestors above a loop joint.
            seen = set()
            for i, q in enumerate(group["waypoints"]):
                world = {n: pose(paths[n], q) for n in bodies}
                for a, b in itertools.combinations(bodies, 2):
                    if (a,b) in seen:
                        continue
                    before = len(hits)
                    check(a, b, np.linalg.inv(world[b]) @ world[a], group["driver"], q[group["driver"]])
                    if len(hits) != before:
                        seen.add((a,b))
                        hits[-1].update(mechanism=group["name"], waypoint=i, coordinates=q,
                                        bounds_frame=b)
    chart_counts = {}
    for j in source.get("joints", []):
        if j["type"] == "fixed" or not bodies or j["name"] in linked:
            continue
        moving = {j["child"]}
        for edge in source["joints"]:
            if edge["parent"] in moving:
                moving.add(edge["child"])
        if j["type"] in MULTI:
            coordinates = chart_samples(j, samples)
            chart_counts[j["name"]] = len(coordinates)
            poses = [(q, transform(j, q)) for q in coordinates]
        elif j["type"] in ("prismatic", "revolute", "continuous"):
            z = unit(j["axis"])
            poses = [(float(t), trimesh.transformations.translation_matrix(z * t)
                      if j["type"] == "prismatic" else
                      trimesh.transformations.rotation_matrix(t, z, j["origin_mm"]))
                     for t in np.linspace(*j["limits"], samples)]
        else:
            raise ValueError(f"Unsupported joint type {j['type']}")
        for a in sorted(moving & bodies.keys()):
            for b in sorted(bodies.keys() - moving):
                for t, T in poses:
                    before = len(hits)
                    check(a, b, T, j["name"], t)
                    if len(hits) > before:
                        break
    repairs = [
        json.loads(p.read_text())
        for p in sorted((work / "source_original").glob("*.json"))
    ]
    for r in repairs:
        original = work / "source_original" / (r["module"] + ".stl")
        current = work / "inputs" / original.name
        if (
            not original.exists()
            or not current.exists()
            or sha256(original.read_bytes()).hexdigest() != r["input_sha256"]
            or sha256(current.read_bytes()).hexdigest() != r["output_sha256"]
        ):
            invalid[r["link"]] = "Source repair fingerprint mismatch"
    return dict(
        stage="source_preflight",
        status="fail" if invalid or hits else ("unknown" if repairs else "pass"),
        invalid_links=invalid,
        repairs=repairs,
        protected_conflicts=hits,
        feasible=False if hits else None,
        scope="Rest, declared coupled waypoints and other sampled single-joint poses. No witness does not establish feasibility. Repaired inputs require review.",
        **({"coupled_samples": {g["name"]:len(g["waypoints"]) for g in groups}} if groups else {}),
        samples_per_joint=samples if region is not None else 0,
        **({"multi_dof_samples": chart_counts} if chart_counts else {}),
        protected_screen=("partial" if invalid else "checked")
        if region is not None
        else "no_edit_region",
    )
