"""Geometry-based inventory of *separate* joint hardware.

The source envelope suggests the load-bearing piece of each link. Other solids,
including unlabelled pieces, are reviewed against both sides of each joint.
Proximity and owner labels suggest hypotheses, never bonds or passive retention.
"""

import numpy as np

from .connector_retention import withdraw
from .finite_motion.paths import rest_issues
from .solids import SurfaceDistances, solid, unit


def _body_parts(meshes, plan, source, explicit, issues):
    """Match the original envelope within each owner. Never use output names as roles."""
    owners = plan["parts"]
    fused = plan.get("fused", {})
    links = source.get("links", {})
    result = {}
    for owner in sorted(set(owners.values())):
        names = sorted(n for n in meshes if owners.get(n) == owner)
        if not names:
            issues.append(f"No body for {owner}")
            continue
        ordinary = [n for n in names if n not in explicit]
        if not ordinary:
            issues.append(f"All outputs of {owner} declared as hardware")
        boxes = [
            v["bounds_mm"]
            for link in [owner] + [k for k, part in fused.items() if owners[part] == owner]
            for v in links.get(link, {}).get("visuals", [])
            if "bounds_mm" in v
        ]
        if boxes:
            lo, hi = np.min(np.array(boxes)[:, 0], 0), np.max(np.array(boxes)[:, 1], 0)

            def score(part):
                a, b = meshes[part].bounds
                intersection = np.prod(np.maximum(0, np.minimum(hi, b) - np.maximum(lo, a)))
                union = np.prod(hi - lo) + np.prod(b - a) - intersection
                return intersection / max(1e-15, union)
        else:
            def score(part):
                return abs(meshes[part].volume)

        ranked = sorted(ordinary or names, key=score, reverse=True)
        if len(ranked) > 1 and score(ranked[1]) >= 0.9 * score(ranked[0]):
            issues.append(f"Ambiguous main body for {owner}: {ranked[:2]}")
        result[owner] = ranked[0]
    return result


def _axis_features(mesh, joint):
    p, z = np.asarray(joint["origin_mm"]), unit(joint["axis"])
    offsets = mesh.vertices - p
    center = (mesh.center_mass - p)
    radius = np.linalg.norm(np.cross(offsets - center, z), axis=1)
    radial = float(np.linalg.norm(np.cross(center, z)))
    span = float(np.ptp(offsets @ z))
    width = float(2 * radius.max())
    return dict(center_offset_mm=radial, span_mm=span, transverse_mm=width,
                near_axis=bool(radial <= max(width * 0.35, 1e-6)))


def _probe_axes(pin, step, joint, mesh):
    axes = []
    # A stop key can be inserted across a slider. A clip can be normal to a pivot.
    options = [("declared_pin", pin.get("axis")), ("assembly", step.get("insert"))]
    if joint["type"] != "prismatic":
        options.append(("joint", joint["axis"]))
    if not any(v is not None for _, v in options):
        _, _, vt = np.linalg.svd(mesh.vertices - mesh.centroid, full_matrices=False)
        options.extend(("principal", v) for v in vt)
    for label, raw in options:
        if raw is None:
            continue
        z = unit(raw)
        if not any(abs(z @ a) > 1 - 1e-8 for _, a in axes):
            axes.append((label, z))
    return axes


def inventory(meshes, plan, source, joint, *, probes=True):
    """Suggest hardware and optionally probe two-sided withdrawal with all else fixed.

    No complete coverage claim is made. In particular, an empty inventory says
    nothing about loss of engagement at an integral snap, hinge or slide.
    """
    j = next(x for x in source["joints"] if x["name"] == joint)
    owners = plan["parts"]
    pins = {p["part"]: p for p in plan.get("pins", [])}
    steps = {s["part"]: s for s in plan.get("assembly", [])}
    explicit = set(pins) | {n for n, s in steps.items() if "thread" in s}
    issues = []
    missing = (set(owners) | explicit) - set(meshes)
    if missing:
        issues.append(f"Missing solids: {sorted(missing)}")
    if set(meshes) - set(owners):
        issues.append("Unassigned solids present")
    main = _body_parts(meshes, plan, source, explicit, issues)
    fused = plan.get("fused", {})

    def owner(link):
        return owners[fused[link]] if link in fused else link

    sides = [owner(j[k]) for k in ("parent", "child")]
    if not all(k in main for k in sides):
        issues.append("Cannot identify both main bodies")
    bodies = {n: solid(m) for n, m in meshes.items()}
    invalid = rest_issues(bodies)
    if invalid:
        issues.append("Invalid or overlapping rest solids. Withdrawal probes skipped.")
    distances = SurfaceDistances()
    candidates, excluded = [], []
    # Relative neighbourhood is a discovery heuristic only. Record actual gaps.
    scale = min((np.linalg.norm(meshes[main[k]].extents) for k in sides if k in main),
                default=0.0)
    near_mm = float(np.clip(0.04 * scale, 0.5, 4.0))
    # A separate source link can itself be a fastener on a fixed edge.
    # Never detach the target parent/child to run its own hardware probe.
    endpoints = {main[k] for k in sides if k in main}
    fixed_links = {
        owner(x["child"]) for x in source["joints"] if x["type"] == "fixed"
    }
    extra = (set(meshes) - set(main.values())) | explicit
    extra.update(main[k] for k in fixed_links if k in main)
    for name in sorted((extra & set(meshes)) - endpoints):
        mesh = meshes[name]
        pin, step = pins.get(name, {}), steps.get(name, {})
        gaps = {k: distances.gap(bodies[name], bodies[main[k]]) for k in sides if k in main}
        bridge = len(gaps) == 2 and max(gaps.values()) <= near_mm
        features = _axis_features(mesh, j)
        attached = owners.get(name) in sides
        adjacent = [
            x for x in source["joints"]
            if x["type"] != "fixed" and owners.get(name) in (owner(x["parent"]), owner(x["child"]))
        ]
        closest = not adjacent or features["center_offset_mm"] <= min(
            _axis_features(mesh, x)["center_offset_mm"] for x in adjacent
        ) + near_mm
        local = features["near_axis"] and min(gaps.values(), default=np.inf) <= near_mm
        if not (bridge or local or (attached and closest)):
            excluded.append(dict(part=name, gaps_mm=gaps, reason="weak joint association"))
            continue
        evidence = []
        if attached:
            evidence.append("additional solid of an adjacent link")
        if bridge:
            evidence.append("near surfaces on both sides")
        if features["near_axis"]:
            evidence.append("center near joint axis")
        if step.get("insert") is not None:
            evidence.append("separate assembly insertion")
        if pin:
            evidence.append("declared pin")
        if "thread" in step:
            evidence.append("declared threaded insertion")
        axes = _probe_axes(pin, step, j, mesh)
        along = abs(unit(j["axis"]) @ axes[0][1]) > 0.95
        if "thread" in step:
            kind = "threaded"
        elif pin or (j["type"] != "prismatic" and along and features["near_axis"]
                     and features["span_mm"] >= 0.5 * features["transverse_mm"]):
            kind = "pin_candidate"
        else:
            kind = "auxiliary_candidate"
        confidence = ("high" if bridge or (name in explicit and local)
                      else "medium" if attached and min(gaps.values(), default=np.inf) <= near_mm
                      else "low")
        row = dict(part=name, owner=owners.get(name), kind=kind, confidence=confidence,
                   evidence=evidence, gaps_mm=gaps, geometry=features,
                   axis=axes[0][1].tolist(), probes=[], diagnostic_only=True)
        if probes and not missing and not invalid:
            for label, z in axes:
                for sign in (-1, 1):
                    direction = sign * z
                    try:
                        result = withdraw(name, direction, sorted(set(bodies) - {name}),
                                          bodies, distances)
                    except (ValueError, RuntimeError) as exc:
                        result = dict(state="unknown", reason=str(exc))
                    row["probes"].append(dict(axis_source=label, direction=direction.tolist(),
                                              **result))
        candidates.append(row)
    candidates.sort(key=lambda x: (["high", "medium", "low"].index(x["confidence"]),
                                   x["part"]))
    if issues:
        status, reason = "unknown", "Incomplete or ambiguous inventory"
    elif candidates:
        status, reason = "not_run", "No operating test in this geometric inventory"
    else:
        status, reason = "not_applicable", "No separate hardware identified for this joint"
    return dict(joint=joint, main_parts=main, candidates=candidates, excluded=excluded,
                proximity_threshold_mm=near_mm, uncertainties=issues,
                retention=dict(status=status, reason=reason, scope="Identified separate hardware only"),
                scope="Heuristic inventory. Straight pulls are deliberate geometric probes at rest. "
                      "No inference about passive release, integral engagement or inventory completeness.")


def resolve_retention(inv, checks):
    """Resolve a joint's operating status only from matching per-part evidence."""
    names = {x["part"] for x in inv["candidates"]}
    by_part = {part: [] for part in names}
    for row in checks:
        if row.get("joint") not in (None, inv["joint"]):
            continue
        tests = (row.get("retention", []) if row["stage"] == "physical"
                 else [row] if row["stage"] == "retention_path" else [])
        for test in tests:
            if test.get("part") in names:
                by_part[test["part"]].append(test["status"])
    statuses = {}
    for part, results in by_part.items():
        statuses[part] = ("fail" if "fail" in results else "not_run" if not results
                          else "pass" if all(x == "pass" for x in results) else "unknown")
    state = dict(inv["retention"])
    if "fail" in statuses.values():
        state.update(status="fail", reason="Matched connector retention violation")
    elif inv["uncertainties"]:
        state.update(status="unknown", reason="Unresolved inventory")
    elif statuses:
        status = ("pass" if set(statuses.values()) == {"pass"} else
                  "not_run" if set(statuses.values()) == {"not_run"} else "unknown")
        state.update(status=status, reason="Per-part results under the declared retention tests only")
    return dict(stage="retention", joint=inv["joint"], by_part=statuses, **state)
