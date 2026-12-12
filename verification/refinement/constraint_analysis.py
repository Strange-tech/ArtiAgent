"""Local contact proposals from a violating prefix or an obstructed target pose."""

import copy
import itertools
import re

import numpy as np
import trimesh

from verification.assemblability import check_assembly
from verification.finite_motion.coverage import ZERO, PairPaths
from verification.finite_motion.paths import Exhausted, edge, transform
from verification.solids import SurfaceDistances, overlap, solid, unit


def prefix_samples(witness, p, substeps=4):
    end = witness["crossing"]["first_observed"]["time"]
    start = np.eye(4)
    for i, step in enumerate(witness["path"]):
        t = min(1.0, end - i)
        if t <= 0:
            break
        for s in np.linspace(0, t, substeps + 1)[1:]:
            yield i + float(s), transform(start, p, step, s)
        start = transform(start, p, step)


def inside(lo, hi, boxes):
    return any(np.all(lo >= a) and np.all(hi <= b) for a, b in boxes)


def protected(meshes, plan, c, target, pad, margin):
    # Subtract keep volumes by rejecting each patch whose expanded swept
    # clearance cannot be established. Exact assembly is checked on the union.
    bodies = {n: solid(m) for n, m in meshes.items()}
    block = solid(pad)
    if overlap(block, bodies[target]) <= 1e-7:
        return "unattached"
    distances = SurfaceDistances()
    for n, b in bodies.items():
        if n == target:
            continue
        if overlap(block, b) > 1e-7 or distances.gap(block, b) < margin:
            return "seated_clearance"
    moving = c["moving"]
    p, z = np.asarray(c["origin_mm"]), unit(c["axis"])
    pair = PairPaths(dict({n: meshes[n] for n in moving}, __pad=pad), moving, p, 12000)
    a, b = c["required_rad"]
    try:
        if (
            pair.check(np.eye(4), edge(z * a, ZERO), margin)["status"] != "clear"
            or pair.check(
                transform(np.eye(4), p, edge(z * a, ZERO)),
                edge(z * (b - a), ZERO),
                margin,
            )["status"]
            != "clear"
        ):
            return "operating_clearance"
    except Exhausted:
        return "operating_budget"
    bodies[target] = bodies[target] + block
    combined = bodies[target].to_mesh64()
    trial = dict(meshes)
    trial[target] = trimesh.Trimesh(
        combined.vert_properties[:, :3], combined.tri_verts, process=False
    )
    checks = check_assembly(trial, plan, bodies, distances)
    if any(x["stage"] == "assembly" and x["status"] != "pass" for x in checks):
        return "installation_unresolved"
    return None


def patches(
    meshes,
    plan,
    report,
    target,
    boxes,
    wall,
    margin,
    limit=4,
    samples=48,
    *,
    escape=None,
):
    """Sample H on a checked prefix. Only propose positive-volume blockers."""
    from collections import Counter

    c = report["contract"]
    w = report["witness"]
    if (
        report["status"] != "fail"
        or target in c["moving"]
        or not 1 <= limit <= 16
        or not 1 <= samples <= 512
    ):
        raise ValueError("Need an offending path and a fixed target")
    parent = meshes[target]
    candidates = []
    reasons = Counter()
    seen = set()
    # The escaping connector and the driven link generally belong to different
    # groups. Keep the nominal sweep in protected() independent of the bad path.
    names = c["moving"] if escape is None else [escape["part"]]
    if escape is not None:
        w = escape["prefix"]
    for time, pose in reversed(list(prefix_samples(w, np.asarray(c["origin_mm"])))):
        for n in names:
            bad = meshes[n].copy().apply_transform(pose)
            vertices = bad.vertices
            mask = np.zeros(len(vertices), bool)
            for a, b in boxes:
                mask |= np.all((vertices >= a) & (vertices <= b), axis=1)
            pts = vertices[mask]
            if not len(pts):
                continue
            pts = pts[np.linspace(0, len(pts) - 1, min(samples, len(pts)), dtype=int)]
            bad_body = solid(bad)
            for q in pts:
                near = trimesh.triangles.closest_point(
                    parent.triangles, np.broadcast_to(q, (len(parent.faces), 3))
                )
                v = near[np.linalg.norm(near - q, axis=1).argmin()]
                k = int(np.argmax(abs(q - v)))
                sign = np.sign(q[k] - v[k])
                if sign == 0:
                    continue
                lo = np.minimum(q, v) - wall / 2
                hi = np.maximum(q, v) + wall / 2
                # Cross the offending surface by a small positive amount.
                if sign > 0:
                    hi[k] = q[k] + 0.05 * wall
                    lo[k] = min(lo[k], hi[k] - wall)
                else:
                    lo[k] = q[k] - 0.05 * wall
                    hi[k] = max(hi[k], lo[k] + wall)
                key = tuple(np.round(np.r_[lo, hi], 4))
                if key in seen or not inside(lo, hi, boxes):
                    continue
                seen.add(key)
                pad = trimesh.creation.box(hi - lo).apply_translation((hi + lo) / 2)
                hit = overlap(solid(pad), bad_body)
                if hit <= 1e-7:
                    continue
                reason = protected(meshes, plan, c, target, pad, margin)
                if reason:
                    reasons[reason] += 1
                    continue
                candidates.append(
                    dict(
                        kind="add",
                        part=target,
                        box_mm=[lo.tolist(), hi.tolist()],
                        path_time=time,
                        moving=n,
                        penetration_mm3=hit,
                        contact_mm=q.tolist(),
                        support_mm=v.tolist(),
                    )
                )
                if len(candidates) >= limit:
                    break
            if len(candidates) >= limit:
                break
        if len(candidates) >= limit:
            break
    return dict(
        proposals=candidates,
        rejected=dict(reasons),
        tested_boxes=len(seen),
        scope="Sampled prefix in the grounded frame. Keep checks cover the declared installation and nominal rotation. Full rebuild required.",
    )


def relief(meshes, coverage, target, boxes, margin):
    obstruction = coverage.get("obstruction") or {}
    check = obstruction.get("check", {})
    if check.get("status") != "blocked" or "pose" not in check:
        return []
    a, b = check["parts"]
    if target not in (a, b):
        return []
    pose = np.asarray(check["pose"])
    cut = solid(meshes[a]).transform(pose[:3]) ^ solid(meshes[b])
    if target == a:
        cut = cut.transform(np.linalg.inv(pose)[:3])
    if cut.is_empty():
        return []
    lo, hi = np.asarray(cut.bounding_box()).reshape(2, 3)
    lo, hi = lo - margin, hi + margin
    if not inside(lo, hi, boxes):
        return []
    return [
        dict(
            kind="remove",
            part=target,
            box_mm=[lo.tolist(), hi.tolist()],
            obstruction=[a, b],
        )
    ]


def apply_box(design, change):
    name = change["part"]
    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name):
        raise ValueError("Invalid part selector")
    lo, hi = np.asarray(change["box_mm"])
    if not np.isfinite([lo, hi]).all() or lo.shape != (3,) or np.any(hi <= lo):
        raise ValueError("Expected a positive finite edit box")
    op = {"add": "UNION", "remove": "DIFFERENCE"}[change["kind"]]
    import hashlib

    old = "aa_before_" + hashlib.sha256(design.encode()).hexdigest()[:12]
    center = ((lo + hi) / 2).tolist()
    size = (hi - lo).tolist()
    # Append modeling code only. The normal native checks and isolated worker
    # apply to this generated candidate just as to an agent-authored revision.
    return (
        design
        + f"""
{old}=build
def build(part):
    obj={old}(part)
    if part!={name!r}:
        return obj
    import bpy
    from mathutils import Matrix
    bpy.ops.mesh.primitive_cube_add(size=1,location={center!r})
    tool=bpy.context.object
    tool.data.transform(Matrix.Diagonal((*{size!r},1)))
    mod=obj.modifiers.new("local edit","BOOLEAN")
    mod.operation,mod.solver,mod.object={op!r},"EXACT",tool
    bpy.context.view_layer.objects.active=obj
    bpy.context.view_layer.update()
    bpy.ops.object.modifier_apply(modifier=mod.name)
    bpy.data.objects.remove(tool,do_unlink=True)
    return obj
"""
    )


def variants(design, plan, knobs, limit):
    """Tie numeric Python literals and matching helical plan dimensions to shared deltas."""
    if not isinstance(design, str) or not 1 <= len(knobs) <= 8:
        raise ValueError("Expected Python and 1..8 local knobs")
    names = [k["name"] for k in knobs]
    if len(set(names)) != len(names):
        raise ValueError("Duplicate knob names")

    def number(v):
        if type(v) not in (int, float) or not np.isfinite(v) or abs(v) > 1e6:
            raise ValueError("Invalid numeric binding")
        return v

    for values in itertools.islice(
        itertools.product(*(k["deltas"] for k in knobs)), limit
    ):
        recipe = copy.deepcopy(plan)
        edits = []
        for knob, delta in zip(knobs, values):
            for bind in knob["bindings"]:
                value = number(delta) * number(bind.get("scale", 1))
                if "step" in bind:
                    thread = next(
                        s for s in recipe["assembly"] if s["part"] == bind["step"]
                    )["thread"]
                    if "coordinate" in bind:
                        thread["origin_mm"][bind["coordinate"]] += value
                    else:
                        if bind["field"] not in ("lead_mm", "turns"):
                            raise ValueError(
                                "Only numeric thread dimensions are adjustable"
                            )
                        thread[bind["field"]] += value
                    continue
                pattern = bind["match"]
                if pattern.count("@") != 1:
                    raise ValueError("Mark one numeric literal with @")
                left, right = pattern.split("@")
                token = bind["literal"]
                if not re.fullmatch(
                    r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?", token
                ):
                    raise ValueError("Expected numeric literal")
                matches = list(re.finditer(re.escape(left + token + right), design))
                if not matches:
                    raise ValueError("Missing numeric binding " + pattern)
                for m in matches:
                    start = m.start() + len(left)
                    edits.append(
                        (
                            start,
                            start + len(token),
                            format(number(float(token) + value), ".12g"),
                        )
                    )
        text = design
        last = len(text)
        for a, b, value in sorted(edits, reverse=True):
            if b > last:
                raise ValueError("Overlapping numeric bindings")
            text = text[:a] + value + text[b:]
            last = a
        yield text, recipe, dict(kind="parameters", deltas=dict(zip(names, values)))
