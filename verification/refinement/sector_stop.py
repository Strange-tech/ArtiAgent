"""A recessed sector stop when a single fixed pad cannot distinguish angles.

Find facing surfaces along the real axis. Attach a sector to the child, cut
its swept sector into the parent, then demand actual material at BOTH ends.
The generated Blender recipe remains subject to every host check.
"""

import hashlib
from itertools import product
import manifold3d as md
import math
import numpy as np
import trimesh
from synthesis.parameters import stock_allowance
from synthesis.local_geometry import neighborhood
from synthesis.travel import arc_bounds, fits
from verification.analysis import current, read
from verification.preflight import link_boxes
from verification.solids import solid, overlap
from ..range_witnesses import travel, passed


def mesh_data(frame, radial, angles, heights):
    n = max(2, math.ceil((angles[1] - angles[0]) / math.radians(4)))
    points = []
    faces = []
    for i, t in enumerate(np.linspace(*angles, n + 1)):
        for r, z in (
            (radial[0], heights[0]),
            (radial[1], heights[0]),
            (radial[1], heights[1]),
            (radial[0], heights[1]),
        ):
            points.append(
                (frame @ np.array([r * math.cos(t), r * math.sin(t), z, 1.0]))[
                    :3
                ].tolist()
            )
        if i:
            for k in range(4):
                a, b = 4 * (i - 1) + k, 4 * (i - 1) + (k + 1) % 4
                faces.append([a, a + 4, b + 4, b])
    faces.extend([[0, 1, 2, 3], [4 * n + 3, 4 * n + 2, 4 * n + 1, 4 * n]])
    return points, faces


def body(frame, spec):
    vertices, quads = mesh_data(frame, **spec)
    faces = [f for a, b, c, d in quads for f in ([a, b, c], [a, c, d])]
    return solid(trimesh.Trimesh(vertices, faces, process=False))


def interfaces(mobile, fixed, r, t, reach):
    x, y = r * math.cos(t), r * math.sin(t)

    def hits(obj):
        return obj.ray_cast([x, y, -reach], [x, y, reach])

    for a in hits(mobile):
        for b in hits(fixed):
            z, h = a.position[2], b.position[2]
            sign = 1 if h > z else -1
            if a.normal[2] * sign > 0.55 and b.normal[2] * sign < -0.55:
                yield z, h, sign


def layouts(frame, region, j, row, mobile, fixed, w, g):
    child = link_boxes(region, [j["child"]])
    parent = link_boxes(region, [j["parent"]])

    def radius(box):
        corners = np.array(np.meshgrid(*zip(*box))).reshape(3, -1).T
        return np.max(np.linalg.norm((corners - frame[:3, 3]) @ frame[:3, :2], axis=1))

    reach = 1 + max(abs(z) for obj in (mobile, fixed) for z in obj.bounding_box())
    max_r = max(map(radius, parent))
    if max_r < 2 * w:
        return
    radii = np.unique(
        np.r_[
            np.arange(2 * w, min(max_r, 15 * w), w / 2), np.linspace(2 * w, max_r, 16)
        ]
    )
    lo, hi = row["required"]
    a, b = row["tolerance"]
    if min(a, b) <= 0:
        return
    for r in radii:
        inner = r - 0.5 * w
        if inner <= g + 0.05:
            continue
        # Minimum end separation on a radial face. Stay strictly inside
        # the allowance and leave a positive angular interval for testing.
        delta = math.asin(min(1.0, (g + 0.005) / inner))
        dl, du = max(a * 0.55, delta), max(b * 0.55, delta)
        half = math.asin(min(1.0, 0.6 * w / inner))
        if dl >= a or du >= b or hi - lo + dl + du + 2 * half >= math.tau:
            continue
        for t in np.arange(24) * math.tau / 24:
            for z, h, sign in interfaces(mobile, fixed, r, t, reach):
                if abs(h - z) > 3 * w:
                    continue
                depth = 1.25 * w
                clearance = g + 0.05 + r * (1 - math.cos(math.radians(2)))
                tab = dict(
                    radial=[inner, r + 0.5 * w],
                    angles=[t - half, t + half],
                    heights=sorted([z - sign * 0.7 * w, h + sign * depth]),
                )
                slot = dict(
                    radial=[inner - clearance, r + 0.5 * w + clearance],
                    angles=[t - half + lo - dl, t + half + hi + du],
                    heights=sorted(
                        [z - sign * (w + clearance), h + sign * (depth + clearance)]
                    ),
                )
                if fits(
                    arc_bounds(frame, tab["radial"], tab["angles"], tab["heights"]),
                    child,
                ) and fits(
                    arc_bounds(frame, slot["radial"], slot["angles"], slot["heights"]),
                    parent,
                ):
                    yield dict(
                        tab=tab,
                        slot=slot,
                        nominal_extra_deg=np.degrees([dl, du]).tolist(),
                        bridge_mm=abs(h - z),
                        radius_mm=float(r),
                    )


def withdrawal(plan, parent, child, frame):
    """Relative child motion during reverse straight insertion, in joint coordinates."""
    steps = plan.get("assembly", [])
    order = {s["part"]: i for i, s in enumerate(steps)}
    if parent not in order or child not in order:
        return None
    later = steps[max(order[parent], order[child])]
    if "insert" not in later or "thread" in later or "route" in later:
        return None
    v = frame[:3, :3].T @ np.array(later["insert"], float)
    if np.linalg.norm(v) == 0:
        return None
    return (1 if later["part"] == parent else -1) * v / np.linalg.norm(v)


def cutter(item):
    slot = body(np.eye(4), item["slot"])
    if item.get("entry_shift_mm") is None:
        return slot
    points = np.asarray(mesh_data(np.eye(4), **item["tab"])[0])
    offsets = np.asarray(
        list(product([-item["entry_gap_mm"], item["entry_gap_mm"]], repeat=3))
    )
    cloud = (points[:, None, :] + offsets).reshape(-1, 3)
    access = md.Manifold.hull_points(np.vstack([cloud, cloud + item["entry_shift_mm"]]))
    return slot + access


def propose(work, joint, parent, child, limit=2):
    if type(limit) != int or not 1 <= limit <= 4:
        raise ValueError("Expected 1..4 proposals")
    meshes, plan, src = current(work)
    report = read(work / "report.json")
    row = travel(report)[joint]
    j = next(x for x in src["joints"] if x["name"] == joint)
    if (
        j["type"] != "revolute"
        or row["mode"] != "bounded"
        or row["coverage"] != "pass"
        or not passed(report, "geometry")
        or not any(
            (row.get(k) or {}).get("status") == "fail" for k in ("lower", "upper")
        )
    ):
        raise ValueError(
            "Need a bounded hinge with clear travel and measured axial overrun"
        )
    if (
        plan["parts"].get(parent) != j["parent"]
        or plan["parts"].get(child) != j["child"]
    ):
        raise ValueError("Choose parent and child prints following the requested links")
    frame = neighborhood(work, joint).local_to_world
    xf = np.linalg.inv(frame)[:3]
    parts = {k: solid(m).transform(xf) for k, m in meshes.items()}
    mobile, fixed = parts[child], parts[parent]
    region = read(work / "edit_region.json")
    c = read(work / "constraints.json")
    w, g = stock_allowance(c["fixed_plan"]), float(c["gap_mm"][0])
    options = list(layouts(frame, region, j, row, mobile, fixed, w, g))
    exit_axis = withdrawal(plan, parent, child, frame)
    from verification.preflight import link_region

    permitted = link_region(region, [j["parent"]]).transform(xf)
    reach = 2 + 2 * max(np.linalg.norm(obj.bounding_box()) for obj in (mobile, fixed))

    def preference(x):
        t = np.mean(x["tab"]["angles"])
        alignment = (
            0.0
            if exit_axis is None
            else np.dot(exit_axis, [math.cos(t), math.sin(t), 0])
        )
        return x["bridge_mm"], max(x["nominal_extra_deg"]), -alignment, x["radius_mm"]

    options.sort(key=preference)
    result = dict(
        joint=joint,
        parent=parent,
        child=child,
        frame=frame.tolist(),
        proposals=[],
        layouts=len(options),
        tested=0,
        scope="Paired local edits. Endpoint overlap screens only. Recheck native solids, full sweep, both stops, capture, appearance and installation.",
    )
    seen = set()
    for item in options[:192]:
        result["tested"] += 1
        tab, slot = [body(np.eye(4), item[k]) for k in ("tab", "slot")]
        if overlap(mobile, tab) < 0.1 * w**3 or any(
            overlap(tab, m) > 1e-7 for k, m in parts.items() if k not in (parent, child)
        ):
            continue
        if exit_axis is not None:
            item.update(
                entry_shift_mm=(exit_axis * reach).tolist(), entry_gap_mm=g + 0.02
            )
            opened = cutter(item)
            extra = overlap(fixed, opened) - overlap(fixed, slot)
            if extra > 1e-7:
                # Do not cut a long access tunnel through remote or protected material.
                if extra > 8 * w**3 or overlap(fixed - permitted, opened) > 1e-7:
                    continue
                slot = opened
                item["entry_removed_mm3"] = extra
            else:
                item.pop("entry_shift_mm")
        cut = fixed - slot
        if overlap(tab, cut) > 1e-7 or overlap(slot, fixed) < 0.1 * w**3:
            continue
        if len(cut.decompose()) != 1 or len((mobile + tab).decompose()) != 1:
            continue
        lo, hi = row["required"]
        a, b = row["tolerance"]
        hits = [
            overlap(cut, tab.rotate([0, 0, math.degrees(t)])) for t in (lo - a, hi + b)
        ]
        if min(hits) <= 1e-7:
            continue
        if any(
            overlap(cut, tab.rotate([0, 0, math.degrees(t)])) > 1e-7 for t in (lo, hi)
        ):
            continue
        side = (np.sign(sum(item["tab"]["heights"])), round(item["radius_mm"], 3))
        if side in seen:
            continue
        seen.add(side)
        result["proposals"].append(
            dict(
                **item,
                outer_overlap_mm3=hits,
                removed_mm3=overlap(slot, fixed),
                added_mm3=tab.volume() - overlap(tab, mobile),
            )
        )
        if len(result["proposals"]) >= limit:
            break
    if not result["proposals"]:
        result["reason"] = (
            "No screened pair. Keep the current design or consider another local contact layout."
        )
    return result


def edit(work, design, *, joint, parent, child, index=0):
    if type(index) != int or not 0 <= index < 4:
        raise ValueError("Expected index 0..3")
    options = propose(work, joint, parent, child, index + 1)
    if len(options["proposals"]) <= index:
        raise ValueError("No such sector pair")
    spec = options["proposals"][index]
    edits = {
        name: (op, mesh_data(np.array(options["frame"]), **spec[shape]))
        for name, op, shape in ((parent, "DIFFERENCE", "slot"), (child, "UNION", "tab"))
    }
    if spec.get("entry_shift_mm") is not None:
        tool = cutter(spec).transform(np.array(options["frame"])[:3]).to_mesh64()
        edits[parent] = (
            "DIFFERENCE",
            (tool.vert_properties[:, :3].tolist(), tool.tri_verts.tolist()),
        )
    old = "before_sector_" + hashlib.sha256(design.encode()).hexdigest()[:12]
    code = (
        design
        + f"""
{old}=build
def build(part):
    import bpy
    obj={old}(part)
    edits={edits!r}
    if part not in edits:
        return obj
    operation,(verts,faces)=edits[part]
    mesh=bpy.data.meshes.new('Stop')
    mesh.from_pydata(verts,[],faces)
    mesh.update()
    tool=bpy.data.objects.new('Stop',mesh)
    bpy.context.collection.objects.link(tool)
    mod=obj.modifiers.new('Travel limit','BOOLEAN')
    mod.operation=operation
    mod.solver='MANIFOLD'
    mod.object=tool
    bpy.context.view_layer.objects.active=obj
    bpy.context.view_layer.update()
    bpy.ops.object.modifier_apply(modifier=mod.name)
    bpy.data.objects.remove(tool,do_unlink=True)
    # Coalesce coincident float32 vertices after the boolean. Recheck the
    # exported solid and edit mask through the ordinary independent checks.
    import bmesh
    bm=bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.remove_doubles(bm,verts=list(bm.verts),dist=0.00001)
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.update()
    return obj
"""
    )
    return code, spec
