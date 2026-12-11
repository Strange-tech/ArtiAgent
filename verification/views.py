"""Headless diagnostic projections of the same meshes used by geometry_query."""

import math
from uuid import uuid4

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

from .solids import solid, unit
from .geometry import topology, vector

OPS = (
    "render_assembly",
    "render_joint",
    "render_section",
    "render_collision",
    "render_exploded",
    "render_topology",
)
COLORS = [
    (31, 130, 178),
    (224, 149, 39),
    (36, 163, 135),
    (139, 103, 194),
    (183, 94, 142),
    (92, 125, 154),
]
RED = (221, 30, 51)
INK = (22, 39, 59)


def project(canvas, items, transform, muted=False):
    """Orthographic depth buffer. Each overlay gets its own buffer to reveal buried defects."""
    width, height = canvas.size
    depth = np.full((height, width), -np.inf)
    pixels = np.asarray(canvas).copy()
    light = unit([0.25, -0.45, 0.86])
    for mesh, color in items:
        triangles = transform(mesh.vertices)[mesh.faces]
        lo = np.maximum(0, np.ceil(triangles[:, :, :2].min(1)))
        hi = np.minimum([width - 1, height - 1], np.floor(triangles[:, :, :2].max(1)))
        keep = (hi >= lo).all(1)
        rgb = (0.54 + 0.46 * np.abs(mesh.face_normals[keep] @ light))[:, None] * color
        if muted:
            rgb = rgb * 0.43 + 142
        for tri, low, high, c in zip(
            triangles[keep],
            lo[keep].astype(int),
            hi[keep].astype(int),
            rgb.astype(np.uint8),
        ):
            a, b, e = tri
            u, v = b - a, e - a
            det = u[0] * v[1] - v[0] * u[1]
            if abs(det) < 1e-12:
                continue
            x0, y0 = low
            x1, y1 = high + 1
            x = np.arange(x0, x1) - a[0]
            y = np.arange(y0, y1)[:, None] - a[1]
            r = (x * v[1] - y * v[0]) / det
            t = (y * u[0] - x * u[1]) / det
            z = a[2] + r * u[2] + t * v[2]
            old = depth[y0:y1, x0:x1]
            visible = (r >= -1e-9) & (t >= -1e-9) & (r + t <= 1 + 1e-9) & (z > old)
            old[visible] = z[visible]
            pixels[y0:y1, x0:x1][visible] = c
    canvas.paste(Image.fromarray(pixels))


def view(work, args, source, meta, meshes, notify):
    op = args["op"]
    joint = next((j for j in source["joints"] if j["name"] == args.get("joint")), None)
    if ("joint" in args or op == "render_joint") and not joint:
        raise ValueError("Specify a source joint by name")
    if op == "render_section" and not joint and "origin_mm" not in args:
        raise ValueError("Section needs origin_mm or joint")
    normal = unit(
        args.get(
            "direction",
            joint["axis"]
            if joint and op == "render_section"
            else [1, -1, 0.65]
            if op != "render_section"
            else [0, 0, 1],
        )
    )
    up = [0, 0, 1] if abs(normal[2]) < 0.98 else [0, 1, 0]
    x = unit(np.cross(up, normal))
    basis = np.stack((x, np.cross(normal, x), normal), axis=1)
    center = args.get("origin_mm", joint["origin_mm"] if joint else None)
    radius = args.get("radius_mm")
    overlay = None
    edges = []
    note = "Rest pose"
    extra = {}
    if op == "render_collision":
        if len(meshes) != 2 or set(meshes) & set(meta.get("rejected", [])):
            raise ValueError("Collision needs two accepted solids")
        a, b = map(solid, meshes.values())
        cut = a ^ b
        if cut.is_empty() or cut.volume() <= 0:
            raise ValueError("No positive overlap in this pose")
        m = cut.to_mesh64()
        overlay = trimesh.Trimesh(m.vert_properties[:, :3], m.tri_verts, process=False)
        extra["overlap_mm3"] = float(cut.volume())
        note = f"Red overlay   |   intersection {cut.volume():.4g} mm^3"
        focus = overlay.bounds
    elif op == "render_topology":
        if len(meshes) != 1:
            raise ValueError("Topology view needs one mesh")
        t = topology(next(iter(meshes.values())), offset=args.get("offset", 0))
        edges = t["bad_edges_mm"]
        if not edges:
            raise ValueError("No bad edges on this page")
        focus = np.asarray(edges).reshape(-1, 3)
        note = f"Red markers   |   {len(edges)} of {t['bad_edge_count']} invalid edges"
        extra["bad_edges_mm"] = edges
    elif op == "render_exploded":
        # A row along the screen horizontal avoids coincident part centroids.
        cursor = 0.0
        for mesh in meshes.values():
            q = mesh.vertices @ x
            mesh.apply_translation(x * (cursor - q.min()))
            cursor += np.ptp(q) * 1.08 + 2
        note = "Separated for inspection only. No assembly order implied."
        center = None
    if overlay is not None or edges:
        center = focus.mean(0) if center is None else center
        if radius is None:
            radius = max(2.0, np.linalg.norm(np.ptp(focus, axis=0)) * 0.8)
    pts = np.vstack([m.vertices for m in meshes.values()]) @ basis
    center = (
        vector(center)
        if center is not None
        else ((pts.min(0) + pts.max(0)) / 2) @ basis.T
    )
    if radius is None:
        radius = (
            25
            if joint
            else max(1.0, np.abs(pts[:, :2] - (center @ basis)[:2]).max() * 1.08)
        )
    radius = float(radius)
    if not math.isfinite(radius) or not 0.001 <= radius <= 1e6:
        raise ValueError("Invalid radius_mm")
    scale = 298 / radius

    def project_xyz(v):
        return ((np.asarray(v) - center) @ basis) * [scale, -scale, 1] + [380, 310, 0]

    items = [(m, COLORS[i % len(COLORS)]) for i, m in enumerate(meshes.values())]
    canvas = Image.new("RGB", (760, 620), "#f3f6fa")
    d = ImageDraw.Draw(canvas)
    if op == "render_section":
        note = "Plane contours   |   line width is schematic"
        count = 0
        for mesh, color in items:
            lines = trimesh.intersections.mesh_plane(mesh, normal, center)
            for line in project_xyz(lines):
                d.line(line[:, :2].ravel().tolist(), fill=color, width=2)
            count += len(lines)
        extra["section_segments"] = count
    else:
        project(canvas, items, project_xyz, overlay is not None or bool(edges))
        if overlay is not None:
            project(canvas, [(overlay, RED)], project_xyz)
        for edge in edges:
            line = project_xyz(edge)[:, :2]
            d.line(line.ravel().tolist(), fill=RED, width=4)
            a, b = line.mean(0)
            d.ellipse((a - 7, b - 7, a + 7, b + 7), outline=RED, width=2)
        if op == "render_joint":
            a, b = project_xyz(joint["origin_mm"])[:2]
            d.ellipse((a - 6, b - 6, a + 6, b + 6), outline=RED, width=3)
            end = project_xyz(
                vector(joint["origin_mm"]) + unit(joint["axis"]) * radius * 0.6
            )[:2]
            d.line([a, b, *end], fill=RED, width=3)
            note = "Red overlay   |   joint origin and positive axis"
    img = Image.new("RGB", (1060, max(744, 180 + 26 * len(items))), "white")
    img.paste(canvas, (20, 86))
    d = ImageDraw.Draw(img)

    def label(x, y, text, size=17, color=INK):
        d.text((x, y), text, fill=color, font=ImageFont.load_default(size=size))

    title = op.removeprefix("render_").title() + (
        "   /   " + joint["name"] if joint else ""
    )
    label(20, 15, title, 29)
    label(20, 55, note, 18, RED if overlay is not None or edges else INK)
    label(802, 94, meta.get("build", "Source"), 19)
    for i, (name, (_, color)) in enumerate(zip(meshes, items)):
        y = 138 + i * 26
        d.rectangle((803, y, 816, y + 13), fill=color)
        label(
            826, y - 3, name[:22] + (" *" if name in meta.get("rejected", []) else "")
        )
    y = 162 + len(items) * 26
    if meta.get("rejected"):
        label(802, y, "Partial build. * rejected mesh", 15, RED)
    if "current" in meta and meta["current"] is None:
        label(802, y + 24, "Historical build", 15, RED)
    if meta.get("current") is False:
        label(802, y + 24, "Earlier revision", 15, RED)
    for i, (name, v) in enumerate(
        [
            ("Center (mm)", center),
            ("Screen right", basis[:, 0]),
            ("Screen up", basis[:, 1]),
            ("Toward viewer", normal),
        ]
    ):
        label(802, img.height - 240 + i * 52, name, 15)
        label(802, img.height - 219 + i * 52, ", ".join(f"{n:.3g}" for n in v), 16)
    bar = 10 ** math.floor(math.log10(120 / scale))
    bar *= max(v for v in (1, 2, 5) if v * bar * scale <= 120)
    d.line((24, 723, 24 + bar * scale, 723), fill=INK, width=3)
    label(34 + bar * scale, 712, f"{bar:g} mm")
    label(385, 712, "Orthographic diagnostic view", 15)
    folder = work / "views"
    folder.mkdir(exist_ok=True)
    if folder.resolve().parent != work:
        raise ValueError("Views must remain in workspace")
    path = folder / (op + "-" + uuid4().hex[:10] + ".png")
    img.save(path)
    if notify:
        notify(path)
    return dict(
        meta,
        op=op,
        parts=list(meshes),
        image=str(path),
        queued_for_model=bool(notify),
        center_mm=center.tolist(),
        radius_mm=radius,
        toward_viewer=normal.tolist(),
        **extra,
    )


def diagnostics(work, report, notify):
    from .geometry import query

    checks = report["checks"]
    requests = [
        dict(op="render_topology", parts=[c["part"]])
        for c in checks
        if c.get("topology", {}).get("bad_edge_count")
    ][:1]
    hits = [p for c in checks for p in c.get("intersections", [])]
    if hits:
        requests.append(
            dict(
                op="render_collision",
                parts=max(hits, key=lambda p: p["overlap_mm3"])["parts"],
            )
        )
        if len(requests) == 1:
            hit = max(hits, key=lambda p: p["overlap_mm3"])
            bounds = np.asarray(hit["bounds_mm"]).reshape(2, 3)
            requests.append(
                dict(
                    op="render_section",
                    parts=hit["parts"],
                    origin_mm=bounds.mean(0).tolist(),
                    direction=np.eye(3)[np.argmin(np.ptp(bounds, axis=0))].tolist(),
                    radius_mm=max(2.0, float(np.ptp(bounds, axis=0).max())),
                )
            )
    if not requests and report.get("renders"):
        requests.append(dict(op="render_assembly"))
    results = []
    for request in requests:
        try:
            results.append(query(work, dict(domain="build", **request), notify=notify))
        except Exception as exc:
            results.append(dict(**request, visual_error=str(exc)))
    return results
