"""Conservative rectangular packing and independent, named 3MF build objects."""

import html
import itertools
import zipfile

import numpy as np
import trimesh

from .plate_preview import draw_plate
from .printing import print_mesh
from modeling.export import save


_BED_EPS_MM = 1e-4


def settings(plan):
    bed = plan.get("bed_mm")
    provisional = bed is None or bool(plan.get("bed_provisional", False))
    bed = np.asarray([256, 256, 256] if bed is None else bed, dtype=float)
    margin = float(plan.get("plate_margin_mm", 5))
    gap = float(plan.get("part_spacing_mm", 5))
    if (
        bed.shape != (3,)
        or not np.isfinite(bed).all()
        or not np.isfinite([margin, gap]).all()
        or min(bed) <= 0
        or margin < 0
        or gap <= 0
        or 2 * margin >= min(bed[:2])
    ):
        raise ValueError(
            "Need positive bed XYZ, usable margin and positive part spacing"
        )
    return bed, margin, gap, provisional


def fits(size, bed, margin):
    x, y, z = size
    w, h = bed[:2] - 2 * margin
    return z <= bed[2] + 1e-6 and (
        (x <= w + 1e-6 and y <= h + 1e-6) or (y <= w + 1e-6 and x <= h + 1e-6)
    )


def support(mesh):
    """Uniform-density centre projection strictly inside the flat contact hull."""
    on_bed = mesh.triangles[:, :, 2].max(axis=1) <= mesh.bounds[0, 2] + _BED_EPS_MM
    area = float(mesh.area_faces[on_bed].sum())
    xy = mesh.triangles[on_bed, :, :2].reshape(-1, 2) - mesh.center_mass[:2]
    xy = xy[np.linalg.norm(xy, axis=1) > 1e-8]
    if not len(xy) or area <= 1e-8:
        return area, False
    angles = np.sort(np.arctan2(xy[:, 1], xy[:, 0]))
    # Points in one closed half-plane cannot strictly surround the centre.
    gaps = np.diff(np.r_[angles, angles[0] + 2 * np.pi])
    return area, bool(gaps.max() < np.pi - 1e-9)


def bed_yaw(mesh, bed, margin):
    """Try in-plane rotations without changing the face touching the bed."""
    x, y = mesh.vertices[:, :2].T
    z = float(mesh.extents[2])
    best = None
    for degrees in range(90):
        c, s = np.cos(np.deg2rad(degrees)), np.sin(np.deg2rad(degrees))
        w, h = np.ptp(c * x - s * y), np.ptp(s * x + c * y)
        rank = (not fits([w, h, z], bed, margin), round(float(w * h), 4), degrees)
        if best is None or rank < best:
            best = rank
    return not best[0], best[2]


def _directions(mesh):
    """Principal directions first, then large planar faces in deterministic order."""
    yield from ([0, 0, 0], [180, 0, 0], [90, 0, 0], [-90, 0, 0], [0, 90, 0], [0, -90, 0])
    normals, indices, inverse = np.unique(
        mesh.face_normals.round(5), axis=0, return_index=True, return_inverse=True
    )
    area = np.bincount(inverse.ravel(), weights=mesh.area_faces)
    for i in np.argsort(-area, kind="stable")[:10]:
        if np.linalg.norm(normals[i]):
            rot = trimesh.geometry.align_vectors(mesh.face_normals[indices[i]], [0, 0, -1])
            yield np.rad2deg(trimesh.transformations.euler_from_matrix(rot)).tolist()


def _pose_metrics(placed, parts, up, angle, bed, margin, explicit):
    contact, stable = support(placed)
    if explicit and fits(placed.extents, bed, margin):
        can_fit, yaw = True, 0
    else:
        can_fit, yaw = bed_yaw(placed, bed, margin)
    # Every member gets the unit's single Z translation. Bed yaw preserves Z.
    starts = {name: float(np.min(part.vertices @ up)) for name, part in parts.items()}
    bottom = min(starts.values())
    starts = {name: z - bottom for name, z in starts.items()}
    # A screening proxy only. No allowance for intervening geometry, bridges
    # or support removal. The slicer and verification checks stay independent.
    nz = placed.face_normals[:, 2]
    z = placed.triangles_center[:, 2] - placed.bounds[0, 2]
    down = (nz < -np.sqrt(0.5) - 1e-10) & (z > _BED_EPS_MM)
    area = placed.area_faces[down]
    return dict(
        rotation_xyz_deg=[angle[0], angle[1], angle[2] + (yaw if can_fit else 0)],
        explicit=explicit, fits=bool(can_fit), stable=stable,
        contact_mm2=contact, height_mm=float(placed.extents[2]),
        member_min_z_mm=starts, floating_count=sum(z > _BED_EPS_MM for z in starts.values()),
        overhang_area_mm2=float(area.sum()),
        overhang_moment_mm3=float(np.sum(area * -nz[down] * z[down])),
    )


def _pose_score(row, span):
    # Compare relative to the same unit size in every pose, suppressing
    # float32 STL noise. Contact area alone must not dominate overhang risk.
    return (
        row["fits"], row["stable"], -row["floating_count"],
        -round(row["overhang_moment_mm3"] / span**3, 6),
        -round(row["overhang_area_mm2"] / span**2, 6),
        -round(max(row["member_min_z_mm"].values()) / span, 6),
        -round(row["height_mm"] / span, 6),
        round(row["contact_mm2"] / span**2, 6),
    )


def orientations(meshes, plan, *, members=None, alternatives=None):
    """Rank unit poses for slicing. Explicit poses keep their bed-facing side."""
    explicit = plan.get("print_rotation_deg", {})
    if not isinstance(explicit, dict) or not explicit.keys() <= plan["parts"].keys():
        raise ValueError("Unknown part in print_rotation_deg")
    bed, margin, _, _ = settings(plan)
    chosen = {}
    for name, mesh in meshes.items():
        names = plan.get("unit_members", {}).get(name, [name])
        if len(names) == 1:
            parts = {name: mesh}
        elif members is not None:
            parts = {n: members[n] for n in names}
        else:
            # Older repack callers have only the concatenated unit. Do not
            # infer names from the order of connected shells.
            parts = {f"shell-{i}": m for i, m in enumerate(mesh.split(only_watertight=False))}
        fixed = name in explicit
        angles = [explicit[name]] if fixed else _directions(mesh)
        seen = set()
        candidates = []
        for angle in angles:
            placed = print_mesh(mesh, angle)
            up = trimesh.transformations.euler_matrix(*np.deg2rad(angle), axes="sxyz")[2, :3]
            key = tuple(up.round(8))
            if key in seen:
                continue
            seen.add(key)
            candidates.append(_pose_metrics(placed, parts, up, angle, bed, margin, fixed))
        span = float(np.linalg.norm(mesh.extents))
        candidates.sort(key=lambda row: _pose_score(row, span), reverse=True)
        chosen[name] = candidates[0]["rotation_xyz_deg"].copy()
        if alternatives is not None:
            alternatives[name] = candidates[:3]
    return chosen


def subtract(free, used):
    """Split all intersecting free rectangles and prune contained rectangles."""
    x, y, X, Y = used
    pieces = set()
    for a, b, A, B in free:
        if X <= a or x >= A or Y <= b or y >= B:
            pieces.add((a, b, A, B))
            continue
        if a < x:
            pieces.add((a, b, x, B))
        if X < A:
            pieces.add((X, b, A, B))
        if b < y:
            pieces.add((a, b, A, y))
        if Y < B:
            pieces.add((a, Y, A, B))
    return sorted(
        r
        for r in pieces
        if not any(
            q != r and q[0] <= r[0] and q[1] <= r[1] and q[2] >= r[2] and q[3] >= r[3]
            for q in pieces
        )
    )


def pack(sizes, bed, margin, gap):
    """Try several deterministic size orders with 0/90 degree bed yaw."""

    def attempt(order):
        spaces, plates = [], []
        empty = [(margin, margin, bed[0] - margin + gap, bed[1] - margin + gap)]
        for name in order:
            w, h, _ = sizes[name]
            choices = []
            for i, free in enumerate(spaces + [empty]):
                for x, y, X, Y in free:
                    for yaw, dx, dy in ((0, w, h), (90, h, w)):
                        dw, dh = X - x - dx - gap, Y - y - dy - gap
                        if min(dw, dh) >= -1e-6:
                            choices.append(
                                (i, min(dw, dh), max(dw, dh), y, x, yaw, dx, dy)
                            )
            if not choices:
                raise ValueError(f"{name} does not fit a fresh plate")
            i, _, _, y, x, yaw, dx, dy = min(choices)
            if i == len(plates):
                spaces.append(empty)
                plates.append([])
            spaces[i] = subtract(spaces[i], (x, y, x + dx + gap, y + dy + gap))
            plates[i].append(
                {
                    "part": name,
                    "yaw_deg": yaw,
                    "xy_mm": [x, y],
                    "size_mm": [dx, dy, sizes[name][2]],
                }
            )
        return plates

    orders = [
        sorted(sizes, key=lambda n: (-metric(*sizes[n][:2]), n))
        for metric in (lambda w, h: w * h, max, min, lambda w, h: w, lambda w, h: h)
    ]
    return min((attempt(order) for order in orders), key=len)


def positioned(mesh, item):
    m = mesh.copy()
    if item["yaw_deg"]:
        m.vertices = np.column_stack(
            (-m.vertices[:, 1], m.vertices[:, 0], m.vertices[:, 2])
        )
    return m.apply_translation(np.r_[item["xy_mm"], 0.0] - m.bounds[0])


def verify_layout(items, meshes, bed, margin, gap):
    boxes = []
    for item in items:
        m = positioned(meshes[item["part"]], item)
        lo, hi = m.bounds
        if (
            abs(lo[2]) > 1e-5
            or hi[2] > bed[2] + 1e-5
            or min(lo[:2]) < margin - 1e-5
            or np.any(hi[:2] > bed[:2] - margin + 1e-5)
        ):
            raise ValueError("Plate bounds violation")
        boxes.append((lo[:2], hi[:2]))
    for (a, A), (b, B) in itertools.combinations(boxes, 2):
        if np.maximum(b - A, a - B).max() < gap - 1e-5:
            raise ValueError("Plate spacing violation")


def write_3mf(path, items, meshes):
    # Keep STL coordinates intact. A Core 3MF build transform places each object.
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr(
            "[Content_Types].xml",
            '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
            '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
            '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>',
        )
        z.writestr(
            "_rels/.rels",
            '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>',
        )
        with z.open("3D/3dmodel.model", "w") as f:
            f.write(
                b'<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><resources>'
            )
            for i, item in enumerate(items, 1):
                name = item["part"]
                m = meshes[name]
                f.write(
                    f'<object id="{i}" type="model" name="{html.escape(name)}"><mesh><vertices>'.encode()
                )
                for x, y, z in m.vertices:
                    f.write(
                        f'<vertex x="{x:.15f}" y="{y:.15f}" z="{z:.15f}"/>'.encode()
                    )
                f.write(b"</vertices><triangles>")
                for a, b, c in m.faces:
                    f.write(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>'.encode())
                f.write(b"</triangles></mesh></object>")
            f.write(b"</resources><build>")
            for i, item in enumerate(items, 1):
                m = meshes[item["part"]]
                lo, hi = m.bounds
                x, y = item["xy_mm"]
                if item["yaw_deg"]:
                    matrix = "0 1 0 -1 0 0 0 0 1"
                    dx, dy = x + hi[1], y - lo[0]
                else:
                    matrix = "1 0 0 0 1 0 0 0 1"
                    dx, dy = x - lo[0], y - lo[1]
                transform = f"{matrix} {dx:.12f} {dy:.12f} {-lo[2]:.12f}"
                f.write(f'<item objectid="{i}" transform="{transform}"/>'.encode())
            f.write(b"</build></model>")


def layout(folder, meshes, plan):
    bed, margin, gap, provisional = settings(plan)
    sizes = {n: m.extents.tolist() for n, m in meshes.items()}
    excluded = {n: s for n, s in sizes.items() if not fits(s, bed, margin)}
    groups = pack(
        {n: s for n, s in sizes.items() if n not in excluded}, bed, margin, gap
    )
    missing = sorted(set(plan["parts"]) - meshes.keys())
    plates = []
    for i, items in enumerate(groups, 1):
        verify_layout(items, meshes, bed, margin, gap)
        name = f"plate-{i:02d}.3mf"
        write_3mf(folder / name, items, meshes)
        entry = {"file": name, "items": items}
        plates.append(entry)
        preview = (folder / name).with_suffix(".svg")
        try:
            draw_plate(
                preview,
                bed,
                margin,
                [
                    (item["part"], positioned(meshes[item["part"]], item))
                    for item in items
                ],
            )
            entry["preview"] = preview.name
        except (ValueError, OSError, RuntimeError, ArithmeticError) as exc:
            entry["preview_error"] = str(exc)
    zero, unstable = [], []
    for plate in plates:
        for item in plate["items"]:
            n = item["part"]
            item["members"] = plan.get("unit_members", {}).get(n, [n])
            area, stable = support(meshes[n])
            item["contact_mm2"] = area
            item["uniform_center_inside_contact"] = stable
            if not stable:
                unstable.append(n)
            item["rotation_xyz_deg"] = plan.get("print_rotation_deg", {}).get(
                n, [0, 0, 0]
            )
            if item["contact_mm2"] <= 1e-8:
                zero.append(n)
    status = (
        "fail"
        if excluded or zero
        else "unknown"
        if provisional or missing or unstable
        else "pass"
    )
    result = {
        "stage": "plate_layout",
        "status": status,
        "bed_mm": bed.tolist(),
        "provisional_bed": provisional,
        "margin_mm": margin,
        "spacing_mm": gap,
        "plates": plates,
        "missing": missing,
        "no_flat_contact": zero,
        "check_support": unstable,
        "unplaced_size_mm": excluded,
        "scope": "Rectangular bed and XY envelopes. Check support, adhesion, keep-outs, brim and printer profile in slicer.",
    }
    save(folder / "layout.json", result)
    return result
