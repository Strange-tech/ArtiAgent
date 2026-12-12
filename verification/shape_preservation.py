"""Compare actual assembled rest geometry with the immutable virtual source.

A fixed view window and common rays keep the score independent of candidate size.
Depth changes see relief inside the outline. A separate global projection catches
protrusions outside the sampled window. All scores are diagnostics, never passes.
"""

import manifold3d as md
import numpy as np

from verification.finite_motion.coverage import joint_data
from verification.preflight import link_body
from verification.solids import solid

VIEWS = [
    (0, 0, 1),
    (0, 1, 0),
    (1, 0, 0),
    (1, 1, 1),
    (1, -1, 1),
    (-1, 1, 1),
    (-1, -1, 1),
]


def checked(m):
    if m.status() != md.Error.NoError:
        raise ValueError("Invalid appearance boolean")
    return m


def depths(m, rays, reach):
    result = np.full((len(rays), 2), np.nan)
    for i, (x, y) in enumerate(rays):
        hits = m.ray_cast([x, y, -reach], [x, y, reach])
        if hits:
            result[i] = [hits[0].position[2], hits[-1].position[2]]
    return result


def compare(original, candidate, pivot, half_width, samples=65):
    if not (np.isfinite(half_width) and half_width > 0 and 3 <= samples <= 151):
        raise ValueError("Invalid appearance sampling window")
    a, b = map(checked, (original, candidate))
    if a.is_empty() or b.is_empty():
        raise ValueError("Need two complete assemblies")
    add, cut = checked(b - a), checked(a - b)
    grid = ((np.arange(samples) + 0.5) / samples * 2 - 1) * half_width
    rays = np.stack(np.meshgrid(grid, grid), axis=-1).reshape(-1, 2)
    rows = []
    for axis in VIEWS:
        z = np.array(axis) / np.linalg.norm(axis)
        x = np.cross(z, np.eye(3)[np.argmin(abs(z))])
        x /= np.linalg.norm(x)
        f = np.stack([x, np.cross(z, x), z])
        t = np.column_stack([f, -f @ np.asarray(pivot)])
        u, v = [checked(m.transform(t)) for m in (a, b)]
        reach = 1 + max(abs(h) for m in (u, v) for h in m.bounding_box())
        p, q = u.project(), v.project()
        area = (p - q).area() + (q - p).area()
        d, e = depths(u, rays, reach), depths(v, rays, reach)
        # Count each changed pixel once per side. Silhouette changes count even
        # when exactly one assembly has a surface on the sampled ray.
        change = (np.isfinite(d) != np.isfinite(e)) | (np.abs(d - e) > 1.0)
        rows.append(
            dict(
                axis=list(axis),
                silhouette_xor_mm2=float(area),
                visible_change_fraction=float(change.mean()),
            )
        )
    return dict(
        reference="original virtual assembly at rest including fixed links",
        half_width_mm=float(half_width),
        samples_per_side=samples,
        depth_threshold_mm=1.0,
        views=rows,
        visible_change_pct=100
        * float(np.mean([r["visible_change_fraction"] for r in rows])),
        mean_silhouette_xor_mm2=float(np.mean([r["silhouette_xor_mm2"] for r in rows])),
        added_cm3=add.volume() / 1000,
        removed_cm3=cut.volume() / 1000,
        edited_cm3=(add.volume() + cut.volume()) / 1000,
    )


def measure(work, meshes, source, joint, initial_box, samples=65):
    _, p, _ = joint_data(source, joint)
    # Never crop away candidate stock in the global silhouettes or solid differences.
    size = 2 * np.ptp(np.asarray(initial_box), axis=0).max()

    def combine(parts):
        return checked(md.Manifold.batch_boolean(list(parts), md.OpType.Add))

    a = combine(link_body(work, info) for info in source["links"].values())
    b = combine(solid(m) for m in meshes.values())
    return compare(a, b, p, size, samples)


def global_change(work, meshes, source):
    """Seven fixed world views, normalized by source projected areas.

    Sum projected symmetric differences before dividing, so tiny edge-on
    projections do not dominate. An unchanged outline can hide internal edits.
    """

    def union(items):
        return checked(md.Manifold.batch_boolean(list(items), md.OpType.Add))

    a = union(link_body(work, info) for info in source["links"].values())
    b = union(solid(mesh) for mesh in meshes.values())
    rows = []
    for axis in VIEWS:
        z = np.array(axis, float) / np.linalg.norm(axis)
        x = np.cross(z, np.eye(3)[np.argmin(abs(z))])
        x /= np.linalg.norm(x)
        transform = np.column_stack(([x, np.cross(z, x), z], np.zeros(3)))
        p, q = [checked(m.transform(transform)).project() for m in (a, b)]
        delta = (p - q).area() + (q - p).area()
        rows.append(dict(view=list(axis), source_mm2=p.area(), change_mm2=delta))
    if a.volume() <= 0 or b.volume() <= 0 or min(r["source_mm2"] for r in rows) <= 0:
        raise ValueError("Appearance requires nonempty assemblies")
    return dict(
        status="measured",
        views=rows,
        silhouette_pct=100
        * sum(r["change_mm2"] for r in rows)
        / sum(r["source_mm2"] for r in rows),
        worst_view_pct=max(100 * r["change_mm2"] / r["source_mm2"] for r in rows),
        solid_xor_pct=100
        * (checked(a - b).volume() + checked(b - a).volume())
        / a.volume(),
        scope="Assembled rest pose. Seven projected outlines and occupied volume. Inspect details and moving poses separately.",
    )
