"""Count connected material using the nesting of oriented boundary shells."""

import trimesh

from .solids import SurfaceDistances, solid


def validate_volume_bound(mesh):
    """A multiply covered surface can be watertight yet overcount material."""
    import math

    box = math.prod(mesh.extents)
    if not math.isfinite(mesh.volume) or mesh.volume > box + max(1e-7, box * 1e-9):
        raise ValueError(
            f"Signed volume {mesh.volume:.6g} exceeds bounding box {box:.6g} mm^3. Check self-overlap and winding before interpreting Boolean results."
        )


def material_components(body):
    shells = list(body.decompose())
    if not shells:
        raise ValueError("Empty material")
    if len(shells) == 1 and shells[0].volume() > 0:
        return [
            dict(
                bounds_mm=list(body.bounding_box()),
                signed_volume_mm3=body.volume(),
                cavities=0,
            )
        ]

    def positive(shell):
        if shell.volume() > 0:
            return shell
        m = shell.to_mesh64()
        return solid(
            trimesh.Trimesh(
                m.vert_properties[:, :3], m.tri_verts[:, ::-1], process=False
            )
        )

    regions = list(map(positive, shells))
    parents = [None] * len(shells)
    distances = SurfaceDistances()
    for i, a in enumerate(regions):
        if a.volume() <= 0:
            raise ValueError("Degenerate shell")
        for j, b in enumerate(regions):
            if i == j or a.volume() > b.volume():
                continue
            x, y = a.bounding_box(), b.bounding_box()
            if any(x[k + 3] < y[k] or y[k + 3] < x[k] for k in range(3)):
                continue
            if distances.gap(a, b) <= 1e-8:
                raise ValueError("Touching or intersecting shells")
            if (a - b).is_empty() and (
                parents[i] is None or b.volume() < regions[parents[i]].volume()
            ):
                parents[i] = j
    result = []
    for i, s in enumerate(shells):
        p = parents[i]
        if (s.volume() > 0) != (p is None or shells[p].volume() < 0):
            raise ValueError("Inconsistent shell orientation or nesting")
        if s.volume() > 0:
            holes = [shells[j] for j, parent in enumerate(parents) if parent == i]
            result.append(
                dict(
                    bounds_mm=list(s.bounding_box()),
                    signed_volume_mm3=s.volume() + sum(h.volume() for h in holes),
                    cavities=len(holes),
                )
            )
    return result
