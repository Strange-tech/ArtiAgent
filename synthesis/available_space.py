"""Finite straight corridors in the joint frame, evaluated on the source at rest."""

import math

import manifold3d as md
import numpy as np

from .local_geometry import checked, length


def corridors(data, *, radius_mm=10, probe_radius_mm=1, start_mm=0):
    stop = length(radius_mm, "radius_mm")
    start = length(start_mm, "start_mm", allow_zero=True)
    r = length(probe_radius_mm, "probe_radius_mm")
    if start >= stop:
        raise ValueError("start_mm must be smaller than radius_mm")
    # Circumscribe a round probe so a narrow chord never hides stock inside
    # the requested radius. The reported obstruction can be slightly early.
    outer = r / math.cos(math.pi / 64)
    cylinder = md.Manifold.cylinder(
        stop - start, outer, circular_segments=64
    ).translate([0, 0, start])
    rows = {}
    for i, axis in enumerate("xyz"):
        for sign in (-1, 1):
            z = sign * np.eye(3)[i]
            x = np.eye(3)[(i + 1) % 3]
            M = np.column_stack((x, np.cross(z, x), z, [0, 0, 0]))
            tube = checked(cylinder.transform(M))
            hits = []
            for name, body in data.bodies.items():
                cut = checked(body ^ tube)
                if cut.is_empty():
                    continue
                interval = sorted(sign * np.reshape(cut.bounding_box(), (2, 3))[:, i])
                hits.append(dict(link=name, extent_mm=[float(t) for t in interval]))
            hits.sort(key=lambda h: h["extent_mm"][0])
            free_to = hits[0]["extent_mm"][0] if hits else stop
            rows[("+" if sign > 0 else "-") + axis] = dict(
                clear_length_mm=None
                if data.invalid_links
                else max(0.0, free_to - start),
                stock=hits,
            )
    return dict(
        **data.metadata(),
        start_mm=start,
        end_mm=stop,
        probe_radius_mm=r,
        polygon_radial_excess_mm=outer - r,
        corridors=rows,
        scope="Each probe spans a finite segment along one local direction. Extents enclose material intersections and may contain gaps. Tangency, moving obstacles, fastener heads, required clearance, and access beyond the segment need separate checks. Include clearance in the probe radius. Missing solids make clear lengths unknown.",
    )
