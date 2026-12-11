"""Extract nominal opposing planar patches for a conditional instantaneous cone."""

import numpy as np

from verification.mobility import mobility

from .solids import overlap, solid


def clip(poly, triangle, n):
    # Clip by the three inward edge half-spaces in the triangle plane.
    for a, b in zip(triangle, np.roll(triangle, -1, axis=0)):
        if not len(poly):
            break
        inward = np.cross(n, b - a)
        out = []
        for p, q in zip(poly, np.roll(poly, -1, axis=0)):
            dp, dq = (p - a) @ inward, (q - a) @ inward
            if dp >= 0:
                out.append(p)
            if (dp >= 0) != (dq >= 0):
                out.append(p + (q - p) * (dp / (dp - dq)))
        poly = np.asarray(out)
    return poly


def contacts(
    meshes, plan, source, joint, moving, plane_tolerance_mm=1e-6, one_way=False
):
    j = next((x for x in source["joints"] if x["name"] == joint), None)
    moving = set(moving)
    if (
        not j
        or j["type"] not in ("revolute", "continuous")
        or not moving
        or not moving < meshes.keys()
        or not 0 <= plane_tolerance_mm < 1
        or j["parent"] in {plan["parts"][n] for n in moving}
        or j["child"] not in {plan["parts"][n] for n in moving}
    ):
        raise ValueError(
            "Specify a child group, grounded parent and planar matching tolerance"
        )
    rows = {}
    for a in sorted(moving):
        m = meshes[a]
        for b in sorted(meshes.keys() - moving):
            f = meshes[b]
            if overlap(solid(m), solid(f)) > 1e-7:
                raise ValueError("Rest intersection prevents contact inference")
            lo = f.triangles.min(axis=1) - plane_tolerance_mm
            hi = f.triangles.max(axis=1) + plane_tolerance_mm
            for t, n in zip(m.triangles, m.face_normals):
                hits = np.flatnonzero(((lo <= t.max(0)) & (hi >= t.min(0))).all(axis=1))
                for i in hits:
                    normal = f.face_normals[i]
                    if normal @ n > -1 + 1e-10:
                        continue
                    if (
                        np.max(abs((t - f.triangles[i, 0]) @ normal))
                        > plane_tolerance_mm
                    ):
                        continue
                    poly = clip(t, f.triangles[i], normal)
                    if (
                        len(poly) < 3
                        or np.linalg.norm(
                            np.cross(
                                poly - poly[0], np.roll(poly, -1, axis=0) - poly[0]
                            ).sum(0)
                        )
                        < 1e-12
                    ):
                        continue
                    for p in poly:
                        rows[tuple(np.round(np.r_[p, normal], 10))] = dict(
                            point_mm=p.tolist(), normal=normal.tolist(), parts=[a, b]
                        )
    points = list(rows.values())
    cone = mobility(points, j["axis"], j["origin_mm"], one_way=one_way)
    return dict(
        status="unknown",
        contact_count=len(points),
        contacts=points[:64],
        cone=cone,
        moving=sorted(moving),
        fixed=sorted(meshes.keys() - moving),
        plane_tolerance_mm=plane_tolerance_mm,
        scope="Approximate coplanar patches only. Edges, curved contacts, clearance and changes of active set can invalidate this cone. Never a finite-motion verdict.",
    )
