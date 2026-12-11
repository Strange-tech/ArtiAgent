"""First exit for a hollow rotating sleeve surrounding a fixed shaft.

All inclusions are tested on mesh material. Search failure means unknown.
The radial bands are conservative: project every boundary triangle clipped
to an axial slab, subtract all its radii, then classify connected survivors.
"""

import math
import numpy as np
from .annular import hits, EPS
from .bounds import inscribed
from .paths import vec
from .pose_error import interval, points
from ..solids import unit


def clip(poly, h, sign):
    if not len(poly):
        return []
    out = []
    for i, a in enumerate(poly):
        b = poly[i - 1]
        x = sign * (a[2] - h)
        y = sign * (b[2] - h)
        if (x >= 0) != (y >= 0):
            out.append(a + (b - a) * x / (x - y))
        if x >= 0:
            out.append(a)
    return out


def radii(poly):
    a = np.asarray(poly)[:, :2]
    b = np.roll(a, -1, axis=0)
    cross = a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]
    high = float(np.linalg.norm(a, axis=1).max())
    if (np.all(cross >= 0) or np.all(cross <= 0)) and np.any(cross != 0):
        return 0.0, high
    v = b - a
    t = np.clip(-(a * v).sum(1) / np.maximum(1e-30, (v * v).sum(1)), 0, 1)
    return float(np.linalg.norm(a + t[:, None] * v, axis=1).min()), high


def bands(mesh, lo, hi):
    tri = mesh.triangles
    lo -= EPS
    hi += EPS
    slab = tri[(tri[:, :, 2].max(1) >= lo) & (tri[:, :, 2].min(1) <= hi)]
    intervals = []
    for t in slab:
        poly = clip(clip(t, lo, 1), hi, -1)
        if len(poly):
            intervals.append(radii(poly))
    start = 0.0
    result = []
    for a, b in sorted(intervals):
        if a - start > 8 * EPS:
            try:
                inscribed(mesh, [(a + start) / 2, 0, (lo + hi) / 2], EPS)
            except ValueError:
                pass
            else:
                result.append([start + 2 * EPS if start else 0.0, a - 2 * EPS])
        start = max(start, b)
    return result


def stop(fixed, z, sign, band, margin, max_gap):
    lo, hi = band
    options = []
    for r in [hi-margin-4*EPS, *np.linspace(lo, hi, 7)[1:-1][::-1]]:
        if min(r - lo, hi - r) < margin:
            continue
        p = np.array([r, 0.0, z])
        for name, m in fixed.items():
            if not (m.bounds[0, 2] - max_gap <= z <= m.bounds[1, 2] + max_gap):
                continue
            q = hits(m.triangles, p, np.array([0.0, 0.0, sign]))
            for v in sorted(
                set(
                    float(sign * (h - z))
                    for h in q[:, 2]
                    if 0 < sign * (h - z) < max_gap
                )
            ):
                a = v + 0.0001
                plane = z + sign * a
                for i, j in bands(m, plane, plane):
                    if i + margin < r < j - margin:
                        options.append(
                            dict(
                                part=name,
                                radius_mm=float(r),
                                height_mm=z,
                                limit_mm=a,
                                plane_mm=plane,
                                band_mm=[i, j],
                            )
                        )
                        break
        if options:
            break
    return min(options, key=lambda x: x["limit_mm"], default=None)


def sleeve(meshes, moving, origin_mm, axis, landmarks_mm, allowed_rad):
    p = vec(origin_mm)
    z = unit(axis)
    x = unit(np.cross(z, np.eye(3)[np.argmin(abs(z))]))
    F = np.column_stack((x, np.cross(z, x), z))
    local = {}
    for name, m in meshes.items():
        a = m.copy()
        a.vertices = (m.vertices - p) @ F
        local[name] = a
    fixed = {n: m for n, m in local.items() if n not in moving}
    pts = (points(landmarks_mm) - p) @ F
    low, high = interval(allowed_rad)
    out = dict(
        method="sleeve_first_exit",
        origin_mm=p.tolist(),
        frame_columns=F.tolist(),
        upper_mm=None,
        reason="no_closed_barrier",
    )
    for name in sorted(moving):
        m = local[name]
        lo, hi = m.bounds[:, 2] + np.array([0.0001, -0.0001])
        if hi - lo <= 0.01:
            continue
        ends = [bands(m, h, h) for h in (lo, hi)]
        if not all(ends):
            continue
        # Try a thin inset. Axial drift of each station must fit the extra
        # length of the fixed solid core on both sides.
        pad = max((hi - lo) * 0.004, 1.5)
        if 2*pad >= hi-lo:
            continue
        l, u = lo + pad, hi - pad
        guides = [bands(m, h, h) for h in (l, u)]
        if not all(guides):
            continue
        radii_m = [a[0][0] + EPS for a in guides]
        if min(radii_m) <= 2 * EPS or any(
            r >= g[0][1] for r, g in zip(radii_m, guides)
        ):
            continue
        for owner, shaft in fixed.items():
            if shaft.bounds[0, 2] > l - pad / 2 or shaft.bounds[1, 2] < u + pad / 2:
                continue
            if np.any(shaft.bounds[0, :2] > 0) or np.any(shaft.bounds[1, :2] < 0):
                continue
            cores = bands(shaft, l - pad / 2, u + pad / 2)
            if not cores or cores[0][0] != 0:
                continue
            R = cores[0][1]
            d = max(radii_m) - R + 4 * EPS
            s = 2 * d / (u - l)
            if not 0 < s < 1:
                continue
            b = 1 - math.sqrt(1 - s * s)
            # In the direction toward the fixed axis the projected radius
            # lies in [r*cos(tilt),r]. This point must enter the solid core.
            if any(max(abs(d - r), abs(d - r * (1 - b))) >= R - EPS for r in radii_m):
                continue
            margin = d + pad * s + max(a[0][1] for a in ends) * b + EPS
            stops = [
                stop(fixed, h, sign, e[0], margin, pad / 2)
                for h, sign, e in zip((lo, hi), (-1, 1), ends)
            ]
            if not all(stops):
                continue
            axial = max(q["limit_mm"] for q in stops) + (hi - lo) * b + max(radii_m) * s
            if axial + EPS >= pad / 2:
                continue
            # The radial first-exit argument is complete above. On every
            # reachable pose the opposite extrema of the two captured rings
            # must remain between the stop planes. Subtract the inequalities:
            # (r1+r2) sin(t) <= gap1+gap2+span*(1-cos(t)).
            # Iterate from the proven radial enclosure, always rounding outward.
            shaft_s = s
            for _ in range(8):
                s = min(s, (sum(q["limit_mm"] for q in stops) + (hi-lo)*b
                            + EPS) / sum(q["radius_mm"] for q in stops))
                b = 1 - math.sqrt(1 - s*s)
            r = np.linalg.norm(pts[:, :2], axis=1)
            xy = d + s * np.maximum(0, np.maximum(l - pts[:, 2], pts[:, 2] - u)) + r * b
            xy += 2 * r * math.sin(max(0, math.tau - (high - low)) / 4)
            dz = np.maximum.reduce(
                [
                    q["limit_mm"]
                    + abs(pts[:, 2] - q["height_mm"]) * b
                    + np.maximum(0, r - q["radius_mm"]) * s
                    for q in stops
                ]
            )
            err = np.hypot(xy, dz) + EPS
            if out["upper_mm"] is None or err.max() < out["upper_mm"]:
                out.update(
                    reason="enclosed",
                    upper_mm=float(err.max()),
                    moving_sleeve=name,
                    shaft=owner,
                    core_radius_mm=R,
                    core_interval_mm=[l - pad / 2, u + pad / 2],
                    station_heights_mm=[l, u],
                    moving_station_radii_mm=radii_m,
                    radial_limit_mm=d,
                    sin_tilt_upper=s,
                    shaft_only_sin_tilt_upper=shaft_s,
                    stops=stops,
                    end_bands_mm=ends,
                    radial_margin_required_mm=margin,
                    axial_core_slack_mm=pad / 2 - axial,
                    landmark_bounds_mm=err.tolist(),
                )
    return out
