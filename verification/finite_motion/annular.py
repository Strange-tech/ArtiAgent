"""First-exit enclosure from two radial stations and an axially captured ring.

All samples are material witnesses. No symmetry, cylindrical contact model,
or interpolation of gaps between sampled directions is assumed. Search for
witnesses is heuristic. Failure to find any of them returns unknown.
"""

import itertools, math
import numpy as np
import trimesh
from scipy.spatial import cKDTree
from .bounds import inscribed
from .pose_error import interval, points
from .paths import vec
from ..solids import unit

EPS = 1e-6


def circle(n):
    a = np.arange(n) * math.tau / n
    return np.column_stack((np.cos(a), np.sin(a), np.zeros(n)))


class Material:
    def __init__(self, m):
        self.m = m
        self.tri = m.triangles
        self.lo = self.tri.min(1)
        self.hi = self.tri.max(1)
        self.tree = cKDTree(m.vertices)

    def ring(self, centers):
        # One winding check plus intersecting interior balls connects all centers.
        try:
            inscribed(self.m, centers[0], EPS)
        except ValueError:
            return None
        limit = float(self.tree.query(centers)[0].min()) + EPS
        for p in centers:
            ids = np.all((self.lo <= p + limit) & (self.hi >= p - limit), axis=1)
            tri = self.tri[ids]
            if len(tri):
                q = trimesh.triangles.closest_point(
                    tri, np.broadcast_to(p, (len(tri), 3))
                )
                limit = min(limit, float(np.linalg.norm(q - p, axis=1).min()))
            if limit <= EPS:
                return None
        if limit - EPS <= np.linalg.norm(centers[1] - centers[0]):
            return None
        return limit - EPS


def hits(tri, p, v):
    # Return actual convex combinations on obstacle triangles. Misses only
    # weaken the bound. Use their measured coordinates, not ideal ray hits.
    if not len(tri):
        return np.empty((0, 3))
    a, b, c = tri.transpose(1, 0, 2)
    u = b - a
    w = c - a
    t = p - a
    h = np.cross(v, w)
    det = (u * h).sum(1)
    q = np.cross(t, u)
    with np.errstate(divide="ignore", invalid="ignore"):
        x = (t * h).sum(1) / det
        y = (q @ v) / det
        ok = (x >= 0) & (y >= 0) & (x + y <= 1) & (np.abs(det) > 1e-12)
    return a[ok] + x[ok, None] * u[ok] + y[ok, None] * w[ok]


def station(m, tri, h, name):
    p = np.array([0.0, 0.0, h])
    try:
        r = inscribed(m, p, EPS) - EPS
    except ValueError:
        return
    slab = tri[(tri[:, :, 2].min(1) <= h) & (tri[:, :, 2].max(1) >= h)]
    witnesses = []
    for v in circle(64):
        q = hits(slab, p, v)
        q = q[(q - p) @ v > 0]
        if len(q):
            witnesses.append(q[np.linalg.norm(q - p, axis=1).argmin()])
    if len(witnesses) < 3:
        return
    q = np.array(witnesses)
    radii = np.linalg.norm(q[:, :2], axis=1)
    best = None
    for cutoff in np.unique(np.quantile(radii, [0.5, 0.85, 0.95, 1])):
        mask = radii <= cutoff + EPS
        b = q[mask]
        a = np.sort(np.arctan2(b[:, 1], b[:, 0]))
        half = float(np.diff(np.r_[a, a[0] + math.tau]).max() / 2) + EPS
        if half >= math.pi / 2:
            continue
        R = float(radii[mask].max() + EPS)
        score = (R - r) / math.cos(half)
        if best is None or score < best["cost"]:
            best = dict(
                part=name,
                h=float(h),
                r=r,
                R=R,
                r_min=float(radii[mask].min() - EPS),
                angle=half,
                dz=float(abs(b[:, 2] - h).max() + EPS),
                cost=score,
                points=b.tolist(),
            )
    return best


def ring_candidates(m):
    # Repeated radii at two end planes suggest a flange. Validate every
    # proposed center on the actual solid, even on non-axisymmetric meshes.
    v = m.vertices
    pairs, counts = np.unique(
        np.round(np.column_stack((np.linalg.norm(v[:, :2], axis=1), v[:, 2])), 5),
        axis=0,
        return_counts=True,
    )
    bands = {}
    for (r, h), count in zip(pairs, counts):
        if count >= 4 and r > EPS:
            bands.setdefault(r, []).append(h)
    for R, levels in bands.items():
        for lo, hi in zip(levels, levels[1:]):
            t = (hi - lo) / 2
            if EPS < t < R:
                for rho in (R - t, 0.85 * R, 0.6 * R):
                    yield float((lo + hi) / 2), float(rho), float(t)


def stops(mat, tri, h, rho, t, name):
    n = 256
    centers = circle(n) * rho
    centers[:, 2] = h
    r = mat.ring(centers)
    if r is None:
        return
    side = {-1: [], 1: []}
    for offset in (0, 0.1 * r, 0.2 * r, -0.1 * r, 0.35 * r):
        for v in circle(12):
            p = v * (rho + offset)
            p[2] = h
            q = hits(tri, p, np.array([0.0, 0.0, 1.0]))
            for sign in side:
                b = q[(q[:, 2] - h) * sign > 0]
                if not len(b):
                    continue
                w = b[np.argmin(abs(b[:, 2] - h))]
                dr = abs(np.linalg.norm(w[:2]) - rho)
                dz = abs(w[2] - h)
                if dr < r and dz < r * 2:
                    side[sign].append((float(dr), float(dz), w.tolist()))
    if not all(side.values()):
        return
    # Shortlist measured points by proximity to the ring.
    return dict(
        part=name,
        h=h,
        rho=rho,
        r=r,
        n=n,
        sides=[sorted(a, key=lambda x: x[1] + x[0] * 0.2)[:32] for a in side.values()],
    )


def axial_options(ring, d, s, b):
    # d bounds transverse displacement at the ring center. After common twist
    # a sampled center is within pi/n in azimuth of each fixed stop.
    rho = ring["rho"]
    drift = d + rho * (math.pi / ring["n"] + b)
    choices = []
    for side in ring["sides"]:
        opts = []
        for dr, dz, q in side:
            lateral = dr + drift
            slack = ring["r"] ** 2 - lateral**2
            if slack <= 0:
                continue
            half = math.sqrt(slack) - rho * s - 2 * EPS
            if half > 0:
                opts.append((dz - half, dz + half, q))
        if not opts:
            return None
        choices.append(opts)
    best = None
    for a, c in itertools.product(*choices):
        e = max(a[0], c[0], 0.0) + EPS
        if e < min(a[1], c[1]) and (best is None or e < best[0]):
            best = e, [a[2], c[2]]
    return best


def enclose(A, B, F, pts, allowed):
    # At first equality of either lateral limit d or axial limit e, all
    # three weak inequalities hold. Starting from identity rules out a flip.
    h, k = A["h"], B["h"]
    span = k - h
    if span <= EPS:
        return
    base = max(A["cost"], B["cost"], EPS)
    for factor in (
        1.01,
        1.025,
        1.04,
        1.06,
        1.09,
        1.13,
        1.18,
        1.25,
        1.35,
        1.5,
        1.75,
        2.0,
        2.5,
        3.0,
    ):
        d = base * factor + EPS
        s = 2 * d / span
        if s >= 1 or d >= min(A["r_min"], B["r_min"]):
            break
        b = 1 - math.sqrt(1 - s * s)
        outside = lambda z: np.maximum(0, np.maximum(h - z, z - k))
        stop = axial_options(F, d + s * outside(F["h"]), s, b)
        if stop is None:
            continue
        e, axial = stop
        margins = []
        for g in (A, B):
            dz = e + b * abs(g["h"] - F["h"]) + g["dz"]
            dist2 = (
                g["R"] ** 2 + d * d - 2 * g["R"] * d * math.cos(g["angle"]) + dz * dz
            )
            margins.append(g["r"] - math.sqrt(max(0.0, dist2)))
        if min(margins) <= EPS:
            continue
        lo, hi = interval(allowed)
        omitted = max(0.0, math.tau - (hi - lo))
        rho = np.linalg.norm(pts[:, :2], axis=1)
        xy = d + s * outside(pts[:, 2]) + rho * b + 2 * rho * math.sin(omitted / 4)
        z = e + b * abs(pts[:, 2] - F["h"]) + rho * s
        errors = np.hypot(xy, z)
        return dict(
            upper_mm=float(errors.max() + EPS),
            radial_limit_mm=d,
            axial_limit_mm=e,
            sin_tilt_upper=s,
            radial_margins_mm=margins,
            axial_obstacles=axial,
            stations=[A, B],
            ring={k: v for k, v in F.items() if k != "sides"},
            landmark_bounds_mm=errors.tolist(),
            omitted_arc_rad=omitted,
        )


def annular(
    meshes,
    moving,
    origin_mm,
    axis,
    landmarks_mm,
    allowed_rad,
    stations=61,
    inverse=False,
):
    if type(stations) != int or not 9 <= stations <= 201:
        raise ValueError("Use 9..201 stations")
    # Inverse motion would move the comparison landmarks. Do not reuse the
    # forward axial/radial decomposition for that different error metric.
    if inverse:
        raise ValueError("Annular enclosure currently tracks moving shafts only")
    p = vec(origin_mm)
    z = unit(axis)
    x = unit(np.cross(z, np.eye(3)[np.argmin(abs(z))]))
    frame = np.column_stack([x, np.cross(z, x), z])
    local = {}
    for name, m in meshes.items():
        a = m.copy()
        a.vertices = (m.vertices - p) @ frame
        local[name] = a
    pts = (points(landmarks_mm) - p) @ frame
    tri = np.vstack([m.triangles for n, m in local.items() if n not in moving])
    gs = []
    fs = []
    for name in sorted(moving):
        m = local[name]
        mat = Material(m)
        lo, hi = m.bounds[:, 2]
        # Crop to obstacles close to this body. Discarding obstacles can only
        # make a valid enclosure harder to find.
        pad = max(m.extents) * 0.12
        near = tri[
            np.all(
                (tri.max(1) >= m.bounds[0] - pad) & (tri.min(1) <= m.bounds[1] + pad),
                axis=1,
            )
        ]
        for h in np.linspace(lo, hi, stations + 2)[1:-1]:
            g = station(m, near, h, name)
            if g and g["cost"] > 0:
                gs.append(g)
        for h, rho, t in itertools.islice(ring_candidates(m), 64):
            mask = (near[:, :, 2].max(1) >= h - 3 * t) & (
                near[:, :, 2].min(1) <= h + 3 * t
            )
            f = stops(mat, near[mask], h, rho, t, name)
            if f:
                fs.append(f)
    out = dict(
        method="annular_first_exit",
        frame_columns=frame.tolist(),
        origin_mm=p.tolist(),
        guide_candidates=len(gs),
        ring_candidates=len(fs),
        upper_mm=None,
        reason="no_closed_barrier",
    )
    gs.sort(key=lambda g: g["h"])
    for a, b in itertools.combinations(gs, 2):
        for f in fs:
            proof = enclose(a, b, f, pts, allowed_rad)
            if proof and (
                out["upper_mm"] is None or proof["upper_mm"] < out["upper_mm"]
            ):
                out.update(proof, reason="enclosed")
    return out
