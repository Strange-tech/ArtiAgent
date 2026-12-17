"""Find editable envelopes for a bearing or a sliding guide in the joint frame.

Only the *envelope* and its overlap with existing stock are screened. The
designer still has to partition it between parts, retain connected load paths
and verify travel and assembly. A failed finite search does not prove absence.
"""

import math
from collections import Counter

import manifold3d as md
import numpy as np

from verification.preflight import link_region

from .local_geometry import checked, length


def _box(body):
    return np.reshape(body.bounding_box(), (2, 3))


def _envelope(xy, lo, hi, radius, pivot, *, inside=False):
    if pivot:
        # Circumscribe for containment and inscribe for positive stock evidence.
        r = radius if inside else radius / math.cos(math.pi / 48)
        return md.Manifold.cylinder(hi - lo, r, circular_segments=48).translate(
            [*xy, lo]
        )
    return md.Manifold.cube([2 * radius, 2 * radius, hi - lo]).translate(
        [xy[0] - radius, xy[1] - radius, lo]
    )


def _area_patches(section):
    # Manifold can decompose an empty intersection into one empty section.
    # Its bounds are ±DBL_MAX, so even a finite-coordinate check misses it.
    for patch in section.decompose():
        if not patch.is_empty() and 0 < patch.area() < math.inf:
            yield patch


def _guide_centres(stock, window, z, minimum):
    """Seed offset guide lines near facing stock, including separate rails.

    Dilate actual material sections. The middle and quarter points of the
    resulting patches are proposals only. Full 3-D Booleans below reject holes,
    obstructed intervals, thin windows and disconnected support guesses.
    """
    a, b = (body.slice(z) for body in stock.values())
    area = window.slice(z).offset(-minimum)
    seen = set()
    for r in (minimum, 2 * minimum, 4 * minimum):
        patches = a.offset(r) ^ b.offset(r) ^ area
        for patch in sorted(_area_patches(patches), key=lambda p: -p.area())[:8]:
            low, high = np.reshape(patch.bounds(), (2, 2))
            mid = (low + high) / 2
            spread = (high - low) * 0.3
            candidates = [mid]
            for axis in np.eye(2):
                # A U-shaped contact patch can have an empty bounding-box
                # centre. Across its middle, separate the two side walls.
                size = axis * (high - low) + (1 - axis) * (minimum / 10)
                strip = md.CrossSection.square(size, center=True).translate(mid)
                for piece in _area_patches(patch ^ strip):
                    candidates.append(np.reshape(piece.bounds(), (2, 2)).mean(axis=0))
                candidates.extend([mid + axis * spread, mid - axis * spread])
            for pt in candidates:
                key = tuple(np.round(pt / (minimum * 0.4)))
                if key not in seen:
                    seen.add(key)
                    yield pt
                    if len(seen) >= 24:
                        return


def _spans(stock, pivot, wall):
    (a, b), (c, d) = [_box(s)[:, 2] for s in stock.values()]
    if not pivot:
        yield max(a, c), min(b, d)
        return
    # Try full axial stock, then a short bridge between adjacent bearing seats.
    yield min(a, c), max(b, d)
    if c < a:
        a, b, c, d = c, d, a, b
    if b < c:
        yield max(a, b - 2 * wall), min(d, c + 2 * wall)
    else:
        yield c, min(b, d)


def _access(data, window, xy, lo, hi, r, pivot):
    """Test the minimum core plus gap beyond each seat, to the scene boundary."""
    extents = np.stack([_box(body)[:, 2] for body in data.bodies.values()])
    open_ends, blocked, cuts = [], {}, {}
    for side, a, b in (
        ("-z", min(extents.min(), lo) - 1, lo),
        ("+z", hi, max(extents.max(), hi) + 1),
    ):
        tool = _envelope(xy, a, b, r, pivot)
        for name, body in data.bodies.items():
            hit = checked(body ^ tool)
            if hit.is_empty():
                continue
            if (
                name in (data.joint["parent"], data.joint["child"])
                and checked(hit - window).volume() <= 1e-8
            ):
                cuts.setdefault(side, []).append(name)
                continue
            blocked.setdefault(side, []).append(name)
        if side not in blocked:
            open_ends.append(side)
    return dict(
        open_ends=open_ends,
        blocked_by=blocked,
        requires_cut=cuts,
        access_half_size_mm=float(r),
    )


def _anchor_evidence(cut):
    # A bounding-box centre may lie in air. A face centroid lies on the
    # boundary of the intersection, possibly on the clipping envelope.
    mesh = cut.to_mesh64()
    triangles = mesh.vert_properties[mesh.tri_verts, :3]
    normals = np.cross(
        triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]
    )
    point = triangles[np.argmax(np.linalg.norm(normals, axis=1))].mean(axis=0)
    return dict(
        volume_mm3=cut.volume(),
        local_bounds_mm=_box(cut).tolist(),
        stock_point_local_mm=point.tolist(),
    )


def _screen(data, stock, window, obstacles, xy, span, pivot, wall, gap, rejected):
    lo, hi = map(float, span)
    if hi - lo < 2 * wall + gap:
        rejected["short_axial_span"] += 1
        return None
    # h is the solid shaft radius or the half width of a square rail. One wall
    # thickness across the core is a geometric screening prior, not a load rule.
    floor = wall / 2
    bounds = _box(window)[:, :2]
    ceiling = float(np.min(np.minimum(xy - bounds[0], bounds[1] - xy))) - wall - gap
    if ceiling < floor:
        rejected["insufficient_window"] += 1
        return None

    def fits(h):
        outer = h + wall + gap
        shape = _envelope(xy, lo, hi, outer, pivot)
        if checked(shape - window).volume() > 1e-8:
            return False
        if obstacles:
            guard = _envelope(xy, lo - gap, hi + gap, outer + gap, pivot)
            if any(checked(guard ^ b).volume() > 1e-8 for b in obstacles):
                return False
        return True

    if not fits(floor):
        rejected["outside_window_or_blocked_by_other_link"] += 1
        return None
    left, right = floor, ceiling
    if fits(ceiling):
        left = ceiling
    while right - left > 0.005:
        mid = (left + right) / 2
        if not left < mid < right:
            break
        if fits(mid):
            left = mid
        else:
            right = mid
    upper = left

    def anchors(h):
        shape = _envelope(xy, lo, hi, h + wall + gap, pivot, inside=True)
        hits = {}
        for name, body in stock.items():
            cut = checked(shape ^ body)
            # Reject grazing contact. Report actual intersection and its extent.
            if cut.volume() < max(1e-8, wall**3 / 8):
                return None
            hits[name] = cut
        return hits

    if not anchors(upper):
        rejected["insufficient_two_link_stock"] += 1
        return None
    left, right = floor, upper
    if anchors(floor):
        right = floor
    while right - left > 0.005:
        mid = (left + right) / 2
        if not left < mid < right:
            break
        if anchors(mid):
            right = mid
        else:
            left = mid
    lower = right
    center = np.array([*xy, (lo + hi) / 2])
    key = "shaft_radius_mm" if pivot else "rail_half_width_mm"
    evidence = dict(
        anchor_stock={n: _anchor_evidence(c) for n, c in anchors(lower).items()},
        **_access(data, window, xy, lo, hi, lower + gap, pivot),
    )
    if not pivot:
        travel = max(abs(float(x)) for x in data.joint.get("limits", [0]))
        evidence["min_equal_rail_overlap_mm"] = max(0, hi - lo - travel)
    return dict(
        kind="pivot" if pivot else "guide",
        center_local_mm=center.tolist(),
        center_world_mm=(data.local_to_world @ np.r_[center, 1])[:3].tolist(),
        axial_interval_mm=[lo, hi],
        bounds={key: [lower, upper], "radial_gap_mm": gap, "wall_mm": wall},
        evidence=evidence,
    )


def find_sites(data, *, wall_mm, gap_mm):
    """Return deterministic geometry-conditioned candidate sizes in millimetres."""
    wall = length(wall_mm, "wall_mm")
    gap = length(gap_mm, "gap_mm", allow_zero=True)
    result = dict(
        state="unknown",
        sites=[],
        rejected={},
        verified=False,
        limitations=[
            "Finite rest-pose search in the shared edit volume. No result cannot exclude another location, shape or staggered link-specific edits.",
            "Intervals screen a carve/add envelope along local Z. Outer radius or square half-width = core + radial gap + wall. Core diameter/width >= one wall. Both links overlap the smallest envelope by >= wall^3/8 each. Bounds allow redesign of that stock. Overlap boxes may enclose voids. Contact, attachment, strength and actual remaining wall are unverified.",
            "Axial intervals span the proposed envelope, not known bearing length. Open ends screen only the minimum core plus gap beyond it, allowing cuts in shared editable stock. Heads, approach motion, retention and full travel require C2. Equal-rail overlap assumes both rails occupy the proposed interval at rest.",
        ],
    )
    typ = data.joint["type"]
    names = [data.joint["parent"], data.joint["child"]]
    if typ not in ("revolute", "continuous", "prismatic"):
        return dict(result, reason="Only pivot and guide envelopes are supported")
    if (
        data.region is None
        or data.invalid_links
        or any(n not in data.bodies for n in names)
    ):
        return dict(
            result, reason="Need valid source solids and explicit edit permissions"
        )
    pivot = typ != "prismatic"
    a, b = (data.local(link_region(data.region, [n])) for n in names)
    window = checked(a ^ b)
    obstacles = [body for n, body in data.bodies.items() if n not in names]
    rejected = Counter()
    if window.is_empty():
        rejected["no_shared_edit_volume"] += 1
    # Keep holes in the exact permission solid used by _screen. Positive shells
    # only seed independent searches (e.g. ears on opposite sides of a fan).
    for shell in sorted(window.decompose(), key=lambda s: s.bounding_box()):
        if shell.volume() <= 0:
            continue
        region = checked(shell ^ window)
        stock = {n: checked(data.bodies[n] ^ region) for n in names}
        if any(s.is_empty() for s in stock.values()):
            rejected["missing_anchor_in_window"] += 1
            continue
        choices = []
        for span in _spans(stock, pivot, wall):
            if span[1] <= span[0]:
                rejected["no_axial_overlap"] += 1
                continue
            centres = (
                [np.zeros(2)]
                if pivot
                else _guide_centres(stock, region, np.mean(span), 1.5 * wall + gap)
            )
            for xy in centres:
                site = _screen(
                    data, stock, region, obstacles, xy, span, pivot, wall, gap, rejected
                )
                if site:
                    choices.append(site)
            if choices:
                break
        if not choices:
            rejected["no_sampled_site_in_window"] += 1
        if pivot:
            result["sites"].extend(choices)
        else:
            # Show spatially separated options instead of near-identical rails.
            chosen = []
            for site in sorted(
                choices, key=lambda s: -s["bounds"]["rail_half_width_mm"][1]
            ):
                pos = np.asarray(site["center_local_mm"])
                if all(np.linalg.norm(pos - p) > 4 * wall + 2 * gap for p in chosen):
                    result["sites"].append(site)
                    chosen.append(pos)
                if len(chosen) == 3:
                    break
    for i, site in enumerate(result["sites"], 1):
        site["id"] = f"site_{i:02d}"
    result.update(state="screened", rejected=dict(rejected))
    return result
