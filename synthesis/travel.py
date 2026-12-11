"""Screen a tab and two stop faces in the source joint frame.

The angular construction uses the *edges* of a sector tab. Its complete swept
sector is analytic. World AABBs conservatively test editing permissions. Stock
overlap indicates possible attachment or machining, not guaranteed clearance.
"""

import math
import numpy as np
import manifold3d as md
from verification.preflight import link_boxes


def arc_bounds(frame, radial, angles, z):
    """Exact world bounds of a closed annular sector, including interior extrema."""
    lo, hi = angles
    samples = [lo, hi]
    for x, y in frame[:3, :2]:
        start = math.atan2(y, x)
        k = math.ceil((lo - start) / math.pi)
        while start + k * math.pi < hi:
            samples.append(start + k * math.pi)
            k += 1
    xyz = np.array(
        [
            [r * math.cos(a), r * math.sin(a), h]
            for r in radial
            for a in samples
            for h in z
        ]
    )
    return bounds(frame, xyz)


def bounds(frame, xyz):
    points = np.asarray(xyz) @ frame[:3, :3].T + frame[:3, 3]
    return np.stack((points.min(0), points.max(0)))


def fits(box, permissions):
    return any(
        np.all(box[0] >= np.array(lo) - 1e-9) and np.all(box[1] <= np.array(hi) + 1e-9)
        for lo, hi in permissions
    )


def _stock(body, point, wall):
    cube = md.Manifold.cube([wall] * 3, center=True).translate(point)
    hit = body ^ cube
    if hit.status() != md.Error.NoError:
        raise ValueError("Cannot intersect stock probe")
    return max(0.0, min(1.0, hit.volume() / wall**3)), body.min_gap(cube, 10000.0)


def _screen(data, wall, gap, limits, allowance):
    j, frame = data.joint, data.local_to_world
    parent, child = j["parent"], j["child"]
    fixed = link_boxes(data.region, [parent])
    mobile = link_boxes(data.region, [child])
    # Mid-margin is a nominal contact target, never a change to required travel.
    q = [limits[0] - allowance[0] / 2, limits[1] + allowance[1] / 2]
    turn = j["type"] == "revolute"
    for box_id, box in enumerate(fixed):
        a, b = np.array(box, float)
        xyz = np.array(np.meshgrid(*zip(a, b))).reshape(3, -1).T
        lo, hi = bounds(np.linalg.inv(frame), xyz)
        # Each support needs only a local pad. Avoid a full ring when two
        # shoulders can contact an existing arm at the desired endpoint poses.
        if turn:
            largest = np.linalg.norm(np.maximum(abs(lo[:2]), abs(hi[:2])))
            radii = np.linspace(2 * wall, max(2 * wall, largest - wall), 7)
            for z in np.linspace(lo[2] + wall, hi[2] - wall, 5):
                if hi[2] - lo[2] < 2 * wall:
                    break
                for r in radii:
                    radial = [r - wall, r + wall]
                    half = math.asin(min(1.0, wall / (2 * radial[0])))
                    width = 2 * half
                    if q[1] - q[0] + 2 * half + 2 * width >= math.tau:
                        continue
                    for t in np.arange(16) * math.tau / 16:
                        ends = [t + q[0] - half, t + q[1] + half]
                        height = [z - wall, z + wall]
                        tab = arc_bounds(frame, radial, [t - half, t + half], height)
                        if not fits(tab, mobile):
                            continue
                        track = arc_bounds(
                            frame, radial, [ends[0] - width, ends[1] + width], height
                        )
                        if not fits(track, [box]):
                            continue
                        pt = lambda u: [r * math.cos(u), r * math.sin(u), z]
                        probes = [pt(t), pt(ends[0] - half), pt(ends[1] + half)]
                        # Normal gap at the inner edge of radial stop faces.
                        room = [
                            radial[0] * math.sin(min(math.pi / 2, v / 2))
                            for v in allowance
                        ]
                        item = dict(
                            kind="sector",
                            radial_mm=radial,
                            z_mm=height,
                            rest_tab_deg=np.degrees([t - half, t + half]).tolist(),
                            fixed_contact_faces_deg=np.degrees(ends).tolist(),
                            wall_angle_deg=math.degrees(width),
                            nominal_end_space_mm=room,
                        )
                        yield item, probes, track, box_id
        else:
            zlo, zhi = lo[2] - q[0] + 1.5 * wall, hi[2] - q[1] - 1.5 * wall
            if zhi < zlo:
                continue
            for x in np.linspace(lo[0] + wall, hi[0] - wall, 7):
                for y in np.linspace(lo[1] + wall, hi[1] - wall, 7):
                    for z in np.linspace(zlo, zhi, 5):
                        ends = [z + q[0] - wall / 2, z + q[1] + wall / 2]

                        def slab(l, h):
                            return bounds(
                                frame,
                                [
                                    [x + i * wall, y + k * wall, v]
                                    for i in (-1, 1)
                                    for k in (-1, 1)
                                    for v in (l, h)
                                ],
                            )

                        track = slab(ends[0] - wall, ends[1] + wall)
                        if not fits(track, [box]) or not fits(
                            slab(z - wall / 2, z + wall / 2), mobile
                        ):
                            continue
                        probes = [
                            [x, y, v]
                            for v in (z, ends[0] - wall / 2, ends[1] + wall / 2)
                        ]
                        item = dict(
                            kind="linear",
                            xy_mm=[x, y],
                            half_width_mm=wall,
                            rest_tab_z_mm=[z - wall / 2, z + wall / 2],
                            fixed_contact_faces_z_mm=ends,
                            stop_thickness_mm=wall,
                            nominal_end_space_mm=[v / 2 for v in allowance],
                        )
                        yield item, probes, track, box_id


def plan_limits(data, policy, wall, gap):
    j = data.joint
    turn = j["type"] != "prismatic"
    convert = lambda a: np.degrees(a).tolist() if turn else list(a)
    result = dict(
        mode=policy["mode"],
        unit="deg" if turn else "mm",
        required=convert(j["limits"]),
        extra_allowed=convert(policy["tolerance"]),
        priority="Preserve the entire requested path and original appearance.",
        candidates=[],
        verified=False,
    )
    if policy["mode"] != "bounded":
        result["instruction"] = (
            "Allow uninterrupted full turns."
            if policy["mode"] == "continuous"
            else "No required end stops."
        )
        return result
    if turn:
        result["inner_radius_for_nominal_gap_mm"] = [
            gap / math.sin(min(v / 2, math.pi / 2)) if v > 0 else None
            for v in policy["tolerance"]
        ]
    result["instruction"] = (
        "Check both ends. Reuse existing contacts first. Otherwise consider a moving tab and "
        "two fixed faces. Dimensions below are in the joint frame. The swept tab plus walls fits "
        "one allowed parent box and the rest tab fits a child box. Stock fractions sample one "
        "wall-sized cube at each pad. A solid pad may need cutting and an empty pad may need a bridge. Probe gaps measure proximity only. For a radial face the suggested minimum radius assumes half the allowed overshoot and the minimum gap at the endpoint. Null means no finite radius works under that assumption. "
        "Screen attachment, running gaps, full motion, bypass and insertion on the actual solids. "
        "Zero allowance means exact contact, which can conflict with positive clearances. Never "
        "shorten the requested arc or change the frozen margins."
    )
    if data.invalid_links:
        result["reason"] = "Invalid source solids"
        return result
    # Cheap broad phase first. Rank a distributed subset by measured attachment.
    options = list(_screen(data, wall, gap, j["limits"], policy["tolerance"]))
    result["envelopes"] = len(options)
    shortlist = []
    for i in np.linspace(0, len(options) - 1, min(len(options), 128), dtype=int):
        item, probes, track, box = options[i]
        bodies = [data.bodies[j[k]] for k in ("child", "parent", "parent")]
        stock, distances = map(
            list, zip(*[_stock(b, p, wall) for b, p in zip(bodies, probes)])
        )
        item.update(
            parent_box=box,
            stock_fraction_tab_lower_upper=stock,
            stock_gap_tab_lower_upper_mm=distances,
            envelope_world_mm=track.tolist(),
            end_space_below_gap=[bool(v < gap) for v in item["nominal_end_space_mm"]],
        )
        score = (
            sum(item["end_space_below_gap"]),
            max(distances),
            sum(distances),
            sum(v < 0.01 for v in stock),
            -min(stock),
            -sum(stock),
            float(np.prod(track[1] - track[0])),
        )
        shortlist.append((score, item))
    result["stock_samples"] = len(shortlist)
    ordered = sorted(shortlist, key=lambda t: t[0])
    seen = set()
    for _, item in ordered:
        if item["parent_box"] not in seen:
            result["candidates"].append(item)
            seen.add(item["parent_box"])
    result["candidates"] = (
        result["candidates"] + [i for _, i in ordered if i not in result["candidates"]]
    )[:3]
    if not shortlist:
        result["reason"] = (
            "No sampled envelope fits. Try separate contact patches or another layout."
        )
    return result
