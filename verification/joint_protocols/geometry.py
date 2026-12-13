"""Independent mesh observations for a named mechanism at the assembled pose."""

from itertools import combinations
from math import pi

import numpy as np
import trimesh

from synthesis.joint_catalog import OPTIONS, TEETH

from ..connector_retention import withdraw
from ..material import material_components, validate_volume_bound
from ..solids import SurfaceDistances, overlap, solid, unit
from .evidence import mesh_digest
from .models import _ranges


def _frame(joint):
    z = unit(joint.get("axis", [0.0, 0.0, 1.0]))
    if joint.get("type") == "universal" and "axes" in joint:
        z = unit(np.cross(*joint["axes"]))
    if joint.get("type") in {"universal", "spherical", "planar"} and "axes" in joint:
        x = unit(joint["axes"][0])
    else:
        x = np.eye(3)[np.argmin(np.abs(z))]
    x = unit(x - z * (x @ z))
    return np.asarray(joint.get("origin_mm", [0.0, 0.0, 0.0])), np.array([x, np.cross(z, x), z])


def _cross(a, b):
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def bore_radius(mesh, origin, basis):
    """Exact straight free-cylinder radius via projected triangle distance to axis."""
    tri = (mesh.triangles - origin) @ basis[:2].T
    nxt = np.roll(tri, -1, axis=1)
    side = _cross(tri, nxt)
    # Strictly inside. For collinear triangles and boundary contacts, use edge distance.
    if (side > 0).all(axis=1).any() or (side < 0).all(axis=1).any():
        return 0.0
    delta = nxt - tri
    squared = np.sum(delta**2, axis=2)
    fraction = np.divide(
        -np.sum(tri * delta, axis=2), squared, out=np.zeros_like(squared), where=squared > 0
    )
    points = tri + delta * np.clip(fraction, 0.0, 1.0)[..., None]
    return float(np.min(np.linalg.norm(points, axis=2)))


def _radial_profile(mesh, origin, basis):
    """Outer envelope on a mid-plane. Angular sampling is diagnostic only."""
    edges = trimesh.intersections.mesh_plane(mesh, basis[2], origin)
    if not len(edges):
        return None
    a, b = ((edges - origin) @ basis[:2].T).transpose(1, 0, 2)
    theta = np.arange(1440) * 2 * pi / 1440
    rays = np.column_stack((np.cos(theta), np.sin(theta)))[:, None, :]
    r = np.zeros(len(theta))
    for start in range(0, len(a), 256):
        u = a[start : start + 256]
        d = b[start : start + 256] - u
        denominator = _cross(rays, d)
        with np.errstate(divide="ignore", invalid="ignore"):
            radius = _cross(u, d) / denominator
            t = _cross(u, rays) / denominator
        mask = (radius > 0) & (t >= -1e-9) & (t <= 1 + 1e-9)
        r = np.maximum(r, np.max(np.where(mask, radius, 0.0), axis=1))
    return r if r.min() > 0 else None


def _index(family, meshes, bodies, origin, basis, host):
    z = basis[-1]
    face = family == "hirth"
    moving, fixed = ("face", "base") if face else ("wheel", "stator")
    if face:
        # C1 face ridges run radially, with two vertices per crest.
        points = (meshes[moving].vertices - origin) @ basis.T
        low = points[np.isclose(points[:, 2], points[:, 2].min(), rtol=1e-6)]
        angles = np.mod(np.arctan2(low[:, 1], low[:, 0]), 2 * pi)
        n = int(np.count_nonzero(np.diff(np.sort(np.r_[angles, angles.min() + 2 * pi])) > 1e-5))
    else:
        radii = _radial_profile(meshes[moving], origin, basis)
        if radii is None or np.ptp(radii) < 1e-7:
            return dict(status="unknown", reason="No distinguishable radial profile")
        high = radii > (radii.max() + radii.min()) / 2
        n = int(np.count_nonzero(high & ~np.roll(high, 1)))
    if n < 2:
        return dict(status="unknown", reason="No repeated teeth detected")

    def probe(angle, shift):
        pose = trimesh.transformations.rotation_matrix(angle, z, origin)
        pose[:3, 3] += z * shift
        return overlap(bodies[moving].transform(pose[:3]), bodies[fixed])

    row = dict(
        status="measured",
        observed_teeth=n,
        half_step_overlap_mm3=probe(pi / n, 0.0),
        next_seat_overlap_mm3=probe(2 * pi / n, 0.0),
        scope="Rigid rest, half step and next seat only. Deflection or release "
        "must be modeled for the intervening path.",
    )
    if face and "release_stroke_mm" in host:
        row["released_half_step_overlap_mm3"] = probe(pi / n, host["release_stroke_mm"])
    return row


def _axial_probes(family, meshes, bodies, axis, origin, distances):
    """Only local parts participate. No inferences about gravity, friction or external stops."""

    def pull(name, direction):
        d = unit(direction)
        event = withdraw(name, d, sorted(set(bodies) - {name}), bodies, distances)
        return dict(part=name, direction=d.tolist(), **event)

    axial = {
        "print_in_place_hinge": "leaf",
        "knuckle_hinge": "pin",
        "friction_hinge": "bolt",
        "snap_ball": "ball",
        "hollow_ball": "ball",
        "clamp_ball": "ball",
        "lined_ball": "ball",
        "conical_snap": "plug",
        "spherical_wrist": "spindle",
        "planar": "puck",
        "magnetic": "cap",
    }
    probes = []
    if family in axial:
        probes = [pull(axial[family], sign * axis) for sign in (1, -1)]
    if family == "knuckle_hinge":
        # The material centroid of an open keeper points away from the mouth.
        delta = meshes["keeper"].center_mass - origin
        side = delta - axis * (axis @ delta)
        if np.linalg.norm(side) > 1e-7:
            probes.append(pull("keeper", side))
    if family == "rod_connector":
        for name in ("rod_x", "rod_y"):
            rod = meshes[name]
            d = rod.principal_inertia_vectors[0]
            probes.append(pull(name, d if d @ (rod.center_mass - origin) >= 0 else -d))
    return probes


def _sections(mesh, family, origin, basis, scale):
    """Widths on selected actual sections. An oblique cut can overstate thickness."""
    from scipy.spatial import QhullError

    planes = [(2, 0.0)]
    if family in {"living_hinge", "bellows"}:
        planes = [(0, 0.0)]
    if family == "flex_universal":
        planes = [(2, -0.5 * scale), (2, 0.5 * scale)]
    for index, offset in planes:
        normal = basis[index]
        point = origin + offset * normal
        row = dict(point_mm=point.tolist(), normal=normal.tolist(), profiles=[])
        try:
            section = mesh.section(normal, point)
            curves = section.discrete if section is not None else []
            projection = np.delete(basis, index, axis=0)
            row["loop_count"] = len(curves)
            for points in curves[:32]:
                xy = (points - point) @ projection.T
                if len(xy) < 4 or not np.allclose(xy[0], xy[-1]):
                    continue
                _, bounds = trimesh.bounds.oriented_bounds_2D(xy)
                row["profiles"].append(
                    dict(
                        rectangle_mm=sorted(map(float, bounds)),
                        perimeter_mm=float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()),
                    )
                )
        except (ValueError, QhullError, RuntimeError) as exc:
            row["reason"] = str(exc)
        yield row


def _measure_features(add, family, p, meshes, bodies, joint, host, distances):
    origin, basis = _frame(joint)
    z = basis[-1]
    if "flexure" in bodies:
        sections = list(_sections(meshes["flexure"], family, origin, basis, p["scale_mm"]))
        add(
            "flexure_sections",
            sections=sections,
            status="measured" if all(s["profiles"] for s in sections) else "unknown",
            scope="Bounding rectangles of up to 32 closed profiles per stated plane. "
            "An oblique section may overstate local thickness.",
        )
    if family == "cross_universal":
        radii = {}
        for k, role in enumerate(("fork_in", "fork_out")):
            plane = np.roll(basis, 2 - k, axis=0)
            radii[role] = bore_radius(meshes[role], origin, plane)
        add(
            "cross_bores",
            free_radii_mm=radii,
            axes=basis[:2].tolist(),
            scope="Straight cylinders through each fork, without the cross installed",
        )
    if family in TEETH:
        row = _index(family, meshes, bodies, origin, basis, host)
        if "observed_teeth" in row:
            row["matches_nominal_count"] = row["observed_teeth"] == p["teeth"]
        add("tooth_profile", **row)
    if family in {
        "print_in_place_hinge",
        "knuckle_hinge",
        "friction_hinge",
        "cylindrical",
        "hollow_ball",
    }:
        names = {"hollow_ball": ["ball", "socket"], "cylindrical": ["sleeve"]}.get(family, ["leaf"])
        radii = {k: bore_radius(meshes[k], origin, basis) for k in names}
        row = dict(
            part_radii_mm=radii,
            free_radius_mm=min(radii.values()),
            scope="Infinite straight cylinder at rest, centered on source axis",
        )
        if family == "hollow_ball" and "wire_radius_mm" in host:
            row["straight_wire_margin_mm"] = min(radii.values()) - host["wire_radius_mm"]
            if row["straight_wire_margin_mm"] < -1e-7:
                row.update(status="fail", blocker=True)
        add("axial_bore", **row)

    if family in {"dovetail", "prismatic", "cylindrical"}:
        a, b = ("sleeve", "shaft") if family == "cylindrical" else ("rail", "slide")
        fixed, slide = [(meshes[k].vertices - origin) @ z for k in (a, b)]
        _, travel = _ranges(joint)
        samples = []
        for shift in [0.0, *(travel[0] if travel else [])]:
            span = min(fixed.max(), slide.max() + shift) - max(fixed.min(), slide.min() + shift)
            samples.append(dict(shift_mm=shift, overlap_mm=float(max(0.0, span))))
        add(
            "projected_engagement",
            samples=samples,
            scope="Axial projection. Positive overlap alone cannot prove engagement.",
        )

    if family == "magnetic":
        # The inscribed prism gives a lower bound on excluded insert volume.
        h = p["magnet_thickness_mm"]
        volumes = {}
        for role, sign in (("base", -1), ("cap", 1)):
            plug = trimesh.creation.cylinder(radius=p["magnet_radius_mm"], height=h, sections=96)
            plug.apply_transform(trimesh.geometry.align_vectors([0.0, 0.0, 1.0], z))
            plug.apply_translation(origin + z * sign * (h + p["clearance_mm"]) / 2)
            volumes[role] = overlap(solid(plug), bodies[role])
        add(
            "magnet_seats",
            insert_overlap_mm3=volumes,
            scope="Inscribed 96-sided insert at nominal centered pocket. Check insertion separately.",
        )

    probes = _axial_probes(family, meshes, bodies, z, origin, distances)
    if probes:
        add(
            "local_pull",
            probes=probes,
            scope="Rigid local straight paths only. Clear may be intentional disassembly. "
            "Blocked excludes only this ray. See assembled retention under use.",
        )


def measure(family, p, meshes, joint, host):
    rows = []

    def add(check, status="measured", **values):
        rows.append(dict(check=check, status=status, basis="mesh", **values))

    bodies = {}
    for role, mesh in meshes.items():
        try:
            if not mesh.is_volume:
                raise ValueError("Expected a closed oriented volume")
            validate_volume_bound(mesh)
            body = solid(mesh)
            if len(material_components(body)) != 1:
                raise ValueError("Expected one connected material region per role")
            bodies[role] = body
        except ValueError as exc:
            add("role_solid", status="fail", blocker=True, role=role, reason=str(exc))
    if len(bodies) < len(meshes):
        return rows

    # Only an exact match in the local C1 frame transfers drawing dimensions.
    # For edited or mounted solids, report measurements on the actual meshes.
    from modeling.joint_builders import build_joint

    inputs = {key: p[key] for key in ("scale_mm", "clearance_mm", *OPTIONS[family])}
    template = build_joint(family, **inputs)
    current = mesh_digest(meshes)
    exact = mesh_digest(template) == current
    if not exact:
        # STL coordinates round once to float32. Only this drawing comparison
        # allows export quantization. Specimen IDs always bind the actual mesh.
        for m in template.values():
            m.vertices = m.vertices.astype("<f4")
    add(
        "drawing_binding",
        exact_local_match=exact,
        matches_local_stl=exact or mesh_digest(template) == current,
        volumes_mm3={k: v.volume() for k, v in bodies.items()},
    )
    distances = SurfaceDistances()
    for a, b in combinations(bodies, 2):
        gap = distances.gap(bodies[a], bodies[b])
        volume = overlap(bodies[a], bodies[b])
        hit = volume > 1e-7  # same numerical tolerance as C2's solid path checker
        margin = gap - host["required_gap_mm"] if "required_gap_mm" in host else None
        short = margin is not None and margin < -1e-7
        add(
            "rest_fit",
            parts=[a, b],
            status="fail" if hit or short else "measured",
            blocker=hit or short,
            gap_mm=gap,
            overlap_mm3=volume,
            required_gap_margin_mm=margin,
        )
    if not any(row.get("blocker") for row in rows):
        _measure_features(add, family, p, meshes, bodies, joint, host, distances)
    return rows
