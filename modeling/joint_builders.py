"""C1 joint geometry, assembled in a local frame and expressed in millimetres.

These are editable starter parts. Travel, capture, process fit and mounting to
the user's stock are distinct C2 questions. No part includes a hidden joint.
"""

import math

import manifold3d as md
import numpy as np
import trimesh

from synthesis.joint_catalog import FAMILIES, parameters

M = md.Manifold
N = 64


def _box(x0, x1, y0, y1, z0, z1):
    return M.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def _z(r, lo, hi):
    return M.cylinder(hi - lo, r, circular_segments=N).translate((0.0, 0.0, lo))


def _x(r, lo, hi):
    return _z(r, lo, hi).rotate((0.0, 90.0, 0.0))


def _tube(r, outer, lo, hi):
    return _z(outer, lo, hi) - _z(r, lo - 0.1, hi + 0.1)


def _section(points):
    return md.CrossSection([np.asarray(points, float)], md.FillRule.EvenOdd)


def _extrude(section, lo, hi):
    return section.extrude(hi - lo).translate((0.0, 0.0, lo))


def _surface(rings, *, annular, reverse_diagonal=()):
    """Loft CCW rings. Close an annular sweep, or cap both ends of a star section."""
    rows, n = len(rings), len(rings[0])
    vertices = np.asarray(rings, float).reshape(-1, 3).tolist()
    faces = []
    for r in range(rows if annular else rows - 1):
        lo, hi = r * n, ((r + 1) % rows) * n
        for i in range(n):
            j = (i + 1) % n
            if r in reverse_diagonal:
                faces.extend(((lo + i, lo + j, hi + j), (lo + i, hi + j, hi + i)))
            else:
                faces.extend(((lo + i, lo + j, hi + i), (lo + j, hi + j, hi + i)))
    if not annular:
        top = (rows - 1) * n
        for row in (0, -1):
            vertices.append([0.0, 0.0, rings[row][0][2]])
        for i in range(n):
            j = (i + 1) % n
            faces.extend(((i, rows * n, j), (top + i, top + j, rows * n + 1)))
    mesh = M(md.Mesh64(np.asarray(vertices, float), np.asarray(faces, dtype=np.uint64)))
    if mesh.status() != md.Error.NoError:
        raise ValueError("Invalid joint loft")
    return mesh


def _ring(r, z, n=N, shift=0.0):
    a = np.arange(n) * math.tau / n + shift
    return np.column_stack((r * np.cos(a), r * np.sin(a), np.broadcast_to(z, (n,))))


def _thread(lo, hi, lead, gap):
    """Right-handed single-start thread. Phase and samples coincide for male and female."""
    rows = []
    count = math.ceil((hi - lo) * 16 / lead)
    for z in np.linspace(lo, hi, count + 1):
        phase = np.abs((z / lead - np.arange(N) / N + 0.5) % 1.0 - 0.5)
        radius = 0.244 + 0.096 * np.clip((0.42 - phase) / 0.32, 0, 1) + gap
        rows.append(_ring(radius, z))
    return _surface(rows, annular=False)


def _stud(low, high, seat, g, lead):
    """Male part and complementary cutter along local +Z."""
    shaft = _thread(low, high, lead, 0.0) + _z(0.35, high - 0.04, seat + g + 0.08)
    cap = _z(0.57, seat + g, seat + g + 0.29) - _box(
        -0.46, 0.46, -0.074, 0.074, seat + g + 0.17, seat + g + 0.39
    )
    return shaft + cap, _thread(low, high, lead, g)


def _hinge(family, g, opts):
    if family == "friction_hinge":
        bolt, tool = _stud(-1.18, 0.0, 0.5, g, opts["lead_mm"])
        base = _z(0.73, -1.10, -g / 2) + _box(-2.0, -0.50, -0.28, 0.28, -1.10, -g / 2)
        leaf = _z(0.73, g / 2, 0.5) + _box(0.50, 2.0, -0.28, 0.28, g / 2, 0.5)
        return dict(
            frame=base - tool - _z(0.35 + g, -0.22, 0.18),
            leaf=leaf - _z(0.35 + g, -0.1, 0.60),
            bolt=bolt,
        )

    frame = _box(-2.0, -0.76, -0.22, 0.22, -1.25, 1.25)
    for low, high in ((-1.25, -0.55 - g), (0.55 + g, 1.25)):
        frame += _z(0.65, low, high) + _box(-1.10, -0.48, -0.22, 0.22, low, high)
    leaf = (_z(0.65, -0.55, 0.55) + _box(0.48, 2.0, -0.22, 0.22, -0.55, 0.55)) - _z(
        0.32 + g, -0.65, 0.65
    )
    if family == "print_in_place_hinge":
        return dict(frame=frame + _z(0.32, -0.65, 0.65), leaf=leaf)
    # Open U-keeper seats in the reduced journal on the side opposite the head.
    # The user must secure its side exit. It is not a self-locking clip.
    frame -= _z(0.32 + g, -1.45, 1.45)
    seat = -1.25 - g
    pin = _z(0.32, -1.25, 1.33 + g) + _z(0.54, 1.25 + g, 1.46 + g)
    pin += _z(0.20, seat - 0.2 - g, -1.18) + _z(0.32, seat - 0.32 - g, seat - 0.14 - g)
    clip = _tube(0.20 + g, 0.51, seat - 0.14, seat) - _box(
        0, 0.7, -0.20 - g, 0.20 + g, seat - 0.33, seat + 0.08
    )
    return dict(frame=frame, leaf=leaf, pin=pin, keeper=clip)


def _slit(start, yaw):
    return _box(-0.065, 0.065, 0.0, 2.5, start, 1.0).rotate((0.0, 0.0, yaw))


def _cup(inner, thickness):
    # Remove a concentric sphere and open the +Z face.
    return (M.sphere(inner + thickness, N) - M.sphere(inner, N)) - _box(-2, 2, -2, 2, 0.55, 2)


def _ball(family, g, opts):
    ball = M.sphere(1, N) + _z(0.23, 0.90, 1.78)
    inner = 1.0 + g
    extras = {}
    if family == "lined_ball":
        liner = _cup(inner, 0.15)
        for angle in (0, 90, 180, 270):
            liner -= _slit(-0.40, angle)
        extras["liner"] = liner
        inner += 0.15 + g
    cup = _cup(inner, 0.20)
    if family == "clamp_ball":
        # A split top rim pulled together by a transverse printed screw.
        # Work with a split between x=-.065 and +.065, then turn the screw to X.
        cup += _box(-0.99, 0.34, 1.06, 2.4, -0.47, 0.55)
        cup -= M.sphere(inner, N)
        cup -= _slit(-0.40, 0)

        def cross(solid):
            return solid.rotate((0, 90, 0)).translate((0.0, 1.86, 0.07))

        screw, tool = _stud(-1.12, 0.0, 0.34, g, opts["lead_mm"])
        cup = cup - cross(tool) - cross(_z(0.35 + g, -0.23, 0.45))
        extras["bolt"] = cross(screw)
    else:
        for angle in (0, 90, 180, 270):
            cup -= _slit(-0.40, angle)
    if family == "hollow_ball":
        channel = _z(opts["bore_radius_mm"], -2, 2)
        cup -= channel
        ball -= channel
    return dict(socket=cup, ball=ball, **extras)


def _universal(g):
    cross = _box(-0.31, 0.31, -0.31, 0.31, -0.31, 0.31)
    pin = _x(0.2, -1.22, 1.22)
    cross += pin + pin.rotate((0.0, 0.0, 90.0))
    fork = _box(-1.14, 1.14, -0.34, 0.34, -1.66, -1.3)
    for a, b in [(-1.14, -0.62), (0.62, 1.14)]:
        fork += _box(a, b, -0.34, 0.34, -1.5, 0.01) + _x(0.34, a, b)
    fork -= _x(0.20 + g, -1.4, 1.4)
    return dict(fork_in=fork, fork_out=fork.rotate((180, 0, 90)), cross=cross)


def _wrist(g):
    outer = _tube(2.10, 2.48, -0.26, 0.26) - _x(0.12 + g, -2.6, 2.6)
    middle = _tube(1.55, 1.93, -0.26, 0.26)
    for angle in (0, 180):
        middle += _x(0.12, 1.80, 2.50).rotate((0, 0, angle))
    middle -= _x(0.12 + g, -2.08, 2.08).rotate((0, 0, 90))
    inner = _tube(0.24 + g, 1.40, -0.26, 0.26)
    for angle in (-90, 90):
        inner += _x(0.12, 1.30, 1.96).rotate((0, 0, angle))
    spindle = _z(0.24, -0.47, 0.90) + _z(0.45, -0.51 - g, -0.26 - g) + _z(0.45, 0.26 + g, 0.51 + g)
    return dict(outer=outer, middle=middle, inner=inner, spindle=spindle)


def _toothed(family, g, opts):
    n = opts["teeth"]
    if family == "hirth":
        # One tooth high-to-low spans half a pitch. Align the ridges with
        # the mating valleys and leave an axial take-up gap.
        z = np.tile([-0.09, 0.09], n) - g / 2
        lower = _surface(
            [
                _ring(1.23, -0.50, 2 * n),
                _ring(1.23, z, 2 * n),
                _ring(0.77, z, 2 * n),
                _ring(0.77, -0.50, 2 * n),
            ],
            annular=True,
        )
        return dict(base=lower, face=lower.mirror((0, 0, 1)).rotate((0, 0, 180 / n)))

    points = []
    phases = (
        (0.0, 0.13, 0.46, 0.54, 0.87)
        if family == "indexing_gear"
        else (0.0, 0.05, 0.74, 0.80, 0.84)
    )
    for i in range(n):
        for phase, r in zip(phases, (0.91, 0.91, 1.09, 1.09, 0.91)):
            theta = math.tau * (i + phase) / n
            points.append((r * math.cos(theta), r * math.sin(theta)))
    profile = _section(points)
    wheel = _extrude(profile, -0.24, 0.24) - _z(0.22 + g, -0.4, 0.4)
    base = (
        _z(0.65, -0.45 - g, -0.24 - g)
        + _z(0.22, -0.41 - g, 0.34 + g)
        + _z(0.37, 0.24 + g, 0.39 + g)
    )
    base += _box(0.0, 1.54, -0.20, 0.20, -0.45 - g, -0.24 - g)
    base += _box(1.37, 1.60, -1.43, 0.13, -0.45 - g, -0.24 - g)
    base += _box(1.37, 1.60, -1.43, -1.20, -0.35 - g, 0.18)
    spring = _box(1.46, 1.55, -1.26, 0.09, -0.17, 0.17)
    nose = _section([(0.89, 0.0), (1.18, -0.13), (1.51, -0.13), (1.51, 0.09), (1.20, 0.09)])
    nose -= profile.offset(g, md.JoinType.Round, circular_segments=32)
    pawl = _extrude(nose, -0.17, 0.17)
    return dict(stator=base + spring + pawl, wheel=wheel)


def _compliant(family, g, opts):
    t = opts["thickness_mm"]
    h = opts["length_mm"]
    w = opts["width_mm"]
    if family == "living_hinge":
        line = [
            (-2, -0.16),
            (-0.55, -0.16),
            (-h / 2, -t / 2),
            (h / 2, -t / 2),
            (0.55, -0.16),
            (2, -0.16),
        ]
        return _extrude(_section(line + [(x, -y) for x, y in reversed(line)]), -w / 2, w / 2)
    if family == "flex_universal":
        flex = _z(0.76, -0.12, 0.12)
        flex += _box(-w / 2, w / 2, -t / 2, t / 2, -0.87, -0.09)
        flex += _box(-t / 2, t / 2, -w / 2, w / 2, 0.09, 0.87)
        return flex + _z(0.72, -1.03, -0.12 - h) + _z(0.72, 0.12 + h, 1.03)
    if family == "spherical_flexure":
        # Three inclined leaves with planes meeting near the nominal center.
        # This is a compliant approximation and not an exact spherical pair.
        disks = _z(1.25, -0.84, -0.60) + _z(0.56, 0.60, 0.84)
        # The free span h excludes the embedded ends on both plates.
        blade = (
            _box(-t / 2, t / 2, -w / 2, w / 2, -h / 2 - 0.06, h / 2 + 0.06)
            .rotate((0, -30, 0))
            .translate((0.68, 0, 0))
        )
        return disks + M.batch_boolean(
            [blade.rotate((0, 0, ang)) for ang in (0, 120, 240)], md.OpType.Add
        )
    if family == "bellows":
        count = 2 * opts["folds"]
        line = [(0.74 if i % 2 == 0 else 1.1, h * (i / count - 0.5)) for i in range(count + 1)]
        return _section(line + [(r - t, z) for r, z in reversed(line)]).revolve(N)
    n = opts["facets"]
    # Match the two fold patterns across the shell even though the
    # inner winding is reversed. A different diagonal would thin the folds.
    skew = opts["twist_rad"]
    return _surface(
        [
            _ring(1.0, -h / 2, n),
            _ring(1.0, h / 2, n, skew),
            _ring(1.0 - t, h / 2, n, skew),
            _ring(1.0 - t, -h / 2, n),
        ],
        annular=True,
        reverse_diagonal=(2,),
    )


def _cone(g):
    # Four slotted ears with an inward lip and a tapered entry.
    socket = _tube(0.75, 0.92, -1.37, 0.15) + _tube(0.55, 0.9, -0.04, 0.15)
    for angle in (0, 90, 180, 270):
        socket -= _slit(-0.95, angle)
    plug = _z(0.37, -1.45 - g, 0.22 + g) + _z(0.84, -1.65 - g, -1.37 - g)
    plug += M.cylinder(0.57, 0.68, 0.32, circular_segments=N).translate((0, 0, 0.15 + g))
    return dict(socket=socket, plug=plug)


def _rail(family, g):
    if family == "cylindrical":
        return dict(sleeve=_tube(0.33 + g, 0.65, -0.5, 0.5), shaft=_z(0.33, -1.4, 1.4))
    if family == "planar":
        guide = (
            _z(1.35, -0.40 - g, 0.36 + g) - _z(1.10, -0.16 - g, 0.16 + g) - _z(0.55, 0.0, 0.50 + g)
        )
        puck = _z(0.8, -0.16, 0.16) + _z(0.25, 0.05, 0.76)
        return dict(guide=guide, puck=puck)
    if family == "prismatic":
        corners = [(-0.6, -0.35), (0.6, -0.35), (0.6, 0.12), (-0.6, 0.12)]
    else:
        corners = [
            (-0.6, -0.35),
            (0.6, -0.35),
            (0.6, -0.06),
            (0.25, 0.12),
            (-0.25, 0.12),
            (-0.6, -0.06),
        ]
    # Dovetail flanks need a normal offset, not a horizontal offset.
    shape = _section(corners) + _section([(-0.25, -0.1), (0.25, -0.1), (0.25, 0.65), (-0.25, 0.65)])
    pocket = _extrude(shape.offset(g, md.JoinType.Miter), -1.8, 1.8)
    rail = _box(-0.86, 0.86, -0.60, 0.38, -1.7, 1.7) - pocket
    return dict(rail=rail, slide=_extrude(shape, -0.625, 0.625))


def _coupler(family, g, opts):
    if family == "rod_connector":
        hub = _box(-0.65, 1.2, -0.65, 1.2, -0.61, 0.61)
        bore = _x(0.33 + g, 0.60, 1.3)
        hub = hub - bore - bore.rotate((0, 0, 90))
        rod = _x(0.33, 0.60 + g, 2.6)
        return dict(hub=hub, rod_x=rod, rod_y=rod.rotate((0.0, 0.0, 90.0)))
    # Two open recesses. Inserts and adhesive are process-dependent hardware.
    r, h = opts["magnet_radius_mm"], opts["magnet_thickness_mm"]
    base = _z(1.0, -0.68, -g / 2) - _z(r + g, -g / 2 - h - g, 0.2)
    cap = base.mirror((0, 0, 1))
    ring = _tube(0.75, 0.85, -0.12, 0.18)
    cap -= _tube(0.75 - g, 0.85 + g, -0.04, 0.18 + g)
    return dict(base=base + ring, cap=cap)


def _generate(family, g, p):
    if family in ("print_in_place_hinge", "knuckle_hinge", "friction_hinge"):
        return _hinge(family, g, p)
    if family in ("snap_ball", "hollow_ball", "lined_ball", "clamp_ball"):
        return _ball(family, g, p)
    if family == "cross_universal":
        return _universal(g)
    if family == "spherical_wrist":
        return _wrist(g)
    if family in ("hirth", "indexing_gear", "ratchet"):
        return _toothed(family, g, p)
    if FAMILIES[family]["role"] == "compliant":
        return dict(flexure=_compliant(family, g, p))
    if family == "conical_snap":
        return _cone(g)
    if family in ("prismatic", "dovetail", "planar", "cylindrical"):
        return _rail(family, g)
    if family in ("rod_connector", "magnetic"):
        return _coupler(family, g, p)
    raise ValueError(f"No builder for {family}")


def build_joint(family, *, scale_mm=10.0, clearance_mm=0.3, **options):
    """Return independent local triangle meshes for further C1 design and C2 checks.

    scale_mm sets one unit of the drawing. clearance_mm is one-sided nominal
    running clearance. Meshes are not printability, retention or assembly evidence.
    """
    dims = parameters(family, scale_mm=scale_mm, clearance_mm=clearance_mm, **options)
    scale = dims["scale_mm"]
    p = {k: (v / scale if k.endswith("_mm") else v) for k, v in dims.items()}
    raw = _generate(family, p["clearance_mm"], p)
    if list(raw) != FAMILIES[family]["parts"]:
        raise ValueError(f"Incomplete {family} construction")
    result = {}
    for name, solid in raw.items():
        if solid.status() != md.Error.NoError or solid.is_empty() or solid.volume() <= 0:
            raise ValueError(f"Invalid {family} solid: {name}")
        triangles = solid.to_mesh64()
        mesh = trimesh.Trimesh(
            vertices=triangles.vert_properties[:, :3] * scale,
            faces=triangles.tri_verts,
            process=False,
        )
        if not mesh.is_volume or mesh.body_count != 1:
            raise ValueError(f"Disconnected or invalid {family} part: {name}")
        mesh.metadata.update(joint_family=family, joint_parameters=dims.copy(), units="mm")
        result[name] = mesh
    return result
