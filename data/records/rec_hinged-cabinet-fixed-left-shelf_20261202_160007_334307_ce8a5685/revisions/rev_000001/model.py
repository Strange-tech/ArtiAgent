from __future__ import annotations

import cadquery as cq

from sdk import (
    ArticulatedObject,
    ArticulationType,
    Box,
    MotionLimits,
    Origin,
    TestContext,
    TestReport,
    mesh_from_cadquery,
)

# ---------------------------------------------------------------------------
# Wall-mounted hinged cabinet with a fixed left shelf.
# Canonical world frame: +x = width, +y = up, +z = front (wall at -z).
#
# CadQuery conversion note: the SDK maps a cq point (cx, cy, cz) into the
# part-local / world frame as L = (-cx, cz, cy).  All shapes below are built
# through `_box_world(...)` which takes INTUITIVE world-aligned local specs and
# applies the inverse (cq = (-Lx, Lz, Ly)) so callers never fight the mapping.
# ---------------------------------------------------------------------------

W = 1.20          # overall cabinet width
H = 0.70          # overall cabinet height
D_C = 0.332       # carcass depth (doors add thickness in front)
T = 0.018         # side / top / bottom panel thickness
T_BACK = 0.012    # back panel thickness
DIV_T = 0.018     # vertical divider thickness
SHELF_T = 0.018   # fixed shelf thickness

T_DOOR = 0.018    # door thickness
DOOR_W = W / 2.0 - 0.003   # each door leaf width (small centre reveal)
DOOR_H = H - 0.006         # door height (small top/bottom reveal)

Z_FRONT = D_C / 2.0        # world z of carcass front face


def _box_world(cx, cy, cz, sx, sy, sz) -> cq.Workplane:
    """A box given in intuitive world-aligned center/size, converted to cq."""
    return cq.Workplane("XY").box(sx, sz, sy).translate((-cx, cz, cy))


def _carcass_shape() -> cq.Workplane:
    """Single watertight carcass: hollow box open to the front (+z) with a
    centre divider and a fixed shelf in the left bay."""
    outer = _box_world(0.0, 0.0, 0.0, W, H, D_C)

    # Interior cavity: open toward +z (front), stops at the back panel (-z).
    eps = 0.02
    back_inner_z = -D_C / 2.0 + T_BACK        # -0.154
    front_z = D_C / 2.0 + eps                 # 0.186 (pierces the front)
    cav_cz = 0.5 * (back_inner_z + front_z)
    cav_sz = front_z - back_inner_z
    cav = _box_world(0.0, 0.0, cav_cz, W - 2.0 * T, H - 2.0 * T, cav_sz)

    body = outer.cut(cav)

    interior_cz = 0.5 * (back_inner_z + D_C / 2.0)  # 0.006
    interior_d = D_C - T_BACK                        # 0.320

    # Vertical centre divider -> left and right bays.
    divider = _box_world(0.0, 0.0, interior_cz, DIV_T, H - 2.0 * T, interior_d)

    # Fixed shelf in the LEFT bay only, at mid height.
    left_inner_x = -W / 2.0 + T      # -0.582
    div_left_x = -DIV_T / 2.0        # -0.009
    shelf_w = div_left_x - left_inner_x
    shelf_cx = 0.5 * (left_inner_x + div_left_x)
    shelf = _box_world(shelf_cx, 0.0, interior_cz, shelf_w, SHELF_T, interior_d)

    return body.union(divider).union(shelf)


def _door_shape(dw: float, dh: float, td: float, sign: float) -> cq.Workplane:
    """A door leaf in the part-local frame (hinge line at the part origin).

    sign = +1 : leaf extends toward local +x (left-hinged leaf)
    sign = -1 : leaf extends toward local -x (right-hinged leaf)
    """
    # Panel extends from hinge toward the bay; front face toward local +z.
    panel = _box_world(sign * dw / 2.0, 0.0, td / 2.0, dw, dh, td)

    # Vertical finger-pull bar near the free edge, protruding from the front.
    bar = _box_world(
        sign * (dw - 0.030), 0.0, td + 0.004, 0.016, 0.12, 0.016
    )
    return panel.union(bar)


def build_object_model() -> ArticulatedObject:
    model = ArticulatedObject(name="wall_hinged_cabinet")

    carcass_finish = model.material("carcass_white", rgba=(0.92, 0.92, 0.90, 1.0))
    door_finish = model.material("door_sage", rgba=(0.62, 0.68, 0.63, 1.0))
    handle_finish = model.material("handle_metal", rgba=(0.12, 0.13, 0.14, 1.0))

    # ----- root carcass -----------------------------------------------------
    carcass = model.part("carcass")
    carcass.visual(
        mesh_from_cadquery(_carcass_shape(), "cabinet_carcass"),
        material=carcass_finish,
        name="carcass_shell",
    )

    # ----- left door --------------------------------------------------------
    left_door = model.part("left_door")
    left_door.visual(
        mesh_from_cadquery(_door_shape(DOOR_W, DOOR_H, T_DOOR, 1.0), "left_door"),
        material=door_finish,
        name="left_door_leaf",
    )

    # ----- right door -------------------------------------------------------
    right_door = model.part("right_door")
    right_door.visual(
        mesh_from_cadquery(_door_shape(DOOR_W, DOOR_H, T_DOOR, -1.0), "right_door"),
        material=door_finish,
        name="right_door_leaf",
    )

    # ----- hinges -----------------------------------------------------------
    # Left leaf hinged at the outer (-x) front edge; positive q swings the free
    # edge outward toward +z (axis = -y).
    model.articulation(
        "carcass_to_left_door",
        ArticulationType.REVOLUTE,
        parent=carcass,
        child=left_door,
        origin=Origin(xyz=(-W / 2.0, 0.0, Z_FRONT)),
        axis=(0.0, -1.0, 0.0),
        motion_limits=MotionLimits(effort=12.0, velocity=2.0, lower=0.0, upper=1.75),
    )

    # Right leaf hinged at the outer (+x) front edge; positive q swings outward
    # toward +z (axis = +y).
    model.articulation(
        "carcass_to_right_door",
        ArticulationType.REVOLUTE,
        parent=carcass,
        child=right_door,
        origin=Origin(xyz=(W / 2.0, 0.0, Z_FRONT)),
        axis=(0.0, 1.0, 0.0),
        motion_limits=MotionLimits(effort=12.0, velocity=2.0, lower=0.0, upper=1.75),
    )

    model.meta["functional_front"] = "+z"
    return model


def run_tests() -> TestReport:
    ctx = TestContext(object_model)
    carcass = object_model.get_part("carcass")
    left_door = object_model.get_part("left_door")
    right_door = object_model.get_part("right_door")
    hinge_l = object_model.get_articulation("carcass_to_left_door")
    hinge_r = object_model.get_articulation("carcass_to_right_door")

    ctx.check("carcass_present", carcass is not None, "Expected carcass part.")
    if carcass is None:
        return ctx.report()

    # Carcass overall proportions.
    aabb = ctx.part_world_aabb(carcass)
    if aabb is not None:
        mins, maxs = aabb
        dx = abs(maxs[0] - mins[0])
        dy = abs(maxs[1] - mins[1])
        dz = abs(maxs[2] - mins[2])
        ctx.check("carcass_width", abs(dx - W) < 0.01, f"width={dx}")
        ctx.check("carcass_height", abs(dy - H) < 0.01, f"height={dy}")
        ctx.check("carcass_depth", abs(dz - D_C) < 0.01, f"depth={dz}")

    # Closed: both doors seat on the front face of the carcass, no penetration.
    with ctx.pose({hinge_l: 0.0, hinge_r: 0.0}):
        ctx.expect_gap(
            left_door, carcass, axis="z",
            max_gap=0.002, max_penetration=0.0,
            name="left door seats flush on carcass front",
        )
        ctx.expect_gap(
            right_door, carcass, axis="z",
            max_gap=0.002, max_penetration=0.0,
            name="right door seats flush on carcass front",
        )
        ctx.expect_within(left_door, carcass, axes="xy", margin=0.004,
                          name="left door within carcass footprint")
        ctx.expect_within(right_door, carcass, axes="xy", margin=0.004,
                          name="right door within carcass footprint")
        closed_lz = ctx.part_world_aabb(left_door)[1][2]
        closed_rz = ctx.part_world_aabb(right_door)[1][2]

    # Open: each leaf swings outward toward +z (free edge moves further front).
    with ctx.pose({hinge_l: 1.2}):
        open_lz = ctx.part_world_aabb(left_door)[1][2]
    with ctx.pose({hinge_r: 1.2}):
        open_rz = ctx.part_world_aabb(right_door)[1][2]

    ctx.check(
        "left door swings outward",
        closed_lz is not None and open_lz is not None and open_lz > closed_lz + 0.15,
        details=f"closed={closed_lz}, open={open_lz}",
    )
    ctx.check(
        "right door swings outward",
        closed_rz is not None and open_rz is not None and open_rz > closed_rz + 0.15,
        details=f"closed={closed_rz}, open={open_rz}",
    )

    return ctx.report()


object_model = build_object_model()
