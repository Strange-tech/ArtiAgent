"""Transparent idealized estimates for the C1 drawing dimensions.

A host observation conditions a calculation. It cannot turn a beam, Coulomb
or rigid facet approximation into an observed load capacity.
"""

from itertools import product
from math import acos, atan2, cos, degrees, hypot, pi, sin, sqrt, tan

from synthesis.joint_catalog import TEETH

PENDING = {
    "print_in_place_hinge": ("first_release", "end_stop_load"),
    "knuckle_hinge": ("keeper_retention", "bearing_strength"),
    "living_hinge": ("recovery", "bend_fatigue"),
    "friction_hinge": ("preload_retention", "breakaway_torque"),
    "snap_ball": ("insertion_strain", "socket_recovery", "pull_out"),
    "clamp_ball": ("clamp_travel", "holding_torque"),
    "lined_ball": ("liner_compression", "liner_creep", "holding_torque"),
    "hollow_ball": ("cable_bending", "socket_recovery"),
    "cross_universal": ("pin_strength", "first_release"),
    "flex_universal": ("torsion", "bend_fatigue"),
    "spherical_wrist": ("stage_backlash", "first_release"),
    "indexing_gear": ("pawl_recovery", "detent_torque"),
    "hirth": ("seat_preload", "tooth_strength"),
    "ratchet": ("pawl_recovery", "reverse_torque"),
    "spherical_flexure": ("coupled_deformation", "bend_fatigue"),
    "kresling": ("crease_compliance", "buckling"),
    "bellows": ("local_fold_strain", "buckling"),
    "conical_snap": ("snap_recovery", "pull_out"),
    "dovetail": ("guide_wear", "end_retention"),
    "rod_connector": ("rod_pull_out", "torsional_slip"),
    "magnetic": ("insert_retention", "polarity", "off_axis_peel"),
    "prismatic": ("guide_wear", "end_retention"),
    "cylindrical": ("guide_wear", "end_retention"),
    "planar": ("first_release", "guide_wear"),
}


def _beam(p, delta, host):
    # End-loaded prismatic cantilever. Curvature at root is 3 delta / L^2.
    length = p["arm_length_mm"]
    strain = 1.5 * p["arm_thickness_mm"] * delta / length**2
    return dict(
        deflection_mm=delta,
        deflection_over_length=delta / length,
        root_strain=strain,
        strain_margin=(host["allowable_strain"] - strain if "allowable_strain" in host else None),
        scope="Small-deflection straight cantilever surrogate. Ignores shell "
        "curvature, slots, stress concentration and plasticity.",
    )


def _ranges(joint):
    kind = joint.get("type")
    limits = joint.get("limits", [])
    if not limits or kind == "fixed":
        return [], []
    if kind in {"revolute", "continuous", "prismatic"}:
        return ([], [limits]) if kind == "prismatic" else ([limits], [])
    units = joint.get("coordinate_units", [])
    return tuple([q for u, q in zip(units, limits) if u == unit] for unit in ("rad", "mm"))


def _fold_states(p, distances, angles):
    # Two opposite diagonal families in each triangulated bay of the C1 tube.
    radius = p["scale_mm"]
    height = p["length_mm"]
    half_step = pi / p["facets"]

    def diagonal(z, a):
        return hypot(z, 2 * radius * sin(a / 2))

    skew = p.get("twist_rad", half_step)
    edge_angles = (skew, skew - 2 * half_step)
    rest = [diagonal(height, a) for a in edge_angles]
    for dz, twist in product(distances, angles):
        sides = [diagonal(height + dz, twist + a) for a in edge_angles]
        yield dict(
            extension_mm=dz,
            twist_rad=twist,
            edge_strains=[x / y - 1 for x, y in zip(sides, rest)],
            inverted=height + dz <= 0,
        )


def predictions(family, p, joint, host):
    rows = []

    def add(check, **values):
        rows.append(dict(check=check, status="conditional", basis="nominal", **values))

    angles, travel = _ranges(joint)
    rotations = [max(map(abs, q)) for q in angles]
    shifts = [max(map(abs, q)) for q in travel]
    s = p["scale_mm"]
    g = p["clearance_mm"]
    if "pin_radius_mm" in p:
        gap = p["bore_radius_mm"] - p["pin_radius_mm"]
        add(
            "journal_fit",
            radial_gap_mm=gap,
            diametral_play_mm=2 * gap,
            tilt_estimate_deg=degrees(atan2(2 * gap, p["bearing_length_mm"])),
            scope="Ideal clearance over one straight bearing span",
        )
    if family == "cross_universal":
        beta = None
        if len(rotations) == 2 and max(rotations) < pi / 2:
            # Intrinsic X and Y articulation tilts nominal input and output axes.
            beta = cos(rotations[0]) * cos(rotations[1])
        add(
            "cardan",
            side_room_mm=(p["clevis_gap_mm"] - p["cross_width_mm"]) / 2,
            speed_ratio_extrema=[beta, 1 / beta] if beta else None,
            scope="Single Cardan, shaft bend fixed at the box corner, ideal bearings",
        )
    if family == "spherical_wrist":
        # Intrinsic XYZ rank is lost when the first and third axes align.
        pitch = rotations[1] if len(rotations) == 3 else None
        add(
            "gimbal_rank",
            singularity_in_box=pitch >= pi / 2 if pitch is not None else None,
            min_abs_determinant=(cos(pitch) if pitch < pi / 2 else 0.0)
            if pitch is not None
            else None,
        )

    if family in {"living_hinge", "flex_universal", "spherical_flexure"}:
        k = p["thickness_mm"] / (2 * p["length_mm"])
        add(
            "bend_strain",
            strain_per_radian=k,
            single_axis_strains=[k * a for a in rotations],
            allowable_rotation_rad=host["allowable_strain"] / k
            if "allowable_strain" in host
            else None,
            scope="Uniform curvature over one leaf, one axis at a time. "
            "Requires deformation analysis for coupled motion or combined loads.",
        )
    if family == "kresling":
        samples = list(
            _fold_states(p, travel[0] if travel else [0.0], angles[0] if angles else [0.0])
        )
        add(
            "fold_compatibility",
            samples=samples,
            scope="Edge strain under imposed end poses. A coupled folding path needs its own specification.",
        )
    if family == "bellows":
        length = p["length_mm"]
        developed = hypot(length, 2 * p["folds"] * 0.36 * s)
        add(
            "bellows_extension",
            developed_length_mm=developed,
            straightening_reserve_mm=developed - length,
            extension_margin_mm=developed - length - travel[0][1] if travel else None,
            scope="Inextensible meridian, ignoring fold radius, self-contact and end constraints",
        )

    if "throat_radius_mm" in p:
        throat, neck = p["throat_radius_mm"], p["neck_radius_mm"]
        head = p.get("ball_radius_mm", p.get("head_radius_mm"))
        undercut = head - throat
        add(
            "capture",
            undercut_mm=undercut,
            neck_gap_mm=throat - neck,
            residual_undercut_mm=undercut - host["measured_set_mm"]
            if "measured_set_mm" in host
            else None,
        )
        if family != "clamp_ball":
            add("insertion_splay", **_beam(p, max(0.0, undercut), host))
        if "ball_radius_mm" in p:
            # A tilted circular neck gives an ellipse plus a center shift at the rim.
            tilt = None
            if len(rotations) == 3 and max(rotations[:2]) < pi / 2:
                tilt = acos(cos(rotations[0]) * cos(rotations[1]))
            rim = sqrt(max(0.0, p["socket_radius_mm"] ** 2 - throat**2))
            add(
                "socket_cone",
                radial_gap_mm=p["socket_radius_mm"] - head,
                rim_height_mm=rim,
                corner_tilt_rad=tilt,
                rim_margin_mm=throat - rim * tan(tilt) - neck / cos(tilt)
                if tilt is not None
                else None,
                scope="Ideal circular lip, local Z neck, intrinsic XYZ chart",
            )
    if family == "lined_ball":
        add(
            "liner_compression",
            liner_mm=p["liner_mm"],
            take_up_mm=g,
            single_gap_over_thickness=g / p["liner_mm"],
            scope="Two initially open interfaces. Effective preload needs a load path and elastomer data.",
        )
    if family in {"clamp_ball", "lined_ball", "friction_hinge"}:
        requested = host.get("service_torque_nm")
        capacity = None
        if {"friction", "normal_force_n", "effective_radius_mm"} <= host.keys():
            capacity = (
                host["friction"] * host["normal_force_n"] * host["effective_radius_mm"] / 1000
            )
        add(
            "friction_estimate",
            torque_nm=capacity,
            demand_nm=requested,
            margin_nm=(capacity - requested if None not in (requested, capacity) else None),
            scope="One effective friction radius under host-specified normal load",
        )

    if family in TEETH:
        step = p["angle_step_deg"]
        positions = host.get("positions_deg", [])
        errors = [abs(a - round(a / step) * step) for a in positions]
        tol = host.get("position_tolerance_deg")
        add(
            "index_grid",
            pitch_deg=step,
            target_deg=positions,
            nearest_error_deg=errors,
            within_tolerance=max(errors) <= tol if errors and tol is not None else None,
            scope="Discrete phase-zero seats only. No arbitrary-angle lock.",
        )
        lift = max(0.0, p["tooth_height_mm"] - g)
        if family == "hirth":
            add(
                "face_release",
                nominal_lift_mm=lift,
                release_margin_mm=(
                    host["release_stroke_mm"] - lift if "release_stroke_mm" in host else None
                ),
            )
        else:
            add("pawl_flexure", **_beam(p, lift, host))
            if family == "ratchet":
                add(
                    "ratchet_direction",
                    ramp_spans_deg=[0.69 * step, 0.04 * step],
                    scope="Asymmetric flanks alone do not establish reverse locking.",
                )

    if family in {"prismatic", "dovetail", "planar"}:
        spare = (
            min(
                p["channel_width_mm"] - p["slide_width_mm"],
                p["throat_width_mm"] - p["neck_width_mm"],
            )
            / 2
        )
        add(
            "guide_capture",
            lateral_room_mm=spare,
            undercut_mm=(p["slide_width_mm"] - p["throat_width_mm"]) / 2,
        )
        if family == "planar":
            add(
                "planar_corner",
                radial_margin_mm=spare - hypot(*shifts) if len(shifts) == 2 else None,
                scope="Circular puck and throat. Yaw about the puck center leaves the profile unchanged.",
            )
    if family in {"magnetic", "rod_connector", "conical_snap", "snap_ball"}:
        cap, load = host.get("pull_capacity_n"), host.get("service_pull_n")
        margin = cap - load if None not in (cap, load) else None
        insufficient = margin is not None and margin < 0
        rows.append(
            dict(
                check="axial_capacity",
                basis="host",
                capacity_n=cap,
                demand_n=load,
                status="unknown" if margin is None else ("fail" if insufficient else "measured"),
                blocker=insufficient,
                margin_n=margin,
                scope="Measured normal pull only, no fatigue or off-axis inference",
            )
        )
        if family == "magnetic":
            shear = host.get("service_shear_n")
            mu = host.get("friction")
            add(
                "magnetic_shear",
                shear_margin_n=(
                    mu * max(0.0, cap - load) - shear
                    if None not in (cap, load, shear, mu)
                    else None
                ),
                scope="Flush faces at the measured magnetic gap, no peel or keying resistance",
            )
    return rows
