"""C1 mechanisms. Dimensions are drawing inputs, never measured performance."""

import math


def _entry(title, target, role, parts, materials="single"):
    return dict(title=title, target=target, role=role, parts=parts.split(), materials=materials)


FAMILIES = {
    "print_in_place_hinge": _entry("Captive knuckles", "revolute", "co_print", "frame leaf"),
    "knuckle_hinge": _entry(
        "Removable axle and fork keeper", "revolute", "insert", "frame leaf pin keeper"
    ),
    "living_hinge": _entry("Thin web hinge", "revolute", "compliant", "flexure", "flexible"),
    "friction_hinge": _entry(
        "Adjustable shoulder clamp", "revolute", "friction", "frame leaf bolt"
    ),
    "snap_ball": _entry("Slotted spherical socket", "spherical", "snap", "socket ball"),
    "clamp_ball": _entry("Split spherical clamp", "spherical", "friction", "socket ball bolt"),
    "lined_ball": _entry(
        "Lined spherical socket",
        "spherical",
        "friction",
        "socket ball liner",
        "rigid + flexible liner",
    ),
    "hollow_ball": _entry("Through-bore ball", "spherical", "routing", "socket ball"),
    "cross_universal": _entry("Cross and yokes", "universal", "co_print", "fork_in fork_out cross"),
    "flex_universal": _entry(
        "Orthogonal flexible coupling", "universal", "compliant", "flexure", "flexible"
    ),
    "spherical_wrist": _entry(
        "Three-axis gimbal", "spherical", "co_print", "outer middle inner spindle"
    ),
    "indexing_gear": _entry("Toothed detent", "revolute", "index", "stator wheel"),
    "hirth": _entry("Hirth face coupling", "revolute", "index", "base face"),
    "ratchet": _entry("Ratchet and spring pawl", "revolute", "index", "stator wheel"),
    "spherical_flexure": _entry(
        "Inclined leaf suspension", "spherical", "compliant", "flexure", "flexible"
    ),
    "kresling": _entry("Kresling folded tube", "coupled", "compliant", "flexure", "flexible"),
    "bellows": _entry("Corrugated shell", "compliant", "compliant", "flexure", "flexible"),
    "conical_snap": _entry("Conical snap closure", "fixed", "snap", "socket plug"),
    "dovetail": _entry("Dovetail slide", "prismatic", "insert", "rail slide"),
    "rod_connector": _entry("Two-way rod hub", "fixed", "insert", "hub rod_x rod_y"),
    "magnetic": _entry(
        "Recessed magnetic closure", "fixed", "closure", "base cap", "magnetic inserts"
    ),
    "prismatic": _entry("T-guide", "prismatic", "insert", "rail slide"),
    "cylindrical": _entry("Plain cylindrical pair", "cylindrical", "insert", "sleeve shaft"),
    "planar": _entry("Flat puck in a retained slide", "planar", "co_print", "guide puck"),
}

TEETH = {"indexing_gear", "ratchet", "hirth"}
OPTIONS = {family: ["teeth"] if family in TEETH else [] for family in FAMILIES}
OPTIONS["hollow_ball"] = ["bore_radius_mm"]
OPTIONS["magnetic"] = ["magnet_radius_mm", "magnet_thickness_mm"]
OPTIONS["kresling"] = ["facets"]
OPTIONS["bellows"] = ["folds"]


def _size(number, name):
    if type(number) not in (int, float) or number <= 0 or number > 1e5 or not math.isfinite(number):
        raise ValueError(f"Expected positive finite {name}")
    return float(number)


def parameters(family, *, scale_mm=10.0, clearance_mm=0.3, **options):
    """Nominal dimensions. The relative bounds protect template topology."""
    if type(family) is not str or family not in FAMILIES:
        raise ValueError("Unknown joint family")
    if set(options) - set(OPTIONS[family]):
        raise ValueError(f"Options for {family}: {OPTIONS[family]}")
    s = _size(scale_mm, "scale_mm")
    g = _size(clearance_mm, "clearance_mm")
    if not 1 <= s <= 1000 or not 0.006 <= g / s <= 0.075:
        raise ValueError(
            "Template expects scale_mm in [1,1000] and clearance_mm/scale_mm in [.006,.075]"
        )

    def count(key, default, low, high):
        n = options.get(key, default)
        if type(n) is not int or not low <= n <= high:
            raise ValueError(f"Expected integer {key} in [{low},{high}]")
        return n

    def size(key, default, low, high):
        value = _size(options.get(key, s * default), key)
        if not low * s <= value <= high * s:
            raise ValueError(f"{key} must lie in [{low * s},{high * s}]")
        return value

    p = dict(scale_mm=s, clearance_mm=g)
    if family in {"print_in_place_hinge", "knuckle_hinge", "friction_hinge"}:
        clamp = family == "friction_hinge"
        r = (0.35 if clamp else 0.32) * s
        p.update(
            pin_radius_mm=r,
            bore_radius_mm=r + g,
            bearing_length_mm=0.5 * s - g / 2 if clamp else 1.1 * s,
        )
    if family in {"friction_hinge", "clamp_ball"}:
        p.update(lead_mm=0.28 * s, thread_radius_mm=0.34 * s)
    if family in {"snap_ball", "clamp_ball", "lined_ball", "hollow_ball"}:
        inner = s + g
        p.update(
            ball_radius_mm=s,
            socket_radius_mm=inner,
            neck_radius_mm=0.23 * s,
            throat_radius_mm=math.sqrt(inner**2 - (0.55 * s) ** 2),
            arm_length_mm=0.95 * s,
            arm_thickness_mm=0.20 * s,
        )
        if family == "lined_ball":
            p["liner_mm"] = p["arm_thickness_mm"] = 0.15 * s
        if family == "hollow_ball":
            p["bore_radius_mm"] = size("bore_radius_mm", 0.12, 0.05, 0.175)
    if family == "cross_universal":
        p.update(
            pin_radius_mm=0.20 * s,
            bore_radius_mm=0.20 * s + g,
            clevis_gap_mm=1.24 * s,
            cross_width_mm=0.62 * s,
            bearing_length_mm=0.52 * s,
        )
    if family == "spherical_wrist":
        p.update(pin_radius_mm=0.12 * s, bore_radius_mm=0.12 * s + g, bearing_length_mm=0.38 * s)
    if family in TEETH:
        teeth = count("teeth", 16, 8, 36)
        p.update(
            teeth=teeth, pitch_radius_mm=s, angle_step_deg=360 / teeth, tooth_height_mm=0.18 * s
        )
        if family != "hirth":
            p.update(arm_length_mm=1.2 * s, arm_thickness_mm=0.09 * s)
    flex = {
        "living_hinge": (0.06, 0.60, 1.6),
        "flex_universal": (0.10, 0.70, 1.15),
        "spherical_flexure": (0.07, 1.2 / math.cos(math.pi / 6), 0.34),
        "kresling": (0.07, 1.7, 2.0),
        "bellows": (0.09, 3.2, 2.2),
    }
    if family in flex:
        thickness, length, width = flex[family]
        p.update(thickness_mm=thickness * s, length_mm=length * s, width_mm=width * s)
    if family == "kresling":
        p["facets"] = count("facets", 6, 4, 12)
        p["twist_rad"] = 1.4 * math.pi / p["facets"]
    if family == "bellows":
        p["folds"] = count("folds", 4, 2, 8)
    if family == "conical_snap":
        p.update(
            head_radius_mm=0.68 * s,
            neck_radius_mm=0.37 * s,
            throat_radius_mm=0.55 * s,
            arm_length_mm=1.1 * s,
            arm_thickness_mm=0.17 * s,
        )
    if family in {"prismatic", "dovetail", "planar"}:
        planar = family == "planar"
        p.update(
            slide_width_mm=1.6 * s if planar else 1.2 * s,
            neck_width_mm=0.50 * s,
            throat_width_mm=1.1 * s if planar else 0.5 * s + 2 * g,
            channel_width_mm=2.2 * s if planar else 1.2 * s + 2 * g,
            engagement_mm=0.32 * s if planar else 1.25 * s,
        )
    if family in {"cylindrical", "rod_connector"}:
        p.update(
            pin_radius_mm=0.33 * s,
            bore_radius_mm=0.33 * s + g,
            bearing_length_mm=s if family == "cylindrical" else 0.6 * s - g,
        )
    if family == "magnetic":
        p.update(
            magnet_radius_mm=size("magnet_radius_mm", 0.40, 0.2, 0.58),
            magnet_thickness_mm=size("magnet_thickness_mm", 0.22, 0.10, 0.4),
        )
    return p
