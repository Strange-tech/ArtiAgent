"""Source-only FDM planning before designing the physical constraints."""

import numpy as np
import trimesh


# Assembly axis and sign that become bed +Z, and the corresponding XYZ rotation.
_POSES = (
    (2, 1, (0, 0, 0)), (2, -1, (180, 0, 0)),
    (1, 1, (90, 0, 0)), (1, -1, (-90, 0, 0)),
    (0, 1, (0, -90, 0)), (0, -1, (0, 90, 0)),
)
_BED_EPS_MM = 1e-4  # Alignment tolerance for float32 STL coordinates.


def _measure(work, info):
    """One link remains one unit even when specified by several visuals."""
    visuals = [
        trimesh.load(work / "inputs" / (v["module"] + ".stl"), force="mesh")
        for v in info["visuals"]
    ]
    if not visuals or any(not m.is_volume for m in visuals):
        raise ValueError("Expected closed solid source visuals")
    mesh = visuals[0] if len(visuals) == 1 else trimesh.boolean.union(visuals, engine="manifold")
    if not mesh.is_volume:
        raise ValueError("Unresolved source link geometry")
    lo, hi = mesh.bounds
    faces = mesh.triangles
    measures = []
    for axis, sign, _ in _POSES:
        z = sign * faces[:, :, axis]
        bottom = lo[axis] if sign > 0 else -hi[axis]
        on_bed = z.max(axis=1) <= bottom + _BED_EPS_MM
        down = sign * mesh.face_normals[:, axis] < -np.sqrt(.5)
        measures.append((float(bottom), float(mesh.area_faces[on_bed].sum()),
                         float(mesh.area_faces[down & ~on_bed].sum())))
    return lo, hi, measures


def _placements(stock, names, bed):
    lo = np.min([stock[n][0] for n in names], axis=0)
    hi = np.max([stock[n][1] for n in names], axis=0)
    for i, (axis, _, angle) in enumerate(_POSES):
        size = hi - lo
        size[axis], size[2] = size[2], size[axis]
        width, depth, height = size
        fit = None
        if bed is not None:
            fit = bool(width <= bed[0] and depth <= bed[1] and height <= bed[2])
            if not fit and depth <= bed[0] and width <= bed[1] and height <= bed[2]:
                angle = (*angle[:2], 90)
                fit = True
        plane = min(stock[n][2][i][0] for n in names)
        starts, tangent = {}, []
        contact = downward = 0.
        for name in names:
            bottom, flat, hanging = stock[name][2][i]
            downward += hanging
            if bottom - plane > _BED_EPS_MM:
                starts[name] = round(bottom - plane, 4)
                downward += flat
            elif flat == 0:
                tangent.append(name)
            else:
                contact += flat
        yield dict(rotation_xyz_deg=list(angle), fits_bed=fit, height_mm=round(float(height), 4),
                   elevated_starts_mm=starts, no_flat_contact=tangent,
                   bed_contact_mm2=round(contact, 3), downward_over_45_deg_mm2=round(downward, 3))


def _priority(pose):
    return (pose["fits_bed"] is False,
            len(pose["elevated_starts_mm"]) + len(pose["no_flat_contact"]),
            pose["downward_over_45_deg_mm2"], pose["height_mm"], -pose["bed_contact_mm2"])


def fabrication_options(work, source, contract):
    """Compare shared and independent rest-pose placements without editing the source."""
    fixed = contract["fixed_plan"]
    process = fixed.get("process") or {}
    links = source.get("links", {})
    if (len(links) < 2 or contract.get("guidance") == "c2_only"
            or not isinstance(process, dict)
            or str(process.get("method", "")).upper() not in ("FDM", "FFF")):
        return None
    report = dict(
        verified=False, link_count=len(links),
        scope="Source links at rest, six axis placements per unit. Prefer bed fit, then fewer "
              "unseated links, smaller downward area above 45 degrees and less height. "
              "These are geometric proxies. Bridging, internal supports, packing, stability, release "
              "and post-print assembly are unresolved. Recheck the edited geometry with C2.",
        provisional_bed=fixed.get("bed_provisional", False) or fixed.get("bed_mm") is None,
    )
    try:
        bed = None
        if fixed.get("bed_mm") is not None:
            margin = float(fixed.get("plate_margin_mm", 5))
            bed = np.asarray(fixed["bed_mm"], float)
            if bed.shape != (3,) or not np.isfinite(bed).all() or not np.isfinite(margin) or margin < 0:
                raise ValueError("Invalid bed or plate margin")
            bed = bed - [2 * margin, 2 * margin, 0]
            if min(bed) <= 0:
                raise ValueError("Invalid bed or plate margin")
        stock = {n: _measure(work, link) for n, link in links.items()}
    except (OSError, ValueError, RuntimeError, TypeError, KeyError, ArithmeticError) as exc:
        return dict(report, state="unknown", reason=str(exc))

    independent = {n: min(_placements(stock, [n], bed), key=_priority) for n in links}
    report.update(state="screened", sequential=dict(
        rotations_xyz_deg={n: p["rotation_xyz_deg"] for n, p in independent.items()},
        outside_bed=[n for n, p in independent.items() if p["fits_bed"] is False],
        no_flat_contact=[n for n, p in independent.items() if p["no_flat_contact"]],
        downward_over_45_deg_mm2=round(sum(p["downward_over_45_deg_mm2"] for p in independent.values()), 3),
        bed_contact_mm2=round(sum(p["bed_contact_mm2"] for p in independent.values()), 3),
    ))
    if fixed.get("separate_installation_required"):
        report["guidance"] = "Separate installation required. Plan the insertion path and retention of each part."
        return report

    poses = sorted(_placements(stock, links, bed), key=_priority)
    best = poses[0]
    report["print_in_place"] = dict(
        best, poses=poses, fitting_pose_count=None if bed is None else sum(p["fits_bed"] for p in poses),
        elevated_count=len(best["elevated_starts_mm"]),
    )
    if len(links) > 2:
        pairs = []
        virtual = {name for group in contract.get("mechanisms", [])
                   for name in group.get("virtual_outputs", [])}
        for joint in source["joints"]:
            if joint["name"] in virtual:
                continue
            names = [joint["parent"], joint["child"]]
            pair = min(_placements(stock, names, bed), key=_priority)
            if pair["fits_bed"] is not False and not pair["elevated_starts_mm"] and not pair["no_flat_contact"]:
                pairs.append(dict(pair, members=names))
        report["hybrid"] = dict(shared_bed_pairs=pairs, pair_count=len(pairs))
    limit = ""
    if best["fits_bed"] is False:
        limit = "No sampled orientation fits the group. "
    elif best["elevated_starts_mm"] or best["no_flat_contact"]:
        limit = "Some members lack flat bed contact even in the best sampled group pose. "
    report["guidance"] = (
        limit + "Compare a shared print with independent units and local groups. For elevated "
        "starts plan deposition and support removal without trapping motion. "
        "For separately printed interfaces verify insertion, retention and travel."
    )
    return report


def compact(report):
    """Bound the prompt for large mechanisms. Keep full measurements in synthesis.json."""
    if report.get("state") != "screened":
        return report
    result = dict(report)
    seq = dict(report["sequential"])
    seq["rotations_xyz_deg"] = dict(list(seq["rotations_xyz_deg"].items())[:16])
    for key in ("outside_bed", "no_flat_contact"):
        seq[key + "_count"] = len(seq[key])
        seq[key] = seq[key][:12]
    result["sequential"] = seq
    if "print_in_place" in report:
        shared = dict(report["print_in_place"])
        shared.pop("poses")
        shared["no_flat_contact_count"] = len(shared["no_flat_contact"])
        shared["no_flat_contact"] = shared["no_flat_contact"][:12]
        starts = sorted(shared["elevated_starts_mm"].items(), key=lambda item: -item[1])
        shared["elevated_starts_mm"] = dict(starts[:12])
        result["print_in_place"] = shared
    if "hybrid" in report:
        result["hybrid"] = dict(report["hybrid"], shared_bed_pairs=report["hybrid"]["shared_bed_pairs"][:4])
    return result
