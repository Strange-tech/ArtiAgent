"""C2 support screens in the shared plate frame. No physical support test is implied."""

import math
from pathlib import Path

import numpy as np
import trimesh

from .printing import support_warning
from .route import groups


# Same geometric plane tolerance as plates.support. A sub-layer offset still
# needs review: the slicer may close the intended gap on the first layer.
BED_EPS_MM = 1e-4


def _flag(value):
    return {"0": False, "1": True, "false": False, "true": True}.get(str(value).strip().lower())


def _alerts(record):
    diagnostics = record.get("diagnostics", {})
    for item in diagnostics.get("messages", []) + record.get("warnings", []):
        details = item if isinstance(item, dict) else {"message": str(item)}
        message = details.get("message") or details.get("msg") or ""
        if alert := support_warning(message):
            yield dict(details, message=message, **alert)


def _plate_check(plate, record):
    """A configured support option is distinct from evidence of actual support paths."""
    features = record.get("features", [])
    support_feature = any(f.casefold().startswith(("support", "raft")) for f in features)
    used = _flag(record.get("support_used"))
    enabled = _flag(record.get("profile", {}).get("enable_support"))
    warnings = list(_alerts(record))
    reasons = [w["message"] for w in warnings]
    if record.get("status") != "pass":
        used = None
        reasons.append("No successful slice for this plate")
    elif support_feature and used is False:
        used = None
        reasons.append("Support or raft commands contradict the reported support usage")
    elif support_feature:
        used = True
    elif used is None:
        reasons.append("Missing support usage evidence")
    if "diagnostics" in record and ("parse_error" in record["diagnostics"] or not record["diagnostics"]):
        reasons.append("Slicer diagnostics missing or unreadable")
    units = {w["print_unit"] for w in warnings if w.get("print_unit")}
    return dict(
        stage="support_feasibility", plate=plate,
        part=next(iter(units)) if len(units) == 1 else None,
        status="unknown" if reasons else "pass",
        reason=" ".join(reasons) if reasons else "No support warning in the plate diagnostics",
        next_action="Review support coverage and compare alternative placements." if reasons else None,
        diagnostics=dict(messages=warnings), support_used=used, support_enabled=enabled,
        features=features,
        scope="Slice warnings and support usage only. Bridges and overhang walls alone are not failures.",
    )


def _component_check(meshes, item, members, plan, info, record):
    angles = item.get("rotation_xyz_deg", plan.get("print_rotation_deg", {}).get(item["part"], [0, 0, 0]))
    # All members share one transform. Both the final bed yaw and XY placement
    # preserve Z. Never call print_mesh separately on individual members here.
    vertical = trimesh.transformations.euler_matrix(*np.deg2rad(angles), axes="sxyz")[2, :3]
    bounds = {}
    flat_area = {}
    for name in members:
        mesh = meshes[name]
        z = mesh.vertices @ vertical
        bounds[name] = (float(z.min()), float(z.max()))
        flat_area[name] = float(mesh.area_faces[z[mesh.faces].max(axis=1) <= z.min() + BED_EPS_MM].sum())
    ground = min(lo for lo, hi in bounds.values())
    starts = {name: lo - ground for name, (lo, hi) in bounds.items()}
    floating = [n for n in starts if starts[n] > BED_EPS_MM]
    grazing = [n for n in starts if n not in floating and not flat_area[n]]
    row = dict(stage="floating_components", plate=info["plate"], part=item["part"],
               member_min_z_mm=starts, floating_parts=floating, support_used=info["support_used"],
               frame="build_plate", rotation_xyz_deg=angles, next_action=None, grazing_parts=grazing,
               scope="Nominal shared placement and slice evidence. Actual first-layer adhesion is untested.")
    if not floating:
        if grazing:
            row.update(status="unknown", reason="Point or line contact only for " + ", ".join(grazing),
                       next_action="Check each member's first-layer paths and compare bed-facing sides.")
            return row
        return dict(row, status="pass", reason="All unit members reach the bed plane")

    profile = record.get("profile", {})
    initial = record.get("initial_layer_height_mm") or profile.get("initial_layer_print_height")
    try:
        first = float(initial or profile.get("layer_height"))
        if not math.isfinite(first) or first <= 0:
            first = None
    except (ValueError, TypeError):
        first = None
    source = ("initial_layer_print_height" if initial else "nominal_layer_height") if first else None
    # A completely empty interval between two disconnected sets of solids is
    # direct evidence. Z overlap alone says nothing about support underneath.
    empty = []
    if first is not None:
        for n in floating:
            start = bounds[n][0]
            lower = max(hi for lo, hi in bounds.values() if lo < start)
            if start - lower > first + BED_EPS_MM:
                empty.append(n)
    warned = any(w["kind"] == "floating_regions" and w.get("print_unit") == item["part"]
                 for w in info["diagnostics"]["messages"])
    off_first = first is not None and max(starts.values()) > first + BED_EPS_MM
    conflict = info["support_used"] is False and (bool(empty) or (warned and off_first))
    reason = (
        "Detached members start above the bed with no generated support and "
        + ("a clear vertical gap." if empty else "a floating-region warning for this unit.")
        if conflict else "Off-bed members need individual support and release evidence."
    )
    row.update(status="fail" if conflict else "unknown", reason=reason,
               empty_interval_parts=empty, layer_reference_mm=first, layer_reference_source=source,
               next_action="Compare common orientations or regroup the affected members. "
                           "Recheck installation and retention after any change.")
    return row


def support_checks(meshes, plan, checks):
    """Screen every plate separately, using its own slice and the declared unit membership."""
    grouping = groups(plan)
    layout = next((r for r in checks if r["stage"] == "plate_layout"), {})
    slices = {r.get("plate"): r for r in checks if r["stage"] == "slice"}
    rows = []
    for plate in layout.get("plates", []):
        key = Path(plate["file"]).stem
        record = slices.get(key, {})
        info = _plate_check(key, record)
        rows.append(info)
        for item in plate["items"]:
            name = item["part"]
            members = grouping.get(name, [name])
            if (sorted(item.get("members", members)) != sorted(members)
                    or any(n not in meshes for n in members)):
                rows.append(dict(stage="floating_components", plate=key, part=name, status="unknown",
                                 reason="Missing or inconsistent print unit members",
                                 next_action="Check the print unit inventory and regenerate the layout."))
                continue
            rows.append(_component_check(meshes, item, members, plan, info, record))
            if len(members) > 1:
                check = info["support_used"] is not False
                rows.append(dict(
                    stage="support_removal", plate=key, part=name, support_used=info["support_used"],
                    status="unknown" if check else "not_applicable",
                    reason="Removal access inside the shared print is unverified." if check
                           else "No generated supports to remove.",
                    next_action="Check support access and release on the actual assembly." if check else None,
                ))
    if not rows:
        rows.append(dict(stage="support_feasibility", plate=None, part=None, status="unknown",
                         diagnostics=dict(messages=[]), support_used=None, support_enabled=None,
                         reason="No plate layout for support screening", next_action="Resolve the layout."))
    return rows
