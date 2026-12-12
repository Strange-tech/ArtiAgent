"""Conditional operating modes, independent of guidance and capture ranking."""


def operation_options(row, use, process):
    """Keep user actions distinct from the geometry that guides a joint."""
    result = dict(
        intent=use["intent"],
        verified=False,
        material=process.get("material"),
        options=[],
    )
    if "external_torque_nm" in use:
        result["external_torque_nm"] = use["external_torque_nm"]
    if use["intent"] == "free_motion":
        result["options"].append(dict(
            protocol="free_motion",
            states=["assembled", "move", "release"],
            evidence="Preserve running clearance and retain the guide over the stroke.",
        ))
        return result
    if row["joint_type"] not in ("revolute", "continuous"):
        return dict(result, reason="Angle holding needs a rotary joint.")

    # Rank hypotheses by opportunities for access and opposing stock. A
    # bounding span may include voids. It is never a usable thread length.
    seats = []
    for site in row.get("placement", {}).get("sites", []):
        evidence = site["evidence"]
        anchors = evidence.get("anchor_stock", {})
        if not all(n in anchors for n in (row["parent"], row["child"])):
            continue
        spans = {}
        for n in (row["parent"], row["child"]):
            lo, hi = anchors[n]["local_bounds_mm"]
            spans[n] = hi[2] - lo[2]
        seats.append(dict(
            site=site["id"],
            core_access=evidence["open_ends"],
            stock_span_mm=spans,
            cuts=evidence.get("requires_cut", {}),
        ))
    seats.sort(key=lambda s: (not s["core_access"], -min(s["stock_span_mm"].values())))
    result["sites"] = seats[:3]
    result["access"] = (
        "Core access only. Check head sweep, hand access, receiver wall and blind depth."
        if seats and seats[0]["core_access"] else
        "No screened axial approach. Probe side actuation or a split support."
    )
    result["options"] = [
        dict(
            protocol="release_adjust_lock",
            states=["release", "adjust", "seat", "clamp", "hold", "release"],
            evidence="Compare a hand screw or side clamp. Seat both thrust faces "
                     "before bottoming. Retain the pivot even when loosened.",
        ),
        dict(
            protocol="friction_hold",
            states=["preload", "adjust_under_drag", "hold", "readjust"],
            evidence="A friction hinge needs a sustained compression path. Compare "
                     "breakaway effort with gravity and applied moments.",
        ),
        dict(
            protocol="positive_lock",
            states=["disengage", "adjust", "engage", "hold"],
            evidence="Check release travel and load faces. Indexing only suits allowed discrete angles.",
        ),
    ]
    result["scope"] = (
        "Conditional alternatives. Preserve the full released motion. Check material "
        "relaxation, preload and holding torque independently. Stock spans may contain voids."
    )
    return result
