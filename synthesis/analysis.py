"""Automatic, source-only C1 analysis. All coordinates are in millimetres."""

import json
from pathlib import Path

import numpy as np

from .installation_sites import find_sites
from .dof import MULTI, guide
from .fabrication import compact as compact_fabrication, fabrication_options
from .local_geometry import measure, neighborhood
from .mechanisms import rank
from .missing_constraints import identify
from .operation import operation_options
from .parameters import stock_allowance


def analyze_joint(work, joint, region, wall, gap, policy=None):
    name = joint["name"]
    row = dict(
        joint=name,
        joint_type=joint["type"],
        verified=False,
        parent=joint["parent"],
        child=joint["child"],
    )
    multi = joint["type"] in MULTI
    if not multi and joint["type"] not in ("revolute", "continuous", "prismatic"):
        return dict(
            row, state="unsupported", reason="No guide model for this joint type"
        )
    try:
        data = neighborhood(work, name)
        data.region = region
        row.update(local_to_world=data.local_to_world.tolist())
        if policy is not None and not multi:
            from .travel import plan_limits

            try:
                row["travel"] = plan_limits(data, policy, wall, float(gap[0]))
            except (ValueError, RuntimeError, ArithmeticError, KeyError) as exc:
                row["travel"] = dict(**policy, state="unknown", reason=str(exc))
        # Include off-axis edit windows (e.g. both ears of a fan).
        boxes = list(region["boxes_mm"])
        for link in (joint["parent"], joint["child"]):
            boxes.extend(region.get("link_boxes_mm", {}).get(link, []))
        world_extent = np.max(
            np.abs(np.array(boxes) - data.local_to_world[:3, 3]), axis=(0, 1)
        )
        radius = max(1.0, float(np.linalg.norm(world_extent)))
        row["material"] = measure(data, radius_mm=radius)["links"]
        if not multi:
            row["motion"] = identify(data)
        if data.invalid_links:
            return dict(
                row,
                state="unknown",
                invalid_links=data.invalid_links,
                reason="Invalid source solids",
            )
        if multi:
            return guide(row, data, radius, wall, gap)
        row["placement"] = find_sites(data, wall_mm=wall, gap_mm=float(gap[0]))
        row["mechanisms"] = rank(joint, row["motion"], row["placement"]["sites"], gap)
        if "travel" in row:
            row["mechanisms"].pop("optional_stops", None)
        row["state"] = row["mechanisms"]["state"]
        if row["motion"].get("target_obstructions"):
            row["state"] = "target_obstructed"
        if row["motion"].get("state") == "unknown":
            row["reason"] = row["motion"].get("reason", "Source motion unresolved")
        return row
    except (ValueError, RuntimeError, OSError, ArithmeticError) as exc:
        # One bad solid must not erase other joints or turn an unknown into a pass.
        return dict(row, state="unknown", reason=str(exc))


def analyze(work, *, region=None):
    work = Path(work)

    def read(n):
        return json.loads((work / n).read_text())

    source = read("source.json")
    contract = read("constraints.json")
    from .mechanisms import resolve_mechanisms, suggest_mechanisms
    mechanisms = resolve_mechanisms(source, contract)
    roles = {n: dict(name=m["name"], driver=m["driver"],
                     role="driver" if n == m["driver"] else "follower",
                     measured_output=n in m["outputs"], virtual_output=n in m.get("virtual_outputs", []))
             for m in mechanisms for n in [m["driver"], *m["followers"]]}
    if region is None:
        region = read("edit_region.json")
    from verification.motion_range import policies

    rules = policies(source, contract.get("independent_c2", {}).get("overrides"))
    wall = stock_allowance(contract["fixed_plan"])
    gap = contract["gap_mm"]
    rows = []
    for joint in source["joints"]:
        if joint["type"] == "fixed":
            continue
        name = joint["name"]
        row = analyze_joint(work, joint, region, wall, gap, rules[name])
        if name in roles:
            row["mechanism"] = roles[name]
            row["isolated_probe"] = dict(state=row["state"], reason=row.get("reason"),
                                         scope="Other coordinates fixed", diagnostic_only=True)
            if row["state"] not in ("unknown", "unsupported"):
                row.update(state="coupled", reason="Evaluate the shared path. Isolated obstructions are diagnostic.")
        use = contract.get("joint_use", {}).get(name)
        if use:
            row["operation"] = operation_options(
                row, use, contract["fixed_plan"].get("process") or {}
            )
        rows.append(row)
    report = dict(
        version=2,
        mechanisms=[{k:v for k,v in m.items() if k != "waypoints"} for m in mechanisms],
        mechanism_suggestions=suggest_mechanisms(source, contract),
        verified=False,
        stock_allowance_mm=wall,
        gap_mm=gap,
        scope=(
            "Source geometry only. Needs are finite observed escapes at the tested scale. "
            "Sites and ideal guide responses are conditional. A missing site, blocked probe "
            "or absence of escapes proves neither impossibility nor confinement. Resolve "
            "target obstructions first. Recheck actual geometry, assembly, travel, play "
            "and connector retention after edits. Use the frozen travel policy for stops. Holding under load needs separate evidence."
        ),
        joints=rows,
    )
    fabrication = fabrication_options(work, source, contract)
    if fabrication is not None:
        report["fabrication"] = fabrication
    return report


def select(report, name):
    matches = [j for j in report["joints"] if j["joint"] == name]
    if len(matches) != 1:
        raise ValueError(
            f"Choose one joint from {[j['joint'] for j in report['joints']]}"
        )
    return matches[0]


def summary(report):
    """Bound prompt size while keeping the evidence and unaddressed paths discoverable."""
    out = {k: v for k, v in report.items() if k != "joints"}
    if "fabrication" in report:
        out["fabrication"] = compact_fabrication(report["fabrication"])
    out["detail"] = (
        "Call joint_analysis(joint) for path IDs, sites, evidence and other layouts."
    )
    out["joints"] = []
    for j in report["joints"]:
        row = {
            k: j[k]
            for k in ("joint", "joint_type", "state", "reason", "local_to_world", "operation",
                      "guidance", "mechanism", "isolated_probe")
            if k in j
        }
        if "travel" in j:
            t = j["travel"]
            row["travel"] = dict(t, candidates=t.get("candidates", [])[:1])
        m = j.get("motion", {})
        row.update(
            needs=[
                dict(kind=n["kind"], directions=n["directions"])
                for n in m.get("needs", [])
            ],
            target_obstructions=[] if j.get("mechanism") else m.get("target_obstructions", []),
            possible_overtravel=[] if j.get("mechanism") else m.get("limit_overtravel", []),
            unknown_paths=len(m.get("untested_or_unknown", [])),
        )
        layouts = j.get("mechanisms", {})
        row["optional_stops"] = [
            dict(o, options=o["options"][:1]) if "options" in o else o
            for o in layouts.get("optional_stops", [])
        ]
        if "travel" in j:
            row.pop("optional_stops", None)
        if layouts.get("reason"):
            row["selection_note"] = layouts["reason"]
        sites = j.get("placement", {}).get("sites", [])
        row["site_count"] = len(sites)
        if layouts.get("candidates"):
            best = layouts["candidates"][0]
            row["conditional_layout"] = {
                k: v
                for k, v in best.items()
                if k not in ("closure_mm", "predicted_intercepts")
            }
            row["predicted_count"] = len(best["predicted_intercepts"])
            row["alternatives"] = [
                dict(
                    family=c["family"],
                    sites=c["sites"],
                    unresolved_count=len(c["unresolved"]),
                )
                for c in layouts["candidates"][1:5]
            ]
        selected = set(row.get("conditional_layout", {}).get("sites", []))
        row["sites"] = [
            dict(
                id=s["id"],
                center_world_mm=s["center_world_mm"],
                axial_interval_mm=s["axial_interval_mm"],
                bounds=s["bounds"],
                open_ends_at_minimum_core=s["evidence"]["open_ends"],
            )
            for s in sorted(sites, key=lambda s: s["id"] not in selected)[:6]
        ]
        out["joints"].append(row)
    return out
