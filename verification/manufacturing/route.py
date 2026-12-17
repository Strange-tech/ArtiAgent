"""Build units share one rigid bed transform; their members remain independent C2 solids."""
from itertools import combinations
import hashlib
import json
from pathlib import Path
import os

import numpy as np
import trimesh

from ..geometry import pair
from ..solids import solid
from ..incremental import key

PRINT_SCREENS = ("floating_components", "support_feasibility", "support_removal", "thread_printability")


def groups(plan):
    """The assembly step names the printed unit by its first member."""
    steps = plan.get("assembly", [])
    result = {}
    for step in steps:
        if "print_with" not in step:
            continue
        extra = step["print_with"]
        if not isinstance(extra, list) or not extra or not all(isinstance(n, str) for n in extra):
            raise ValueError("print_with requires a nonempty list of part names")
        result[step["part"]] = [step["part"], *extra]
    if result:
        names = [n for s in steps for n in [s["part"], *s.get("print_with", [])]]
        if sorted(names) != sorted(plan["parts"]):
            raise ValueError("Assembly units must cover every physical part exactly once")
        if plan.get("separate_installation_required", False):
            raise ValueError("Frozen process requires separate installation")
    return result


def print_units(meshes, plan):
    co = groups(plan)
    if not co:
        return meshes, plan
    rotations = plan.get("print_rotation_deg", {})
    if rotations.keys() - plan["parts"].keys():
        raise ValueError("Unknown part in print_rotation_deg")
    units = {}
    poses = {}
    for step in plan["assembly"]:
        name = step["part"]
        members = co.get(name, [name])
        specified = [rotations[n] for n in members if n in rotations]
        if specified:
            if any(not np.array_equal(a, specified[0]) for a in specified):
                raise ValueError("Co-printed parts need one shared print rotation")
            poses[name] = specified[0]
        if all(n in meshes for n in members):
            units[name] = meshes[name] if len(members) == 1 else trimesh.util.concatenate([meshes[n] for n in members])
    unit_plan = dict(plan, parts={s["part"]: plan["parts"][s["part"]] for s in plan["assembly"]},
                     print_rotation_deg=poses, unit_members=co)
    return units, unit_plan


def clearance_rows(meshes, plan):
    rows = []
    for name, members in groups(plan).items():
        if any(n not in meshes for n in members):
            rows.append(dict(stage="co_print_gap", part=name, status="unknown", reason="Incomplete unit"))
            continue
        solids = {n: solid(meshes[n]) for n in members}
        limit = plan.get("print_in_place_gap_mm")
        if limit is not None and (type(limit) not in (int, float) or not np.isfinite(limit) or limit <= 0):
            raise ValueError("print_in_place_gap_mm must be finite and positive")
        for a, b in combinations(members, 2):
            measurement = pair(solids[a], solids[b])
            gap = measurement.get("surface_gap_mm", 0)
            state = "fail" if gap <= 0 or (limit is not None and gap < limit) else "unknown" if limit is None else "pass"
            rows.append(dict(stage="co_print_gap", part=name, parts=[a,b], status=state,
                             required_mm=limit, **measurement))
    return rows


def combine(rows):
    states = [r["status"] for r in rows]
    if "fail" in states:
        return "fail"
    return "pass" if states and all(s in ("pass","not_applicable") for s in states) else "unknown"


def report_view(report):
    """Project archived builds onto current checks, without rewriting the evidence."""
    retired = "wall_samples"
    route = report.get("fabrication_route") or {}
    rows = report.get("checks", [])
    if retired not in route.get("gates", {}) and not any(r["stage"] == retired for r in rows):
        return report
    rows = [r for r in rows if r["stage"] != retired]
    if retired in route.get("gates", {}):
        gates = {k: v for k, v in route["gates"].items() if k != retired}
        route = dict(route, gates=gates,
                     status=combine([dict(status=v) for v in gates.values()]),
                     unresolved=[k for k, v in gates.items() if v != "pass"])
        rows = [route if r["stage"] == "fabrication_route" else r for r in rows]
    return dict(report, checks=rows, fabrication_route=route)


def route_evidence(report, plan, source):
    checks = report["checks"]
    co = groups(plan)
    mode = "sequential" if not co else "print_in_place" if len(plan["assembly"]) == 1 else "hybrid"
    stages = ["geometry", "print_export", "plate_layout", "slice", "assembly", "build_volume"]
    # Do not retroactively invent observations for pre-fidelity archives.
    if any(c["stage"] == "slicing_fidelity" for c in checks):
        stages.append("slicing_fidelity")
    stages.extend(s for s in PRINT_SCREENS if any(c["stage"] == s for c in checks))
    if report.get("snap_contact"):
        stages.append("snap_contact")
    gates = {s: combine([r for r in checks if r["stage"] == s]) for s in stages}
    if report.get("missing_parts"):
        gates["inventory"] = "fail"
    result = dict(stage="fabrication_route", mode=mode, gates=gates, units=co,
                  scope="Nominal geometric assembly and sliced manufacture. Co-prints additionally require an observed release and travel test.")
    if co:
        gaps = [r for r in checks if r["stage"] == "co_print_gap"]
        gates["co_print_gap"] = combine(gaps)
        from .calibration import process_evidence
        evidence = process_evidence(co, checks, plan)
        result["clearance_evidence"] = evidence
        if "slice_profile_mismatch" in evidence["missing_configuration"]:
            gates["process_match"] = "fail"
        if evidence["process_limit"] == "coupon_screen":
            if gates["co_print_gap"] != "fail":
                gates["co_print_gap"] = ("pass" if evidence["minimum_surface_gap_mm"] >= evidence["required_mm"] else "fail")
        elif evidence["process_limit"] == "partial_coupon_risk" or (
                plan.get("co_print_calibration") is not None and evidence["missing_configuration"]):
            if gates["co_print_gap"] != "fail":
                gates["co_print_gap"] = "unknown"
        moving = [j["name"] for j in source["joints"] if j["type"] != "fixed"]
        motion = {r["joint"]:r["coverage"] for r in checks if r["stage"] == "motion_range"}
        gates["intended_travel"] = combine([dict(status=motion.get(j,"unknown")) for j in moving]) if moving else "pass"
        gates["first_release"] = "unknown"
        slices = [r for r in checks if r["stage"] == "slice"]
        if gates["slice"] == "pass" and all(r.get("toolpath_sha256") for r in slices):
            out = Path(report["directory"])
            signature = key(dict(source=source, units=co, assembly=plan["assembly"],
                                 meshes={n:hashlib.sha256((out/(n+".stl")).read_bytes()).hexdigest() for n in plan["parts"]},
                                 toolpaths=[r["toolpath_sha256"] for r in slices],
                                 process=plan.get("process")))
            result["trial_key"] = signature
            # Set by the host, outside the editable recipe and candidate tree.
            registry = os.getenv("ARTIAGENT_PRINT_TRIALS_JSON")
            if registry:
                try:
                    trial = json.loads(Path(registry).read_bytes()).get(signature, {})
                    observations = [trial.get(k) for k in ("support_removed","first_release","full_travel")]
                    if isinstance(trial.get("specimen_id"),str) and trial["specimen_id"].strip():
                        if gates.get("support_removal") == "unknown" and type(observations[0]) is bool:
                            gates["support_removal"] = "pass" if observations[0] else "fail"
                            result["support_removed"] = observations[0]
                        if any(v is False for v in observations):
                            gates["first_release"] = "fail"
                        elif all(v is True for v in observations):
                            gates["first_release"] = "pass"
                        result["specimen_id"] = trial["specimen_id"]
                except (OSError, ValueError, AttributeError) as exc:
                    result["trial_error"] = str(exc)
    # A strictly incomplete route remains incomplete. Only the well-identified
    # need for a physical calibration can be deferred at the digital tier.
    pending = []
    if co and gates["first_release"] == "unknown":
        pending.append("first_release")
    if (co and gates["co_print_gap"] == "unknown" and gates["slice"] == "pass"
            and evidence["process_limit"] == "pending_calibration"
            and evidence["nominal_clearance"] == "pass" and not evidence["missing_configuration"]):
        pending.append("co_print_gap")
    result["specimen_pending"] = pending
    result["digital_status"] = combine([dict(status=v) for k,v in gates.items() if k not in pending])
    result["status"] = combine([dict(status=v) for v in gates.values()])
    result["unresolved"] = [s for s,v in gates.items() if v != "pass"]
    return result
