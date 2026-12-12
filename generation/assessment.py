"""Task-level judgment by the client, bound to a verified artifact."""
import math


def measurements(report):
    results = []
    for row in report["checks"]:
        if row["stage"] != "motion_range":
            continue
        convert = math.degrees if row["unit"] == "rad" else float
        ends = {}
        for side, sign in (("lower", -1), ("upper", 1)):
            end = row.get(side) or {}
            escape = (row.get("escape") or {}).get(side) or {}
            hit = (row.get("tree_overtravel") or {}).get(side) or {}
            observed = [x["travel"] for x in (escape, hit) if x.get("travel") is not None and x.get("status") == "fail"]
            ends[side] = {}
            if observed:
                ends[side]["coupled_reachable"] = convert(max(observed, key=lambda v: sign*v))
            for field, label in (("clear_extra", "axial_reachable"), ("blocked_extra", "axial_blocked_by")):
                if end.get(field) is not None:
                    ends[side][label] = convert(end["limit"] + sign*end[field])
        results.append(dict(joint=row["joint"], unit="deg" if row["unit"] == "rad" else "mm",
                            required=[convert(x) for x in row["required"]], coverage=row.get("coverage"),
                            tolerance=[convert(x) for x in row["tolerance"]], ends=ends,
                            range_policy=row["mode"], strict_status=row["status"]))
    return results


def function_targets(report, source, contract):
    """Minimum evidence for the two digital goals. The client judges suitability."""
    route = report.get("fabrication_route", {})
    gates = route.get("gates", {})
    # Keep the strict route intact. Local wall samples remain visible for
    # manufacturing review. A failed physical trial is contrary evidence.
    required = {"geometry", "assembly", "plate_layout", "print_export", "slice", "build_volume"}
    required.update(gates.keys() - {"wall_samples", "first_release"})
    geometry = {k for k in required if gates.get(k) != "pass"}
    if report.get("missing_parts"):
        geometry.add("inventory")
    checks = report["checks"]
    for row in checks:
        if (row["stage"] in {"motion", "interface", "preservation", "fixed_joint",
                             "export_fidelity", "source_preflight"}
                and row["status"] not in {"pass", "not_applicable"}
                and not row.get("diagnostic_only")):
            geometry.add(row["stage"])
    coverage = {r["joint"]: r.get("coverage") for r in checks if r["stage"] == "motion_range"}
    sim = report.get("physical_simulation", {})
    operations = {r["joint"]: r for r in report.get("operation", {}).get("joints", [])}
    physics = set()
    for joint in source["joints"]:
        if joint["type"] == "fixed":
            continue
        name = joint["name"]
        if coverage.get(name) != "pass":
            geometry.add(name + "/travel")
        if sim.get("status") != "simulated" or sim.get("summary", {}).get(name) != "traversed":
            physics.add(name + "/drive")
        if contract.get("joint_use", {}).get(name, {}).get("intent") == "hold_angle":
            op = operations.get(name, {})
            cases = op.get("preload", {}).get("scenarios", [])
            if op.get("status") != "conditional" or not any(
                c["sequence"][0]["state"] == "covers_sampled_demand" for c in cases
            ):
                physics.add(name + "/holding")
    for row in checks:
        if (row["stage"] in {"retention", "thread_pull", "axial_escape", "thread_fit",
                             "angle_holding", "physical"} and row["status"] == "fail"
                and not row.get("diagnostic_only")):
            physics.add(row["stage"])
    release = gates.get("first_release", "not_applicable")
    if release == "fail":
        physics.add("first_release")
    return dict(geometry_blockers=sorted(geometry), physics_blockers=sorted(physics),
                wall_screen=gates.get("wall_samples", "unknown"),
                physical_validation=dict(first_release=release, required_for_stop=False),
                eligible_for_pass=not geometry and not physics)


def assessment(verification, report_sha256, decision, rationale, uncertainties):
    if not verification["current_verification"]:
        raise ValueError("Run verify on the selected candidate first")
    if report_sha256 != verification["report_sha256"]:
        raise ValueError("Assessment references a different verified report")
    if decision not in ("pass", "fail", "inconclusive"):
        raise ValueError("Expected pass, fail or inconclusive")
    if not isinstance(rationale,str) or not rationale.strip() or not isinstance(uncertainties,list) or not all(isinstance(x,str) and x.strip() for x in uncertainties):
        raise ValueError("Provide a rationale and a list of uncertainties")
    return dict(decision=decision, rationale=rationale, uncertainties=uncertainties,
                report_sha256=report_sha256, scope="Geometric validity and conditional physical feasibility only")
