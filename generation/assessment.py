"""Task-level judgment by the client, bound to a verified artifact."""

import math


def measurements(report):
    results = []
    for row in report["checks"]:
        if row["stage"] != "motion_range":
            continue
        motion = {k: row[k] for k in ("containment", "conditional_on_seating",
                  "axial_limit_status", "coupled_containment", "mechanism", "driver",
                  "role", "scope") if k in row}
        if row.get("mode") == "multi_dof":
            results.append(
                dict(
                    joint=row["joint"],
                    unit="mixed",
                    required=row["required"],
                    coordinate_units=row["coordinate_units"],
                    coverage=row.get("coverage"), **motion,
                    range_policy=row["mode"],
                    strict_status=row["status"],
                    ends={},
                )
            )
            continue
        convert = math.degrees if row["unit"] == "rad" else float
        ends = {}
        for side, sign in (("lower", -1), ("upper", 1)):
            end = row.get(side) or {}
            escape = (row.get("escape") or {}).get(side) or {}
            hit = (row.get("tree_overtravel") or {}).get(side) or {}
            observed = [
                x["travel"]
                for x in (escape, hit)
                if x.get("travel") is not None and x.get("status") == "fail"
            ]
            ends[side] = {}
            if observed:
                ends[side]["coupled_reachable"] = convert(max(observed, key=lambda v: sign * v))
            for field, label in (
                ("clear_extra", "axial_reachable"),
                ("blocked_extra", "axial_blocked_by"),
            ):
                if end.get(field) is not None:
                    ends[side][label] = convert(end["limit"] + sign * end[field])
        results.append(
            dict(
                joint=row["joint"],
                unit="deg" if row["unit"] == "rad" else "mm",
                required=[convert(x) for x in row["required"]],
                coverage=row.get("coverage"), **motion,
                tolerance=[convert(x) for x in row["tolerance"]],
                ends=ends,
                range_policy=row["mode"],
                strict_status=row["status"],
            )
        )
    return results


def function_targets(report, source, contract):
    """Minimum evidence for the two digital goals. The client judges suitability."""
    from verification.manufacturing.route import PRINT_SCREENS, report_view
    from verification.evidence import classify, staged_drive
    from synthesis.mechanisms import resolve_mechanisms
    from verification.mechanism import members, tracking

    report = report_view(report)
    route = report.get("fabrication_route", {})
    gates = route.get("gates", {})
    # Missing specimen measurements are separate from the digital goals.
    required = {"geometry", "assembly", "plate_layout", "print_export", "slice", "build_volume"}
    required.update(gates.keys() - {"first_release"})
    evidence = route.get("clearance_evidence", {})
    if (
        gates.get("co_print_gap") == "unknown"
        and "co_print_gap" in route.get("specimen_pending", [])
        and evidence.get("nominal_clearance") == "pass"
        and evidence.get("process_limit") == "pending_calibration"
        and not evidence.get("missing_configuration")
    ):
        required.discard("co_print_gap")
    geometry = {k for k in required if gates.get(k) != "pass"}
    if report.get("missing_parts"):
        geometry.add("inventory")
    checks = report["checks"]
    for row in checks:
        if (
            row["stage"]
            in {
                "motion",
                "interface",
                "preservation",
                "fixed_joint",
                "export_fidelity",
                "source_preflight",
            }
            and row["status"] not in {"pass", "not_applicable"}
            and not row.get("diagnostic_only")
        ):
            geometry.add(row["stage"])
    coverage = {r["joint"]: r.get("coverage") for r in checks if r["stage"] == "motion_range"}
    sim = report.get("physical_simulation", {})
    operations = {r["joint"]: r for r in report.get("operation", {}).get("joints", [])}
    physics = set()
    passive, gaps, conflicts = set(), set(), set()
    for group in resolve_mechanisms(source, contract):
        key, driver = group["name"], group["driver"]
        passive.update(group["followers"])
        # A passing historical per-coordinate sweep does not cover a linked task.
        by_group = [c for c in checks if c.get("mechanism") == key and not c.get("diagnostic_only")]
        sweep = [c for c in by_group if c["stage"] == "coupled" and c.get("driver") == driver
                 and c.get("coupled_test") == group["coupled_test"]]
        if not sweep or any(c["status"] != "pass" for c in sweep):
            geometry.add(key + "/coupled")
            (conflicts if any(c["status"] == "fail" for c in sweep) else gaps).add(key + "/coupled")
        for name in members(group):
            if not any(c["stage"] == "motion_range" and c.get("joint") == name
                       and c.get("driver") == driver and c.get("coverage") == "pass" for c in by_group):
                geometry.add(name + "/travel")
        for name in group["virtual_outputs"]:
            if not any(c["stage"] == "output_linkage" and c.get("joint") == name
                       and c["status"] == "pass" for c in by_group):
                geometry.add(name + "/output_linkage")
                gaps.add(name + "/output_linkage")
        trace, = tracking([group], sim)
        if trace["status"] != "pass":
            physics.add(key + "/tracking")
            (conflicts if trace.get("status") == "fail" else gaps).add(key + "/tracking")
    for joint in source["joints"]:
        if joint["type"] == "fixed":
            continue
        name = joint["name"]
        if coverage.get(name) != "pass":
            geometry.add(name + "/travel")
        op = operations.get(name, {})
        # Keep the unconstrained release control in the report. Substitute a
        # measured staged drive only for a host-required discrete holding task.
        needs_hold = contract.get("joint_use", {}).get(name, {}).get("intent") == "hold_angle"
        staged = needs_hold and staged_drive(op, sim.get("cycles"))
        if name not in passive and not staged and (
            sim.get("status") != "simulated" or sim.get("summary", {}).get(name) != "traversed"
        ):
            physics.add(name + "/drive")
        if needs_hold:
            if staged and op.get("holding_status") == "supported" and op.get("status") == "supported":
                continue
            if (
                op.get("status") == "supported"
                and op.get("holding_measurement", {}).get("status") == "supported"
            ):
                continue
            cases = op.get("preload", {}).get("scenarios", [])
            if op.get("status") != "conditional" or not any(
                c["sequence"][0]["state"] == "covers_sampled_demand" for c in cases
            ):
                physics.add(name + "/holding")
    for row in checks:
        if (
            row["stage"]
            in {
                "retention",
                "thread_pull",
                "axial_escape",
                "thread_fit",
                "angle_holding",
                "physical",
            }
            and row["status"] == "fail"
            and not row.get("diagnostic_only")
        ):
            physics.add(row["stage"])
    release = gates.get("first_release", "not_applicable")
    if release == "fail":
        physics.add("first_release")
    protocols = report.get("joint_protocols", {})
    physics.update(protocols.get("digital_blockers", []))
    pending = (
        set(route.get("specimen_pending", []))
        | set(protocols.get("specimen_pending", []))
        | set(evidence.get("pending_specimen", []))
    )
    if release == "unknown":
        pending.add("first_release")
    for r in checks:
        if r["stage"] == "thread_fit" and r["status"] == "unknown":
            pending.add("thread_fit")
    if any(r["stage"] == "thread_fit" for r in checks):
        pending.add("printed_thread_fit")
    if any(
        u["intent"] == "hold_angle" and operations.get(name, {}).get("status") != "supported"
        for name, u in contract.get("joint_use", {}).items()
    ):
        pending.add("loaded_hold")
    missing = evidence.get("missing_configuration", [])
    data_gaps = gaps | {s for s in geometry if gates.get(s) == "unknown"}
    if sim.get("status") != "simulated":
        data_gaps.update(p for p in physics if p.endswith("/drive"))
    if missing:
        data_gaps.update(missing)
    if protocols.get("status") == "unknown":
        data_gaps.add("joint_protocols")
        physics.add("joint_protocols")
    contradictions = sorted(
        {
            r["stage"]
            for r in checks
            if r.get("status") == "fail" and r["stage"] in (geometry | physics)
        }
        | {g for g, s in gates.items() if s == "fail"}
        | conflicts
    )
    return dict(
        diagnostics=classify(report, geometry, physics),
        geometry_blockers=sorted(geometry),
        physics_blockers=sorted(physics),
        missing_digital_evidence=sorted(data_gaps),
        observed_conflicts=contradictions,
        missing_configuration=missing,
        process_action=("review_print_strategy" if geometry.intersection(PRINT_SCREENS)
                        and not missing else evidence.get("next_action")),
        physical_validation=dict(
            first_release=release,
            required_for_stop=False,
            pending=sorted(pending),
            print_ready=False,
        ),
        eligible_for_pass=not geometry and not physics,
    )


def assessment(verification, report_sha256, decision, rationale, uncertainties):
    if not verification["current_verification"]:
        raise ValueError("Run verify on the selected candidate first")
    if report_sha256 != verification["report_sha256"]:
        raise ValueError("Assessment references a different verified report")
    if decision not in ("pass", "fail", "inconclusive"):
        raise ValueError("Expected pass, fail or inconclusive")
    if (
        not isinstance(rationale, str)
        or not rationale.strip()
        or not isinstance(uncertainties, list)
        or not all(isinstance(x, str) and x.strip() for x in uncertainties)
    ):
        raise ValueError("Provide a rationale and a list of uncertainties")
    return dict(
        decision=decision,
        rationale=rationale,
        uncertainties=uncertainties,
        report_sha256=report_sha256,
        scope="Geometric validity and conditional physical feasibility only",
    )
