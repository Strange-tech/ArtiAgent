"""Compile an isolated Blender design into a separate set of candidate STLs and an audit report."""

import json
import os
import tempfile
import time
import traceback
from contextvars import ContextVar
from functools import partial as bind
from pathlib import Path

import trimesh

from modeling.blender import render_part
from modeling.export import save
from modeling.sandbox import IDENT
from synthesis.boolean_trace import summary as boolean_summary

from .manufacturing.route import print_units, groups as co_print_groups, clearance_rows, route_evidence
from .checks import inspect
from .motion_range import host_policies
from .geometry import topology
from .incremental import Cache, revision
from .inventory import inventory, resolve_retention
from .manufacturability import export_plates, orientations, plate_checks
from .physics import physical_evidence, full_evidence
from .preservation import preservation
from .solids import load_volume
from .stock_loss import diagnose

# Optional host telemetry scoped to one call. Build evidence stays on disk.
stage_observer = ContextVar("stage_observer", default=None)


def checks_status(checks):
    """Only affirmative or explicitly inapplicable required checks are complete."""
    states = {row["status"] for row in checks if row.get("diagnostic_only") is not True}
    if "fail" in states:
        return "failure"
    if "pass" in states and states <= {"pass", "not_applicable"}:
        return "success"
    return "incomplete"


def compile_design(work, *, full=False, archived_build=None):
    work = Path(work).resolve()
    runs = work / "runs"
    runs.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix="build-", dir=runs))
    report = {
        "status": "failure",
        "print_ready": False,
        "directory": str(out),
        "checks": [],
        "c1_booleans": {},
        "physical_simulation": physical_evidence(),
    }
    cache = Cache(work, out, full)
    report["cache"] = cache.stats
    started = time.monotonic()
    transitions = []

    def progress(name):
        # A reader can poll this file while the host holds the session lock.
        # Only report.json is validation evidence.
        elapsed = round(time.monotonic() - started, 3)
        transitions.append(dict(stage=name, elapsed_s=elapsed))
        tmp = out / ".progress.tmp"
        save(
            tmp,
            dict(
                stage=name,
                updated_unix=time.time(),
                transitions=transitions,
                renders=report.get("renders", []),
                errors=[c for c in report["checks"] if c.get("error")],
            ),
        )
        tmp.replace(out / "progress.json")
        observer = stage_observer.get()
        if observer is not None:
            observer(out.name, transitions[-1])

    stage = "input"
    try:
        report["input_revision"] = revision(work)
        source = json.loads((work / "source.json").read_text())
        from synthesis.mechanisms import resolve_mechanisms
        from .mechanism import summary as mechanism_summary, tracking
        contract_path = work / "constraints.json"
        contract = json.loads(contract_path.read_text()) if contract_path.is_file() else {}
        mechanisms = resolve_mechanisms(source, contract)
        if mechanisms:
            report["mechanisms"] = mechanism_summary(mechanisms)
        frozen_path = work / "c2_contract.json"
        if frozen_path.is_file():
            frozen = json.loads(frozen_path.read_text())
            if "unavailable" not in frozen and frozen.get("mechanisms", []) != mechanisms:
                raise ValueError("Host mechanism definitions changed after freeze")
        plan = json.loads((work / "plan.json").read_text())
        parts = plan["parts"]
        from .fixed import check_fixed, groups

        represented = groups(source, plan)
        canonical = {n: k for k, names in represented.items() for n in names}
        report["source_digest"] = source["digest"]
        save(out / "source.json", source)
        save(out / "plan.json", plan)
        (out / "design.py").write_bytes((work / "design.py").read_bytes())
        report["declared_process"] = plan.get("process")
        if plan.get("union_after_render"):
            raise ValueError("Build every final part explicitly in design.py")
        meshes = {}
        report["renders"] = []
        if not all(IDENT.fullmatch(n) for n in parts):
            raise ValueError("Invalid part name")
        if len({n.casefold() for n in parts}) != len(parts):
            raise ValueError(
                "Part names must be unique on case-insensitive filesystems"
            )
        renderer = bind(render_part, draft=False) if full else render_part
        for part in parts:
            stage = f"render/{part}"
            progress(stage)
            start = time.monotonic()
            try:
                if archived_build is None:
                    mesh, removed, reused = cache.render(part, renderer, load_volume)
                else:
                    # Host-only replay. No user code executes and no old checks are reused.
                    import shutil
                    src = Path(archived_build) / (part + ".stl")
                    if not full or src.is_symlink() or not src.is_file():
                        raise ValueError("Expected a frozen full-build solid")
                    shutil.copyfile(src, out / src.name)
                    mesh, removed = load_volume(out / src.name)
                    reused = True
                    report["replayed_stls"] = str(archived_build)
            except Exception as exc:  # noqa: BLE001 - preserve independent part diagnostics
                failure = {
                    "stage": stage,
                    "status": "fail",
                    "part": part,
                    "error": str(exc),
                }
                (out / f"{part}.error.log").write_text(traceback.format_exc(), encoding="utf-8")
                raw = out / (part + ".stl")
                rejected = out / "rejected" / raw.name
                if raw.exists():
                    rejected.parent.mkdir(exist_ok=True)
                    raw.replace(rejected)
                if rejected.exists():
                    failure["diagnostic_only"] = str(rejected.relative_to(out))
                    try:
                        broken = trimesh.load(rejected, force="mesh")
                        failure["topology"] = topology(broken, source["joints"])
                        failure["stock_diagnosis"] = diagnose(
                            work, part, plan, source, broken
                        )
                    except (
                        ValueError,
                        OSError,
                        RuntimeError,
                        IndexError,
                        TypeError,
                    ) as diagnostic:
                        failure["diagnostic_error"] = str(diagnostic)
                report["checks"].append(failure)
                continue
            finally:
                # A failed render can still identify the first destructive operation.
                trace = boolean_summary(out, part)
                if trace:
                    report["c1_booleans"][part] = trace
            meshes[part] = mesh
            report["renders"].append(
                {
                    "part": part,
                    "reused": reused,
                    "seconds": round(time.monotonic() - start, 2),
                    "triangles": len(mesh.faces),
                    "zero_area_faces_removed": removed,
                }
            )
        partial = set(meshes) != set(parts)
        report["missing_parts"] = sorted(set(parts) - set(meshes))
        stage = "local_cut_quality"
        progress(stage)
        from synthesis.local_cut import inspect_cuts
        process = plan.get("process")
        nozzle = process.get("nozzle_mm") if isinstance(process, dict) else None
        local = inspect_cuts(out, inputs=work / "inputs", line_width_mm=nozzle or .42)
        local["scale_source"] = "nozzle" if nozzle else "provisional"
        report[stage] = local
        stage = "orientation"
        progress(stage)
        units, unit_plan = print_units(meshes, plan)
        options = {}
        unit_angles = orientations(units, unit_plan, members=meshes, alternatives=options)
        snap_profile = contract.get("snap_profile") or contract.get("pawl_probe", {}).get("profile")
        report["orientation_candidates"] = options
        if not partial:
            from .refinement.print_strategy import compare_poses

            comparison = compare_poses(out, units, unit_plan, meshes, plan, options, local, snap_profile, progress)
            report["orientation_comparison"] = comparison
            if comparison["selected"] is not None:
                unit_angles = comparison["trials"][comparison["selected"] - 1]["angles"]
        unit_plan = dict(unit_plan, print_rotation_deg=unit_angles)
        co = co_print_groups(plan)
        angles = {member: angle for name, angle in unit_angles.items() for member in co.get(name, [name])}
        report["checks"].extend(clearance_rows(meshes, plan))
        report["automatic_orientations"] = sorted(
            member for name, poses in options.items() if not poses[0]["explicit"]
            for member in co.get(name, [name])
        )
        plan = dict(plan, print_rotation_deg=angles)
        stage = "validation"
        progress(stage)
        report["checks"].extend(
            inspect(
                meshes, plan, source, partial=partial, cache=cache, progress=progress,
                range_rules=host_policies(work, source), full=full, mechanisms=mechanisms,
            )
        )
        from .preflight import screen

        progress("source_and_fixed")
        report["checks"].append(screen(work))
        report["checks"].extend(check_fixed(work, source, plan, meshes))
        region = None
        if not partial:
            progress("preservation")
            region_path = work / "edit_region.json"
            region = (
                json.loads(region_path.read_text()) if region_path.exists() else None
            )
            if region is not None:
                save(out / "edit_region.json", region)
            report["checks"].extend(preservation(work, meshes, plan, source, region))
        original_path = work / "original_region.json"
        if original_path.exists():
            original = json.loads(original_path.read_text())
            save(out / "original_region.json", original)
            progress("original_preservation")
            baseline = []
            if not partial:
                if region is None or region.get("link_boxes_mm"):
                    baseline = preservation(work, meshes, plan, source, original)
                else:
                    baseline = [
                        r
                        for r in report["checks"]
                        if r["stage"] in ("preservation", "export_fidelity")
                    ]
            report["original_region_preservation"] = baseline
            report["region_policy"] = json.loads(
                (work / "region_policy.json").read_text()
            )
            previous = report["region_policy"].get("pre_growth")
            if previous is not None:
                report["pre_growth_preservation"] = (
                    []
                    if partial
                    else baseline
                    if previous == original
                    else preservation(work, meshes, plan, source, previous)
                )
        stage = "print_export"
        progress(stage)
        plates, exported = export_plates(out, units, unit_plan)
        report["checks"].extend(exported)
        report["print_directory"] = str(plates)
        stage = "plate_layout"
        progress(stage)
        plate_checks(plates, units, unit_plan, report["checks"], partial, progress,
                     **({"snap_profile": snap_profile} if snap_profile is not None else {}))
        from .manufacturing.support import support_checks
        stage = "support_feasibility"
        progress(stage)
        report["checks"].extend(support_checks(meshes, plan, report["checks"]))
        stage = "slicing_fidelity"
        progress(stage)
        from .manufacturing.fidelity import scan_build
        report.update(scan_build(out, checks=report["checks"], inputs=work / "inputs",
                                 provisional=report["local_cut_quality"]))
        fidelity = report[stage]
        report["checks"].append({k: v for k, v in fidelity.items() if k != "plates"})
        from .manufacturing.fidelity import thread_checks
        report["checks"].extend(thread_checks(plan, fidelity))
        # A single declared gap cannot stand in for every joint on a multi-link design.
        covered = {
            frozenset(parts[n] for n in item["parts"])
            for item in plan.get("interfaces", [])
        }
        indirect = {name for g in mechanisms for name in g.get("virtual_outputs", [])}
        for joint in source["joints"]:
            if (
                joint["type"] != "fixed"
                and joint["name"] not in indirect
                and frozenset((canonical[joint["parent"]], canonical[joint["child"]]))
                not in covered
            ):
                report["checks"].append(
                    dict(
                        stage="interface",
                        status="unknown",
                        joint=joint["name"],
                        reason="No declared clearance interface between this joint's parent and child parts",
                    )
                )
        if contract_path.exists():
            from .analysis import required

            save(out / "constraints.json", contract)
            if partial:
                report["checks"].append(
                    dict(
                        stage="required_tests",
                        status="unknown",
                        reason="Incomplete assembly",
                    )
                )
            else:
                tests = required(meshes, plan, source, contract, progress=progress,
                                 completed={g["coupled_test"] for g in mechanisms})
                report["checks"].extend(tests)
                screens = [
                    dict(
                        joint=t["joint"],
                        part=r["part"],
                        outcome=r.get("screen_outcome", "unavailable"),
                        engine=r["cycles"].get("engine"),
                        reason=r["cycles"].get("reason"),
                    )
                    for t in tests
                    if t["stage"] == "physical"
                    for r in t.get("retention", [])
                    if "cycles" in r
                ]
                if screens:
                    report["physical_simulation"] = dict(
                        status="unknown",
                        screens=screens,
                        reason="Passive contact screens are conditional. See physical checks for operating inputs and traces.",
                    )
        if not partial:
            stage = "connector_inventory"
            progress(stage)
            report["connector_inventory"] = []
            for joint in source["joints"]:
                if joint["type"] == "fixed":
                    continue
                try:
                    item = inventory(meshes, plan, source, joint["name"])
                    report["connector_inventory"].append(item)
                    row = resolve_retention(item, report["checks"])
                except (ValueError, KeyError, RuntimeError, TypeError) as exc:
                    row = dict(
                        stage="retention", joint=joint["name"], status="unknown",
                        reason=f"Cannot resolve independent hardware inventory: {exc}",
                    )
                report["checks"].append(row)
        if plan.get("joint_protocols"):
            from .joint_protocols import evaluate as evaluate_protocols
            stage = "joint_protocols"
            progress(stage)
            try:
                protocols = evaluate_protocols(meshes, plan, source, contract)
            except (KeyError, ValueError, TypeError, RuntimeError, IndexError, ArithmeticError) as exc:
                protocols = dict(status="unknown", reason=str(exc), digital_blockers=["joint_protocols"],
                                 specimen_pending=[], joints={})
            report[stage] = protocols
            report["checks"].append(dict(stage=stage, status="fail" if protocols["status"] == "fail" else "unknown",
                                         reason=protocols.get("reason", "Review local geometry and specimen evidence"),
                                         digital_blockers=protocols["digital_blockers"]))
        if "snap_profile" in contract or "pawl_probe" in contract:
            from .physics.material_profile import with_snap_material
            plan = with_snap_material(plan, contract)
        if "snap_profile" in contract:
            from .physics.snap_contact import attach
            stage = "snap_contact"
            progress(stage)
            attach(report, meshes, plan, contract, full, out)
        if contract.get("joint_use") or plan.get("joint_operations"):
            from .external import _measure
            from .physics.operation import evaluate_operations

            stage = "operation"
            progress(stage)
            report["operation"] = _measure(
                lambda: evaluate_operations(
                    meshes, plan, source, contract,
                    out=out if full and os.getenv("ARTIAGENT_FREE_DYNAMICS", "1") != "0" else None,
                    cycles=int(os.getenv("ARTIAGENT_DYNAMICS_CYCLES", "3")),
                ),
                report.get("missing_parts", []),
            )
            # Untested clamp forces cannot certify the user-specified holding task.
            for name, use in contract.get("joint_use", {}).items():
                if use["intent"] == "hold_angle":
                    item = next((j for j in report["operation"].get("joints", [])
                                 if j["joint"] == name), {})
                    report["checks"].append(dict(
                        stage="angle_holding", joint=name,
                        status={"blocked":"fail", "supported":"pass"}.get(item.get("status"), "unknown"),
                        reason=item.get("reason", report["operation"].get("reason", "Missing evidence")),
                    ))
        if full and os.getenv("ARTIAGENT_LOADED_HOLD") == "1" and "operation" in report:
            from .physics.loaded import screen as loaded_screen
            from .external import _measure

            stage = "loaded_hold"
            progress(stage)
            report["loaded_hold"] = _measure(
                lambda: loaded_screen(meshes, plan, source, report["operation"],
                                      out / "loaded_hold",
                                      fine=os.getenv("ARTIAGENT_FREE_DYNAMICS") == "fine"),
                report.get("missing_parts", []))
        if full and not partial:
            stage = "free_dynamics"
            progress(stage)
            report["physical_simulation"] = full_evidence(
                meshes, plan, source, out, report["physical_simulation"], mechanisms=mechanisms
            )
            if os.getenv("ARTIAGENT_FREE_DYNAMICS") == "adaptive":
                report["checks"].append(dict(stage="adaptive_motion", status="unknown",
                    reason="Local reversals do not certify an uninterrupted traversal or repeated cycles.",
                    measurement=report["physical_simulation"].get("status")))
            if mechanisms:
                report["checks"].extend(tracking(mechanisms, report["physical_simulation"]))
        passive_fixed = (not partial and len(meshes) > 1 and source["joints"]
                         and all(j["type"] == "fixed" for j in source["joints"])
                         and os.getenv("ARTIAGENT_FREE_DYNAMICS", "1") != "0")
        if full and (os.getenv("ARTIAGENT_ROBUSTNESS") == "1" or passive_fixed):
            from .external import robustness_probes

            stage = "robustness"
            progress(stage)
            report.update(robustness_probes(
                lambda: meshes, plan, source, out,
                fine=os.getenv("ARTIAGENT_FREE_DYNAMICS") == "fine",
                missing=report.get("missing_parts", []), compact=True,
            ))
        if any(j["type"] == "fixed" for j in source["joints"]) and not partial:
            from .fixed import verify_attachments
            stage = "fixed_attachment"
            progress(stage)
            verify_attachments(report, meshes, plan, source)
        report["fabrication_route"] = route_evidence(report, plan, source)
        route = report["fabrication_route"]
        if "support_removed" in route:
            for row in report["checks"]:
                if row["stage"] == "support_removal" and row["status"] == "unknown":
                    row.update(status=route["gates"]["support_removal"], specimen_id=route["specimen_id"],
                               reason="Recorded support removal on the matching specimen", next_action=None)
        process = report["fabrication_route"].get("clearance_evidence", {})
        if process.get("process_limit") == "coupon_screen":
            for row in report["checks"]:
                if row["stage"] == "co_print_gap":
                    row["required_mm"] = process["required_mm"]
                    row["calibration_sha256"] = process["calibration_sha256"]
                    if row["status"] != "fail":
                        row["status"] = ("pass" if row["surface_gap_mm"] >= row["required_mm"] else "fail")
        report["checks"].append(report["fabrication_route"])
        report["status"] = checks_status(report["checks"])
    except Exception as exc:  # noqa: BLE001 - emit a failure report at the compiler boundary
        report["checks"].append({"stage": stage, "status": "fail", "error": str(exc)})
        (out / "error.log").write_text(traceback.format_exc(), encoding="utf-8")
    if "fabrication_route" not in report:
        report["fabrication_route"] = dict(stage="fabrication_route", status="unknown",
                                           reason="Build stopped before the complete manufacturing route was verified")
        report["checks"].append(report["fabrication_route"])
    try:
        cache.save()
    except (OSError, ValueError, TypeError) as exc:
        report["cache"]["write_error"] = str(exc)
    from .external import categories

    report["categories"] = categories(report)
    save(out / "report.json", report)
    save(work / "report.json", report)
    progress("finished/" + report["status"])
    return report


def signals(report):
    return (
        "<fabrication_signals>\n"
        + json.dumps(report, ensure_ascii=False)
        + "\n</fabrication_signals>"
    )
