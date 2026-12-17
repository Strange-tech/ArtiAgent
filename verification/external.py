"""Independent C2 measurements on immutable assembly-coordinate STL builds."""

import hashlib
import json
import math
from functools import cache
from pathlib import Path

from modeling.export import save
from modeling.sandbox import IDENT

from .manufacturing.printing import slice_plates
from .manufacturing.route import report_view
from .repack import repack
from .solids import load_volume

DEFAULT_OFFSETS_MM = (0.05, 0.10, 0.15)


def _measure(fn, missing=()):
    """An unavailable instrument must not suppress the other independent probes."""
    if missing:
        return dict(status="unknown", reason="Incomplete validated solids: " + ", ".join(missing))
    try:
        return fn()
    except (ValueError, OSError, RuntimeError, KeyError, ImportError, IndexError,
            ArithmeticError, TypeError) as exc:
        return dict(status="unknown", reason=str(exc))


def robustness_probes(meshes, plan, source, out, *, inversion=True, holding=True,
                      tolerance=True, offsets_mm=DEFAULT_OFFSETS_MM, fine=False,
                      missing=(), compact=False):
    """Use the unmodified assembly for both probes. Keep traces out of the client."""
    evidence = {}
    if inversion or holding:
        def simulate():
            from .physics.environment import screen_environment

            return screen_environment(meshes(), plan, source, out / "environment",
                                      fine=fine, inversion=inversion, holding=holding)

        env = _measure(simulate, missing)
        env["requested"] = dict(inversion=inversion, holding=holding)
        if compact:
            for key in ("gravity", "holding"):
                if key in env:
                    env[key] = [{k: v for k, v in row.items() if k != "trace"}
                                for row in env[key]]
            if (out / "environment/trials.json").is_file():
                env["evidence"] = "environment/trials.json"
        evidence["environment"] = env
    if tolerance:
        def perturb():
            from .tolerance import evaluate_tolerance

            return evaluate_tolerance(meshes(), plan, source, offsets_mm=offsets_mm)

        evidence["tolerance"] = _measure(perturb, missing)
    return evidence


def _select(row, fields):
    return {k: row[k] for k in fields.split() if k in row}


def drive_readout(result):
    """Keep per-output travel and settling visible without embedding every frame."""
    info = _select(result, "status reason summary cycles bidirectional drive_targets")
    if result.get("protocol") == "adaptive":
        info.update(_select(result, "protocol full_stroke cycles_completed scope"))
        info.update(_select(result["selection"], "drivers unresolved"))
        info["observations"] = []
        for row in result["observations"]:
            trial = _select(row, "id joint status reason crossed target_count response_issues "
                                 "termination evidence peak_load load_unit")
            trial["events"] = [e["kind"] for e in row["events"]]
            trial["joints"] = {n: _select(r, "unit initial drive_start settling_change driven_range "
                                            "observed end_minus_start peak_response_error")
                               for n, r in row.get("joints", {}).items()
                               if n == row["joint"] or r.get("output")}
            info["observations"].append(trial)
        return info
    # The top-level dt_s describes the input, not necessarily the accepted grid.
    steps = [
        dict(_select(t, "joint direction phase drive_started termination numerical_guard_mm "
                        "settling_peak_penetration_mm peak_penetration_mm"),
             dt_s=t["integration"].get("dt_s"),
             attempted_dt_s=[a["dt_s"] for a in t["integration"].get("attempts", []) if "dt_s" in a])
        for t in result.get("trials", []) if t.get("integration")
    ]
    if steps:
        info["integration"] = steps
    if "mechanism_tracking" in result:
        info.update(_select(result, "engine fixture dt_s free_dofs scope evidence"))
        info["mechanism_tracking"] = {}
        for name, tracked in result["mechanism_tracking"].items():
            item = _select(tracked, "driver status reason witness_count")
            item["trials"] = []
            for trial in tracked.get("trials", []):
                row = _select(trial, "direction phase status cycles_completed crossed target_count")
                row["joints"] = {
                    j: _select(m, "unit settling_change driven_range end_minus_start lower_extra "
                                 "expected_end_minus_start end_response_error peak_response_error "
                                 "upper_extra lower_shortfall upper_shortfall peak_tracking_error")
                    for j, m in trial.get("joints", {}).items()
                    if j == tracked.get("driver") or m.get("output")
                }
                item["trials"].append(row)
            info["mechanism_tracking"][name] = item
    return info


def _hold_readout(row):
    item = _select(row, "joint case effort unit units load_unit initial_at duration_s elapsed_s "
                        "peak_abs_drift end_drift delta_vs_gravity outcome reason")
    if row.get("unit") == "mixed" and row.get("outcome") == "completed":
        target, seen = row.get("target", []), row.get("observed", [])
        if target and len(target) == len(seen):
            item["replayed_excess"] = [
                dict(lower=max(0., lo - low), upper=max(0., high - hi))
                for (lo, hi), (low, high) in zip(target, seen)
            ]
            item["extent_scope"] = "Sampled coordinate excursions. Lower bounds only, no verdict."
    return item


def categories(report, measured=None):
    """Index C2 evidence by question. Never promote a finite probe to a verdict."""
    from .manufacturing.route import PRINT_SCREENS
    report = report_view(report)
    offline = measured is not None
    data = measured if offline else report
    fresh = offline and "mechanism_checks" in data
    rows = data["mechanism_checks"] if fresh else report.get("checks", [])
    stage_counts = {}
    for row in rows:
        states = stage_counts.setdefault(row["stage"], {})
        status = row.get("status", "unknown")
        states[status] = states.get(status, 0) + 1

    def group(*stages):
        return dict(check_source="fresh_meshes" if fresh else "saved_build" if offline else "current_build",
                    checks={s: stage_counts[s] for s in stages if s in stage_counts})

    groups = {
        "geometry_validity": group("geometry", "interface", "preservation", "fixed_joint"),
        "motion_range_fidelity": group("motion", "coverage", "motion_range", "coupled",
                                       "output_linkage", "mechanism_tracking"),
        "constraint_integrity": group("play", "search", "bound", "independent_c2",
                                      "retention", "thread_pull", "physical", "retention_path", "angle_holding"),
        "assemblability": group("assembly", "co_print_gap", "thread_fit", "fabrication_route", "snap_contact"),
        "manufacturability": group("printability", "print_export",
                                    "build_volume", "plate_layout", "slice", "slicing_fidelity", *PRINT_SCREENS),
    }
    groups["geometry_validity"]["missing"] = data.get("missing", report.get("missing_parts", []))
    if not fresh:
        groups["assemblability"]["route"] = _select(report.get("fabrication_route", {}),
                                                   "mode status unresolved")
    motion = groups["motion_range_fidelity"]
    motion["by_joint"] = [
        _select(row, "joint mechanism role driver coverage containment axial_limit_status "
                     "coupled_containment conditional_on_seating")
        for row in rows if row.get("stage") == "motion_range"
    ]
    dynamics = data.get("dynamics" if offline else "physical_simulation", {})
    if dynamics and dynamics.get("protocol") == "adaptive":
        motion["local_probes"] = drive_readout(dynamics)
    elif dynamics:
        motion["driven"] = drive_readout(dynamics)
    if "adaptive" in data:
        motion["local_probes"] = drive_readout(data["adaptive"])
    integrity = groups["constraint_integrity"]
    if "fixed_attachment" in data:
        integrity["fixed_attachment"] = data["fixed_attachment"]
    if "operation" in data:
        from .physics.operation import summary
        integrity["operation"] = summary(data["operation"])
    if "loaded_hold" in data:
        integrity["loaded_hold"] = data["loaded_hold"]
    integrity["off_path"] = [
        _select(j, "joint lower_mm upper_mm upper_status")
        for j in ((data if fresh else report).get("independent_c2") or {}).get("joints", [])
    ]
    if "environment" in data:
        env = data["environment"]
        obs = _select(env, "status requested reason engine evidence scope dt_s fixture free_dofs")
        if env["requested"]["inversion"]:
            obs["gravity"] = []
            for trial in env.get("gravity", []):
                v = _select(trial, "orientation outcome reason detached duration_s elapsed_s")
                v["hardware"] = {
                    name: _select(hw, "reference detached first_clear_s outside_owner separation_mm "
                                       "reverse_insert_range_mm sampled_axial_range_mm end_axial_mm")
                    for name, hw in trial.get("hardware", {}).items()
                }
                if "fixed_drift" in trial:
                    v["fixed_drift"] = trial["fixed_drift"]
                obs["gravity"].append(v)
        if env["requested"]["holding"]:
            obs["holding"] = [
                _hold_readout(row)
                for row in env.get("holding", [])
            ]
        integrity["environment"] = obs
    manufacture = groups["manufacturability"]
    if offline and "slice" in data:
        manufacture["fresh_slice"] = _select(data["slice"], "status reason")
    if "tolerance" in data:
        tol = data["tolerance"]
        summary = _select(tol, "status reason min_gap_mm critical_offset_mm witness scope missing")
        summary["scenarios"] = [
            _select(row, "offset_mm bias margin_mm outcome") for row in tol.get("scenarios", [])
        ]
        manufacture["tolerance"] = summary
    return groups


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def rejected_evidence(build, plan, source, report, evidence):
    """Diagnose old builds without re-authoring, repairing or admitting a rejected part."""
    import trimesh

    from .incremental import revision
    from .stock_loss import diagnose

    workspace = build.parent.parent
    result = {}
    for part in evidence["missing"]:
        name = f"rejected/{part}.stl"
        path = build / name
        if not path.is_file() or not path.resolve().is_relative_to(build):
            continue
        try:
            evidence["input_sha256"][name] = digest(path)
            mesh = trimesh.load(path, force="mesh")
            frozen = (
                build.parent.name == "runs"
                and report.get("input_revision")
                and revision(workspace) == report["input_revision"]
            )
            row = diagnose(workspace if frozen else None, part, plan, source, mesh)
            if frozen:
                row["input_revision"] = report["input_revision"]
            result[part] = row
        except (OSError, ValueError, RuntimeError, IndexError, TypeError) as exc:
            result[part] = dict(reason=str(exc), retained_fraction=None)
    return result


def slice_a1(build, out, *, snap_profile=None):
    """Measure sliceability even when support needs review. Never waive that review."""
    result = repack(build, bed=(256, 256, 256), output=out)
    layout = result["checks"][-1]
    plates = Path(result["print_directory"])
    evidence = dict(layout=layout, directory=str(plates), status="unknown")
    if layout["missing"] or layout["unplaced_size_mm"] or not layout["plates"]:
        return dict(evidence, reason="Incomplete plate inventory")
    rows = slice_plates(plates, [p["file"] for p in layout["plates"]], preset="a1-pla", **({"snap_profile":snap_profile} if snap_profile else {}))
    states = {row["status"] for row in rows}
    ok = len(rows) == len(layout["plates"]) and states == {"pass"}
    return dict(
        evidence,
        results=rows,
        status="pass" if ok else "fail" if "fail" in states else "unknown",
    )


def _mechanism_protocol(source, host, protocol):
    """Only the host can supply branch samples. A sidecar may select an existing test."""
    from synthesis.mechanisms import resolve_mechanisms

    groups = resolve_mechanisms(source, host)
    if protocol is None:
        return groups, None
    raw = Path(protocol).read_bytes()
    patch = json.loads(raw)
    if not isinstance(patch, dict) or set(patch) != {"mechanisms"} or not patch["mechanisms"]:
        raise ValueError("--mechanisms requires a JSON object with only a nonempty mechanisms list")
    selected = resolve_mechanisms(source, {**host, **patch})
    if groups and groups != selected:
        raise ValueError("Mechanism file conflicts with the saved host contract")
    return selected, hashlib.sha256(raw).hexdigest()


def _mechanism_geometry(meshes, plan, source, build, groups):
    from .checks import inspect
    from .motion_range import host_policies
    from .manufacturing.route import combine

    checks = inspect(meshes(), plan, source, range_rules=host_policies(build, source),
                     full=True, mechanisms=groups)
    # A successful operating sweep says nothing about containment beyond its ends.
    motion = [r for r in checks if r["stage"] in
              {"geometry", "interface", "coupled", "motion", "output_linkage"}]
    return dict(status=combine(motion), checks=checks,
                scope="Rest geometry, declared interfaces and prescribed sweeps. Containment assessed separately.")


def evaluate(
    build, output, *, slicing=False, dynamics=False, fine=False, drive_past_s=0.0,
    cycles=1, bidirectional=False, inversion=False, holding=False, tolerance=False,
    robustness=False, offsets_mm=None, operation=False, loaded_hold=False, joint_protocols=False,
    mechanism_file=None, adaptive=False, adaptive_plan=False,
):
    build = Path(build).resolve()
    out = Path(output).resolve()
    if robustness:
        inversion = holding = tolerance = True
    if loaded_hold:
        operation = True
    if adaptive and adaptive_plan:
        raise ValueError("Choose local simulation or planning only")
    local = adaptive or adaptive_plan
    if not (slicing or dynamics or local or inversion or holding or tolerance or operation or joint_protocols
            or mechanism_file is not None):
        raise ValueError("Select --adaptive, --adaptive-plan, --mechanisms, --slice-a1, --dynamics, --inversion, --holding, --tolerance, --operation, --joint-protocols or --robustness")
    if offsets_mm is not None:
        if not tolerance:
            raise ValueError("--offsets-mm requires --tolerance or --robustness")
        if not offsets_mm or any(isinstance(v, bool) or not math.isfinite(v) or v <= 0
                                 for v in offsets_mm):
            raise ValueError("Expected finite positive per-surface offsets in mm")
    else:
        offsets_mm = DEFAULT_OFFSETS_MM
    if type(cycles) is not int or cycles < 1 or type(bidirectional) is not bool:
        raise ValueError("Expected a positive integer cycle count and a boolean direction flag")
    if fine and not (dynamics or adaptive or inversion or holding or loaded_hold):
        raise ValueError("--fine requires --adaptive, --dynamics, --inversion, --holding, --loaded-hold or --robustness")
    if (drive_past_s or cycles != 1 or bidirectional) and not dynamics:
        raise ValueError("Dynamics settings require --dynamics")
    if out == build or build in out.parents:
        raise ValueError("Keep results outside the input build")
    plan, source, report = [
        json.loads((build / (f + ".json")).read_text())
        for f in ("plan", "source", "report")
    ]
    evidence = dict(
        build=str(build),
        print_ready=False,
        input_sha256={},
        route=report.get("fabrication_route", {}).get("mode"),
        scope="Separate local trials only. No updates to the original verification.",
    )
    renders = {r["part"] for r in report["renders"]}
    names = list(plan["parts"])
    if not names or not all(IDENT.fullmatch(n) for n in names):
        raise ValueError("Invalid part inventory")
    missing = sorted(
        set(names) - renders
        | {n for n in names if not (build / (n + ".stl")).is_file()}
    )
    evidence["missing"] = missing
    inputs = ["plan.json", "source.json", "report.json"] + [
        n + ".stl" for n in names if n not in missing
    ]
    operation = operation or (robustness and bool(plan.get("joint_operations")))
    host = {}
    if (build / "constraints.json").is_file():
        host = json.loads((build / "constraints.json").read_text())
        from .physics.material_profile import with_snap_material
        plan = with_snap_material(plan, host)
    groups = []
    if dynamics or local or mechanism_file is not None:
        groups, protocol_hash = _mechanism_protocol(source, host, mechanism_file)
        if (build / "c2_contract.json").is_file():
            frozen = json.loads((build / "c2_contract.json").read_text())
            if frozen.get("mechanisms") and frozen["mechanisms"] != groups:
                raise ValueError("Selected mechanisms differ from the frozen C2 contract")
        if protocol_hash:
            evidence["mechanism_file_sha256"] = protocol_hash
    if (groups or local or operation or joint_protocols or "snap_profile" in host or "pawl_probe" in host) and (build / "constraints.json").is_file():
        inputs.append("constraints.json")
    if groups and (build / "c2_contract.json").is_file():
        inputs.append("c2_contract.json")
    evidence["input_sha256"] = {n: digest(build / n) for n in inputs}
    out.mkdir(parents=True, exist_ok=False)
    if missing:
        evidence["stock_diagnosis"] = rejected_evidence(
            build, plan, source, report, evidence
        )

    @cache
    def meshes():
        return {n: load_volume(build / (n + ".stl"))[0] for n in names}

    if groups:
        from .mechanism import summary, tracking

        evidence["mechanisms"] = summary(groups)
        save(out / "mechanisms.json", dict(mechanisms=evidence["mechanisms"]))
        if local and not dynamics:
            geometry = dict(status="not_run", reason="Local diagnostics only. Use --dynamics for a full recheck.")
        else:
            geometry = _measure(lambda: _mechanism_geometry(meshes, plan, source, build, groups), missing)
            evidence["mechanism_checks"] = geometry.pop("checks", [])
        evidence["prescribed_motion"] = geometry

    if local:
        from .physics.local_screen import adaptive_screen
        evidence["adaptive"] = _measure(lambda: adaptive_screen(
            meshes(), plan, source, out / "adaptive", mechanisms=groups,
            fine=fine, plan_only=adaptive_plan), missing)

    if "snap_profile" in host and not missing:
        from .physics.snap_contact import attach
        attach(evidence, meshes(), plan, host, True, out)
    if joint_protocols:
        from .joint_protocols import evaluate as check_protocols
        evidence["joint_protocols"] = _measure(lambda: check_protocols(meshes(), plan, source, host), missing)
    if operation:
        from .physics.operation import evaluate_operations

        def evaluate_use():
            contract = (json.loads((build / "constraints.json").read_text())
                        if "constraints.json" in inputs else {})
            return evaluate_operations(meshes(), plan, source, contract, out=out if dynamics else None, cycles=cycles)

        evidence["operation"] = _measure(evaluate_use, missing)
        if loaded_hold:
            from .physics.loaded import screen
            evidence["loaded_hold"] = _measure(
                lambda: screen(meshes(), plan, source, evidence["operation"],
                               out / "loaded_hold", fine=fine), missing)
    if slicing:
        profile = host.get("snap_profile") or host.get("pawl_probe", {}).get("profile")
        evidence["slice"] = _measure(lambda: slice_a1(build, out, snap_profile=profile)
                                     if profile else slice_a1(build, out), missing)
    fixed_only = bool(source.get("joints")) and all(j["type"] == "fixed" for j in source["joints"])
    if dynamics and fixed_only:
        evidence["dynamics"] = dict(status="not_applicable",
                                    reason="No movable target. See fixed_attachment for passive tests.")
        inversion = len(names) > 1 or inversion
    if dynamics and not fixed_only:

        def run():
            from .physics.free import screen

            return screen(
                meshes(),
                plan,
                source,
                out / "dynamics",
                fine=fine,
                drive_past_s=drive_past_s,
                cycles=cycles,
                bidirectional=bidirectional,
                **({"mechanisms": groups} if groups else {}),
            )

        evidence["dynamics"] = _measure(run, missing)
    if groups and (not local or dynamics):
        from .manufacturing.route import combine
        simulation = evidence.get("dynamics", {"reason": "No drive requested"})
        driven = tracking(groups, simulation)
        evidence["mechanism_checks"].extend(driven)
        evidence["mechanism_status"] = combine([geometry, *driven])
    elif groups:
        evidence["mechanism_status"] = "unknown"
    evidence.update(robustness_probes(meshes, plan, source, out, inversion=inversion,
                                      holding=holding, tolerance=tolerance,
                                      offsets_mm=offsets_mm, fine=fine, missing=missing))
    if dynamics and fixed_only:
        def attachment():
            from .fixed import check_fixed, verify_attachments
            from .assemblability import check_assembly
            from .solids import solid, SurfaceDistances
            # Re-evaluate every installation path against this exact set of
            # meshes. Never infer a fastener or successful assembly from labels.
            current = meshes()
            checks = check_assembly(current, plan, {n: solid(m) for n, m in current.items()},
                                    SurfaceDistances())
            fused = check_fixed(build.parent.parent, source, plan, current)
            checks.extend(fused)
            verify_attachments(dict(checks=checks, environment=evidence.get("environment", {}),
                                    snap_contact=evidence.get("snap_contact")),
                               current, plan, source)
            from .manufacturing.route import combine
            return dict(status=combine(fused), joints=fused,
                        scope="Attachment only. Inspect assembly and manufacturing separately.")
        evidence["fixed_attachment"] = _measure(attachment, missing)
    evidence["categories"] = categories(report, evidence)
    if any(digest(build / n) != h for n, h in evidence["input_sha256"].items()):
        raise ValueError("Build changed during measurement")
    save(out / "report.json", evidence)
    return evidence
