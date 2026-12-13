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


def categories(report, measured=None):
    """Index C2 evidence by question. Never promote a finite probe to a verdict."""
    report = report_view(report)
    offline = measured is not None
    data = measured if offline else report
    stage_counts = {}
    for row in report.get("checks", []):
        states = stage_counts.setdefault(row["stage"], {})
        status = row.get("status", "unknown")
        states[status] = states.get(status, 0) + 1

    def group(*stages):
        return dict(check_source="saved_build" if offline else "current_build",
                    checks={s: stage_counts[s] for s in stages if s in stage_counts})

    groups = {
        "geometry_validity": group("geometry", "interface", "preservation", "fixed_joint"),
        "motion_range_fidelity": group("motion", "coverage", "motion_range"),
        "constraint_integrity": group("play", "search", "bound", "independent_c2",
                                      "retention", "thread_pull", "physical", "retention_path", "angle_holding"),
        "assemblability": group("assembly", "co_print_gap", "thread_fit", "fabrication_route"),
        "manufacturability": group("printability", "print_export",
                                    "build_volume", "plate_layout", "slice"),
    }
    groups["geometry_validity"]["missing"] = data.get("missing", report.get("missing_parts", []))
    groups["assemblability"]["route"] = _select(report.get("fabrication_route", {}),
                                               "mode status unresolved")
    motion = groups["motion_range_fidelity"]
    motion["by_joint"] = [
        _select(row, "joint coverage containment axial_limit_status coupled_containment conditional_on_seating")
        for row in report.get("checks", []) if row.get("stage") == "motion_range"
    ]
    dynamics = data.get("dynamics" if offline else "physical_simulation", {})
    if dynamics:
        motion["driven"] = _select(dynamics, "status reason summary cycles bidirectional")
    integrity = groups["constraint_integrity"]
    if "operation" in data:
        from .physics.operation import summary
        integrity["operation"] = summary(data["operation"])
    if "loaded_hold" in data:
        integrity["loaded_hold"] = data["loaded_hold"]
    integrity["off_path"] = [
        _select(j, "joint lower_mm upper_mm upper_status")
        for j in (report.get("independent_c2") or {}).get("joints", [])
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
                obs["gravity"].append(v)
        if env["requested"]["holding"]:
            obs["holding"] = [
                _select(row, "joint case effort unit load_unit initial_at duration_s elapsed_s "
                             "peak_abs_drift end_drift delta_vs_gravity outcome reason")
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


def slice_a1(build, out):
    """Measure sliceability even when support needs review. Never waive that review."""
    result = repack(build, bed=(256, 256, 256), output=out)
    layout = result["checks"][-1]
    plates = Path(result["print_directory"])
    evidence = dict(layout=layout, directory=str(plates), status="unknown")
    if layout["missing"] or layout["unplaced_size_mm"] or not layout["plates"]:
        return dict(evidence, reason="Incomplete plate inventory")
    rows = slice_plates(plates, [p["file"] for p in layout["plates"]], preset="a1-pla")
    states = {row["status"] for row in rows}
    ok = len(rows) == len(layout["plates"]) and states == {"pass"}
    return dict(
        evidence,
        results=rows,
        status="pass" if ok else "fail" if "fail" in states else "unknown",
    )


def evaluate(
    build, output, *, slicing=False, dynamics=False, fine=False, drive_past_s=0.0,
    cycles=1, bidirectional=False, inversion=False, holding=False, tolerance=False,
    robustness=False, offsets_mm=None, operation=False, loaded_hold=False, joint_protocols=False,
):
    build = Path(build).resolve()
    out = Path(output).resolve()
    if robustness:
        inversion = holding = tolerance = True
    if loaded_hold:
        operation = True
    if not (slicing or dynamics or inversion or holding or tolerance or operation or joint_protocols):
        raise ValueError("Select --slice-a1, --dynamics, --inversion, --holding, --tolerance, --operation, --joint-protocols or --robustness")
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
    if fine and not (dynamics or inversion or holding or loaded_hold):
        raise ValueError("--fine requires --dynamics, --inversion, --holding, --loaded-hold or --robustness")
    if (drive_past_s or cycles != 1 or bidirectional) and not dynamics:
        raise ValueError("Dynamics settings require --dynamics")
    if out == build or build in out.parents:
        raise ValueError("Keep results outside the input build")
    out.mkdir(parents=True, exist_ok=False)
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
    if (operation or joint_protocols) and (build / "constraints.json").is_file():
        inputs.append("constraints.json")
    evidence["input_sha256"] = {n: digest(build / n) for n in inputs}
    if missing:
        evidence["stock_diagnosis"] = rejected_evidence(
            build, plan, source, report, evidence
        )

    @cache
    def meshes():
        return {n: load_volume(build / (n + ".stl"))[0] for n in names}

    if joint_protocols:
        from .joint_protocols import evaluate as check_protocols
        host = json.loads((build/"constraints.json").read_text()) if "constraints.json" in inputs else {}
        evidence["joint_protocols"] = _measure(lambda: check_protocols(meshes(), plan, source, host), missing)
    if operation:
        from .physics.operation import evaluate_operations

        def evaluate_use():
            contract = (json.loads((build / "constraints.json").read_text())
                        if "constraints.json" in inputs else {})
            return evaluate_operations(meshes(), plan, source, contract)

        evidence["operation"] = _measure(evaluate_use, missing)
        if loaded_hold:
            from .physics.loaded import screen
            evidence["loaded_hold"] = _measure(
                lambda: screen(meshes(), plan, source, evidence["operation"],
                               out / "loaded_hold", fine=fine), missing)
    if slicing:
        evidence["slice"] = _measure(lambda: slice_a1(build, out), missing)
    if dynamics:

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
            )

        evidence["dynamics"] = _measure(run, missing)
    evidence.update(robustness_probes(meshes, plan, source, out, inversion=inversion,
                                      holding=holding, tolerance=tolerance,
                                      offsets_mm=offsets_mm, fine=fine, missing=missing))
    evidence["categories"] = categories(report, evidence)
    if any(digest(build / n) != h for n, h in evidence["input_sha256"].items()):
        raise ValueError("Build changed during measurement")
    save(out / "report.json", evidence)
    return evidence
