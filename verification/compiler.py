"""Compile an isolated Blender design into a separate set of candidate STLs and an audit report."""

import json
import tempfile
import time
import traceback
from pathlib import Path

import trimesh

from modeling.blender import render_part
from modeling.export import save
from modeling.sandbox import IDENT

from .checks import inspect
from .motion_range import host_policies
from .geometry import topology
from .incremental import Cache, revision
from .inventory import inventory, resolve_retention
from .manufacturability import export_plates, orientations, plate_checks
from .physics import physical_evidence
from .preservation import preservation
from .solids import load_volume


def checks_status(checks):
    """Only affirmative or explicitly inapplicable required checks are complete."""
    states = {row["status"] for row in checks if row.get("diagnostic_only") is not True}
    if "fail" in states:
        return "failure"
    if "pass" in states and states <= {"pass", "not_applicable"}:
        return "success"
    return "incomplete"


def compile_design(work, *, full=False):
    work = Path(work).resolve()
    runs = work / "runs"
    runs.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix="build-", dir=runs))
    report = {
        "status": "failure",
        "print_ready": False,
        "directory": str(out),
        "checks": [],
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

    stage = "input"
    try:
        report["input_revision"] = revision(work)
        source = json.loads((work / "source.json").read_text())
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
        for part in parts:
            stage = f"render/{part}"
            progress(stage)
            start = time.monotonic()
            try:
                mesh, removed, reused = cache.render(part, render_part, load_volume)
            except Exception as exc:  # noqa: BLE001 - preserve independent part diagnostics
                failure = {
                    "stage": stage,
                    "status": "fail",
                    "part": part,
                    "error": str(exc),
                }
                (out / f"{part}.error.log").write_text(traceback.format_exc())
                raw = out / (part + ".stl")
                rejected = out / "rejected" / raw.name
                if raw.exists():
                    rejected.parent.mkdir(exist_ok=True)
                    raw.replace(rejected)
                if rejected.exists():
                    failure["diagnostic_only"] = str(rejected.relative_to(out))
                    try:
                        failure["topology"] = topology(
                            trimesh.load(rejected, force="mesh"), source["joints"]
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
        stage = "orientation"
        progress(stage)
        angles = orientations(meshes, plan)
        report["automatic_orientations"] = sorted(
            set(meshes) - set(plan.get("print_rotation_deg", {}))
        )
        plan = dict(plan, print_rotation_deg=angles)
        stage = "validation"
        progress(stage)
        report["checks"].extend(
            inspect(
                meshes, plan, source, partial=partial, cache=cache, progress=progress,
                range_rules=host_policies(work, source), full=full,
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
        plates, exported = export_plates(out, meshes, plan)
        report["checks"].extend(exported)
        report["print_directory"] = str(plates)
        stage = "plate_layout"
        progress(stage)
        plate_checks(plates, meshes, plan, report["checks"], partial, progress)
        # A single declared gap cannot stand in for every joint on a multi-link design.
        covered = {
            frozenset(parts[n] for n in item["parts"])
            for item in plan.get("interfaces", [])
        }
        for joint in source["joints"]:
            if (
                joint["type"] != "fixed"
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
        contract_path = work / "constraints.json"
        if contract_path.exists():
            from .analysis import required

            contract = json.loads(contract_path.read_text())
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
                tests = required(meshes, plan, source, contract, progress=progress)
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
        report["status"] = checks_status(report["checks"])
    except Exception as exc:  # noqa: BLE001 - emit a failure report at the compiler boundary
        report["checks"].append({"stage": stage, "status": "fail", "error": str(exc)})
        (out / "error.log").write_text(traceback.format_exc())
    try:
        cache.save()
    except (OSError, ValueError, TypeError) as exc:
        report["cache"]["write_error"] = str(exc)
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
