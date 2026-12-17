"""A narrow host API. Keep the host filesystem inaccessible to the generator."""

import errno
import json
import math
import os
import re
import shutil
import stat
import tempfile
import threading
import time
from contextlib import contextmanager
from datetime import UTC, datetime
from pathlib import Path

from . import control
from modeling.export import save
from synthesis.parameters import stock_allowance
from verification.analysis import analyze, read
from verification.incremental import digest, key, revision
from verification.validation import evaluate

ROOT = Path(__file__).resolve().parents[1]
LOCK = threading.Lock()
REFERENCES = {
    "local_repair": "Repair an existing feature using the escape section and matched appearance views.",
    "joint_taxonomy": "Combine guidance, capture, holding, stops and compliance.",
    "retention_strategies": "Trace escape paths and secure the final closure.",
    "assembly_strategies": "Probe access, delaying a blocker or splitting a housing. Check closure and attachment.",
    "fdm_design_priors": "Size fits and printable features under process uncertainty.",
}
EDITABLE = {
    "snap_fit",
    "joint_protocols",
    "joint_stages",
    "joint_operations",
    "parts",
    "interfaces",
    "assembly",
    "pins",
    "design",
    "print_rotation_deg",
    "fused",
}
PROCESS = {
    "min_wall_mm",
    "process",
    "bed_mm",
    "bed_provisional",
    "separate_installation_required",
    "print_in_place_gap_mm",
    "co_print_calibration",
    "plate_margin_mm",
    "part_spacing_mm",
}


def fingerprint(root, files):
    return key(
        [(str(f.relative_to(root)), digest(f.read_bytes())) for f in sorted(files)]
    )


def _frozen_files(root):
    """Check each directory before descending, including Windows junctions."""
    pending = [root]
    while pending:
        path = pending.pop()
        info = path.lstat()
        if (
            stat.S_ISLNK(info.st_mode)
            or (os.name == "nt" and info.st_reparse_tag == stat.IO_REPARSE_TAG_MOUNT_POINT)
            or (stat.S_ISREG(info.st_mode) and info.st_nlink > 1)
        ):
            raise ValueError("Symlinks, junctions and hard links not allowed in frozen files")
        if stat.S_ISDIR(info.st_mode):
            pending.extend(path.iterdir())
        elif stat.S_ISREG(info.st_mode):
            yield path


def tree(root):
    return fingerprint(root, _frozen_files(root))


def code():
    files = list(_frozen_files(ROOT / "main.py"))
    for folder in (
        "generation",
        "modeling",
        "synthesis",
        "verification",
        "skills",
    ):
        base = ROOT / folder
        if os.path.lexists(base):
            files.extend(p for p in _frozen_files(base) if p.suffix in (".py", ".html", ".md", ".cpp"))
    return fingerprint(ROOT, files)


def validate_contract(c, src):
    if "mechanisms" in c:
        from synthesis.mechanisms import resolve_mechanisms
        resolve_mechanisms(src, c)
    from verification.physics.operation import validate_use
    validate_use(c, src)
    from synthesis.snap_fit import validate_profile
    validate_profile(c)
    if "joint_evidence" in c:
        from verification.joint_protocols import validate_evidence
        validate_evidence(c, src)
    if set(c) - {
        "mechanisms",
        "joint_use",
        "preload_screen",
        "snap_profile", "snap_task", "pawl_probe",
        "joint_evidence",
        "edit_region",
        "fixed_plan",
        "gap_mm",
        "tests",
        "toolset",
        "guidance",
        "compile_limit",
        "independent_c2",
        "adaptive_region",
        "growth",
    }:
        raise ValueError("Unknown host constraint")
    if c.get("guidance", "guided") not in ("guided", "c2_only"):
        raise ValueError("Unknown guidance condition")
    if c.get("toolset", "bpy") != "bpy":
        raise ValueError("Only native Blender bpy is supported")
    if "compile_limit" in c and (
        type(c["compile_limit"]) is not int or c["compile_limit"] < 1
    ):
        raise ValueError("Expected positive compile limit")
    from verification.refinement.region_expansion import validate as validate_growth

    validate_growth(c, src)
    region = c["edit_region"]
    if not region["boxes_mm"]:
        raise ValueError("Host must supply editable boxes")
    fixed = c["fixed_plan"]
    if set(fixed) - PROCESS:
        raise ValueError("Unknown fixed process setting")
    stock_allowance(fixed)
    if "separate_installation_required" in fixed and type(fixed["separate_installation_required"]) is not bool:
        raise ValueError("separate_installation_required must be boolean")
    if "co_print_calibration" in fixed:
        from verification.manufacturing.calibration import thresholds
        trial = fixed["co_print_calibration"]
        thresholds(trial, trial.get("profile") if isinstance(trial, dict) else None)
    if "print_in_place_gap_mm" in fixed:
        gap = fixed["print_in_place_gap_mm"]
        if type(gap) not in (int, float) or not 0 < gap < math.inf:
            raise ValueError("Expected positive print_in_place_gap_mm")
    lo, hi = c["gap_mm"]
    if not 0 <= lo <= hi < math.inf:
        raise ValueError("Invalid host gap")
    for item in c.get("tests", []):
        if item["op"] not in (
            "coupled",
            "play",
            "search",
            "coverage",
            "bound",
            "physical",
            "retention_path",
            "disassembly",
        ) or not isinstance(item["args"], dict):
            raise ValueError("Unsupported host test")
    if not src["links"]:
        raise ValueError("Missing source links")


def init(root, prepared=None, contract=None):
    root.mkdir(parents=True, mode=0o700)
    seed = root / "seed"
    seed.mkdir()
    if prepared is not None:
        src = read(prepared / "source.json")
        validate_contract(contract, src)
        from synthesis.preprocess import normalize
        from verification.preflight import screen

        shutil.copyfile(prepared / "source.json", seed / "source.json")
        (seed / "inputs").mkdir()
        for f in (prepared / "inputs").glob("*.stl"):
            shutil.copyfile(f, seed / "inputs" / f.name)
        if (prepared / "source_original").is_dir():
            shutil.copytree(prepared / "source_original", seed / "source_original")
        normalize(seed)
        src = read(seed / "source.json")
        contract = json.loads(json.dumps(contract))
        for item in contract.get("tests", []):
            if item["op"] in ("physical", "retention_path"):
                from verification.finite_motion.operation import profile

                profile(item["args"].get("operation_profile"))
            if item["op"] not in ("search", "physical", "bound"):
                continue
            from verification.finite_motion.benchmark import source_points
            from verification.finite_motion.search import task

            args = item["args"]
            joint = next((j for j in src["joints"] if j["name"] == args["joint"]), None)
            if not joint:
                raise ValueError("Unknown frozen search joint")
            if "landmarks_mm" not in args:
                args["landmarks_mm"] = source_points(
                    seed, src, joint["child"], contract["edit_region"]["boxes_mm"]
                )
            import inspect
            from verification.analysis import FINITE

            if item["op"] != "search":
                inspect.signature(FINITE[item["op"]]).bind(None, None, src, **args)
            if item["op"] == "physical":
                task(
                    src,
                    **{
                        k: v
                        for k, v in args.items()
                        if k
                        not in (
                            "traversal",
                            "enclosure",
                            "connectors",
                            "release_fractions",
                            "operation_profile",
                        )
                    },
                )
            elif item["op"] == "search":
                task(src, **args)
        save(seed / "edit_region.json", contract["edit_region"])
        if "adaptive_region" in contract:
            from synthesis.edit_region import adapt

            contract["edit_region"] = adapt(seed, **contract["adaptive_region"])
        save(seed / "constraints.json", contract)
        from verification.contract import freeze as freeze_verification

        try:
            settings = dict(seeds=[0])
            settings.update(contract.get("independent_c2", {}))
            verification = freeze_verification(seed, **settings)
        except (ValueError, KeyError, OSError, TypeError) as exc:
            # Missing protected material is an explicit verification gap. Preserve
            # the ability to model a joint whose whole child is editable.
            verification = {"unavailable": str(exc)}
        save(seed / "c2_contract.json", verification)
        save(seed / "preflight.json", screen(seed))
        from synthesis.analysis import analyze

        if not control.enabled(root):
            save(seed / "synthesis.json", analyze(seed))
    elif contract is not None:
        contract = {"backend": "bpy", **contract}
        if (
            set(contract) != {"backend", "author_limit"}
            or contract["backend"] != "bpy"
            or type(contract["author_limit"]) is not int
            or contract["author_limit"] < 1
        ):
            raise ValueError(
                "Virtual contract requires backend and positive author_limit"
            )
        save(seed / "constraints.json", contract)
    manifest = dict(
        mode="virtual" if prepared is None else "fabrication",
        seed=tree(seed),
        sdk=code(),
    )
    save(root / "manifest.json", manifest)
    return dict(session=str(root), anchor=key(manifest), **manifest)


def check_plan(plan, c):
    if not isinstance(plan, dict) or set(plan) - EDITABLE:
        raise ValueError(
            "Only design fields are writable. Process and thresholds belong to host"
        )
    if not plan.get("parts") or not plan.get("assembly"):
        raise ValueError("Supply parts and assembly")
    from verification.physics.operation import validate_plan
    validate_plan(plan, c)
    if "joint_protocols" in plan:
        if c.get("guidance") == "c2_only":
            raise ValueError("No C1 templates in the C2-only condition")
        from verification.joint_protocols import validate_plan as validate_protocols
        validate_protocols(plan, c)
    if "snap_fit" in plan or "snap_profile" in c:
        from synthesis.snap_fit import declaration
        if "snap_task" not in c:
            raise ValueError("Provide a host snap_profile and snap_task")
        declaration(plan, c["snap_task"])
    for interface in plan.get("interfaces", []):
        if interface.get("gap_mm") != c["gap_mm"]:
            raise ValueError("Interface must use frozen gap_mm")
    if "adaptive_region" in c:
        steps = [plan["assembly"][0]] + [
            dict(auto_route=True, **s) if "auto_route" not in s else s
            for s in plan["assembly"][1:]
        ]
        plan = dict(plan, assembly=steps)
    from verification.manufacturing.route import groups
    full = dict(plan, **c["fixed_plan"])
    groups(full)
    return full


def audit(root):
    previous = None
    file = root / "audit.jsonl"
    if file.exists():
        with file.open(encoding="utf-8") as f:
            for line in f:
                event = json.loads(line)
                token = event.pop("hash")
                if event["previous"] != previous or key(event) != token:
                    raise ValueError("Broken audit chain")
                previous = token
    return previous


def work(root):
    token = (root / "current").read_text().strip()
    if not re.fullmatch(r"candidate-[a-z0-9_]+", token):
        raise ValueError("Invalid candidate")
    return root / token


def fresh(root):
    return Path(tempfile.mkdtemp(prefix="candidate-", dir=root))


def checked_design(design, plan, c):
    full = check_plan(plan, c)
    from modeling.sandbox import inspect_design

    inspect_design(design)
    return full


def store_design(w, design, plan):
    if "joint_protocols" in plan:
        from verification.joint_protocols import validate_plan
        validate_plan(plan, source=read(w / "source.json"))
    if "joint_stages" in plan:
        from verification.dof import validate_stages
        validate_stages(plan, read(w / "source.json"))
    (w / "design.py").write_text(design, encoding="utf-8", newline="\n")
    save(w / "plan.json", plan)


def candidate(root, design, plan):
    full = checked_design(design, plan, read(root / "seed/constraints.json"))
    w = fresh(root)
    shutil.copytree(
        root / "seed",
        w,
        dirs_exist_ok=True,
        ignore=shutil.ignore_patterns("synthesis.json"),
    )
    from verification.refinement.region_expansion import apply, grants

    apply(w, read(root / "seed/constraints.json"), grants(root))
    store_design(w, design, full)
    return w


def design_of(w, c):
    plan = read(w / "plan.json")
    editable = {k: v for k, v in plan.items() if k in EDITABLE}
    if check_plan(editable, c) != plan:
        raise ValueError("Candidate changed a locked field")
    design = (w / "design.py").read_text(encoding="utf-8")
    return design, editable


def build(root, w, full):
    from .cli import summarize
    from verification.feedback import for_agent, for_candidate

    report = evaluate(w, full=full, visual=True)
    report.update(for_candidate(root, w, report, full=full, guided=not control.enabled(root)))
    save(Path(report["directory"]) / "report.json", report)
    save(w / "report.json", report)
    out = summarize(report, full)
    out.update(for_agent(report))
    out.update(
        candidate=w.name,
        revision=revision(w),
        build_sha256=tree(Path(report["directory"])),
        report_sha256=digest((w / "report.json").read_bytes()),
        appearance=report["appearance"],
        travel=[
            {
                k: v
                for k, v in x.items()
                if k
                in (
                    "joint",
                    "mode",
                    "required",
                    "axes",
                    "coordinate_units",
                    "unit",
                    "tolerance",
                    "coverage",
                    "containment",
                    "conditional_on_seating",
                    "internal_rest_issues",
                    "axial_limit_status",
                    "coupled_containment",
                    "mechanism",
                    "driver",
                    "role",
                    "scope",
                    "nominal_status",
                    "status",
                    "reason",
                    "lower",
                    "upper",
                )
            }
            for x in report["checks"]
            if x["stage"] == "motion_range"
        ],
        original_region_preservation=report.get("original_region_preservation"),
        pre_growth_preservation=report.get("pre_growth_preservation"),
        diagnostics=[
            r
            for r in report["checks"]
            if r["stage"]
            in (
                "play",
                "search",
                "coverage",
                "bound",
                "physical",
                "retention_path",
                "disassembly",
                "coupled",
                "mechanism_tracking",
                "output_linkage",
                "assembly",
                "motion",
                "preservation",
                "export_fidelity",
                "source_preflight",
                "fixed_joint",
            )
        ],
    )
    from verification.witnesses import collect
    from .assessment import function_targets, measurements
    source = read(root / "seed/source.json")
    out["witnesses"] = collect(root, report, source)
    if full:
        out["function_targets"] = function_targets(report, source, read(root / "seed/constraints.json"))
    out["functional_measurements"] = measurements(report)
    return out


def candidate_history(root):
    log = root / "audit.jsonl"
    rows = []
    for line in log.read_text().splitlines() if log.exists() else []:
        event = json.loads(line)
        for item in event.get("snapshots", []):
            rows.append(dict(item, operation=event["op"], event=event["hash"]))
    return rows


def snapshots(root, mode, op, result):
    """Store editable recipes separately so incremental revisions cannot erase them."""
    if mode == "virtual":
        if op != "author":
            return []
        w = work(root)
        feasible = not result["intersections"] and all(
            x["status"] == "pass" for x in result["motion"]
        )
        return [
            dict(candidate=w.name, snapshot=virtual_hash(w), kinematic_clear=feasible)
        ]
    if op not in (
        "submit",
        "revise",
        "edit_native",
        "apply_stop",
        "apply_sector",
        "compile",
        "verify",
        "optimize",
        "repair",
        "select",
    ):
        return []
    rows = []
    for entry in result.get("trials", [result]):
        w = root / entry["candidate"]
        design, plan = design_of(w, read(root / "seed/constraints.json"))
        recipe = dict(design=design, plan=plan)
        token = key(recipe)
        folder = root / "recipes"
        folder.mkdir(exist_ok=True)
        save(folder / (token + ".json"), recipe)
        rows.append(
            dict(
                candidate=w.name,
                snapshot=token,
                status=entry.get("status"),
                checks=entry.get("checks"),
                automatic_checks=entry.get("automatic_checks"),
            )
        )
    return rows


def virtual_hash(w):
    asset = w / "asset"
    files = [
        w / "spec.json",
        asset / "model.urdf",
        asset / "model.py",
        *asset.glob("*.stl"),
    ]
    return key([fingerprint(w, files), revision(asset / "prepared")])


def select(root, mode, snapshot):
    row = next(
        (r for r in reversed(candidate_history(root)) if r["snapshot"] == snapshot),
        None,
    )
    if row is None or not re.fullmatch(r"[a-f0-9]{64}", snapshot):
        raise ValueError("Choose an audited snapshot from this session")
    if mode == "virtual":
        w = root / row["candidate"]
        if virtual_hash(w) != snapshot:
            raise ValueError("Virtual candidate changed")
        result = dict(candidate=w.name, prepared=str(w / "asset/prepared"))
    else:
        recipe = read(root / "recipes" / (snapshot + ".json"))
        if key(recipe) != snapshot:
            raise ValueError("Recipe changed")
        w = candidate(root, **recipe)
        result = dict(candidate=w.name, revision=revision(w), needs_verification=True)
    (root / "current").write_text(w.name)
    return result


def source_analysis(root, joint=None):
    """Use the frozen report unless audited region grants changed the search domain."""
    from verification.refinement.region_expansion import grants, region
    from synthesis.analysis import analyze, select, summary

    seed = root / "seed"
    events = grants(root)
    if events:
        active = region(read(seed / "constraints.json"), events)
        report = analyze(seed, region=active)
    else:
        report = read(seed / "synthesis.json")
    if joint is None:
        return summary(report)
    return select(report, joint)


def manual_documents(root, reference=""):
    """Read only stage-appropriate guides under the session's frozen code check."""
    seed = root / "seed"
    physical = (seed / "source.json").is_file()
    base = ROOT / "skills"

    def guide(name):
        path = base / (name + ".md")
        if path.resolve() != path or not path.is_file():
            raise ValueError("Missing or linked guide")
        return path.read_text(encoding="utf-8")

    if physical and control.enabled(root) and reference:
        raise ValueError("No design references in C2-only control")
    if reference != "":
        if not physical:
            raise ValueError("Design references require a fabrication session")
        if not isinstance(reference, str) or reference not in REFERENCES:
            raise ValueError("Choose a reference ID from manual().references")
        return dict(reference=reference, content=guide("references/" + reference))

    contract = seed / "constraints.json"
    result = dict(
        stage="fabrication" if physical else "virtual",
        backend="bpy",
        contract=read(contract) if contract.exists() else {},
        modeling=guide("modeling"),
    )
    if physical and control.enabled(root):
        return dict(
            **result,
            fabrication=guide("fabrication"),
            condition="C2 only. Use inputs and basic geometry queries. Revise using C2 feedback.",
        )
    if physical:
        if (seed / "synthesis.json").is_file():
            result["synthesis"] = source_analysis(root)
        result.update(
            joint_selection=guide("mechanism_design"),
            fabrication=guide("fabrication"),
            # Retain the public field used by existing MCP clients.
            optimization=guide("refinement"),
            references=dict(REFERENCES),
        )
    return result


def dispatch(root, mode, op, data):
    if op == "manual":
        return manual_documents(root, **data)
    if mode == "fabrication" and control.enabled(root):
        control.check(op, data)
    if mode == "fabrication" and op == "assess_function":
        from .assessment import assessment
        return assessment(review(root, key(read(root / "manifest.json"))), **data)
    if mode == "fabrication" and op in ("visual_pair", "assess_preference"):
        from .preferences import assess_preference, visual_pair

        function = visual_pair if op == "visual_pair" else assess_preference
        return function(root, **data)
    if op == "history":
        return dict(
            snapshots=candidate_history(root),
            current=work(root).name if (root / "current").exists() else None,
        )
    if op == "select":
        return select(root, mode, **data)
    if mode == "fabrication":
        contract = read(root / "seed/constraints.json")
        if "compile_limit" in contract and op in ("compile", "verify"):
            log = root / "audit.jsonl"
            history = (
                [json.loads(line) for line in log.read_text().splitlines()]
                if log.exists()
                else []
            )
            limit = contract["compile_limit"] if op == "compile" else 1
            from verification.refinement.counterexample import used

            count = (
                used(root)
                if op == "compile"
                else sum(e["op"] == op and "result" in e for e in history)
            )
            if count >= limit:
                raise ValueError(f"{op} budget exhausted")
    elif (root / "seed/constraints.json").is_file():
        c = read(root / "seed/constraints.json")
        if op == "author":
            if data.get("backend", "bpy") != c["backend"]:
                raise ValueError("Use frozen backend " + c["backend"])
            log = root / "audit.jsonl"
            if (
                log.exists()
                and sum(
                    json.loads(line)["op"] == "author"
                    for line in log.read_text().splitlines()
                )
                >= c["author_limit"]
            ):
                raise ValueError("Author budget exhausted")
    if op in ("fit", "bearing", "mobility", "simulate"):
        from .cli import calculate

        return calculate(op, data)
    if mode == "virtual" and op == "query":
        from synthesis.geometry_query import query

        return query(work(root) / "asset/prepared", dict(data, domain="source"))
    if mode == "virtual" and op == "gravity":
        from verification.explore import gravity
        from verification.solids import load_volume

        asset = work(root) / "asset"
        source = read(asset / "prepared/source.json")
        owners = {n: n for n in source["links"]}
        meshes = {n: load_volume(asset / (n + ".stl"))[0] for n in owners}
        return gravity(meshes, {"parts": owners}, source, **data)
    if mode == "virtual":
        if op != "author":
            raise ValueError("Virtual mode supports author, query and gravity")
        from modeling.blender import build as author

        backend = data.get("backend", "bpy")
        if set(data) - {"backend", "design", "spec"}:
            raise ValueError("Expected backend, design and spec")
        if backend != "bpy":
            raise ValueError("Only native Blender bpy is supported")
        w = fresh(root)
        save(w / "spec.json", data["spec"])
        result = author(w / "asset", data["design"], data["spec"], backend)
        (root / "current").write_text(w.name)
        return result
    c = read(root / "seed/constraints.json")
    if op == "snap_analysis":
        w = work(root)
        r = read(w/"report.json")
        if (set(data) != {"joint"} or data["joint"] not in read(w/"plan.json").get("joint_protocols", {})
                or revision(w) != r.get("input_revision") or not r.get("snap_contact")):
            raise ValueError("Compile the current snap candidate before querying its declared joint")
        return r["snap_contact"]
    if op == "joint_template":
        from modeling.joint_assets import definition
        from synthesis.joint_catalog import FAMILIES
        if not data:
            return FAMILIES
        if set(data) - {"family", "options"}:
            raise ValueError("Expected family and optional drawing inputs")
        return definition(data.get("family"), data.get("options"))
    if op == "joint_options":
        raise ValueError(
            "joint_options retired. Use manual(reference='joint_taxonomy') and source queries."
        )
    if op == "joint_analysis":
        if set(data) != {"joint"} or not isinstance(data["joint"], str):
            raise ValueError("Supply a source joint name")
        return source_analysis(root, data["joint"])
    if op == "inputs":
        from verification.refinement.region_expansion import grants, region

        return dict(
            synthesis=None if control.enabled(root) else source_analysis(root),
            joint_selection="Choose independently using the frozen source and C2."
            if control.enabled(root)
            else "Start from synthesis. Inspect joint_analysis(joint) for evidence and uncovered paths. Use typed queries to resolve uncertainties. Explain your choice, any departures and remaining risks in plan.design.",
            active_edit_region=region(c, grants(root)),
            source=read(root / "seed/source.json"),
            region_policy=(
                read(root / "seed/region_policy.json")
                if (root / "seed/region_policy.json").exists()
                else None
            ),
            preflight=(
                read(root / "seed/preflight.json")
                if (root / "seed/preflight.json").exists()
                else None
            ),
            constraints=c,
            assets=sorted(p.stem for p in (root / "seed/inputs").glob("*.stl")),
        )
    if op == "submit":
        w = candidate(root, **data)
        (root / "current").write_text(w.name)
        return dict(candidate=w.name, revision=revision(w))
    if (
        op == "query"
        and data.get("domain") == "source"
        and not (root / "current").exists()
    ):
        from synthesis.geometry_query import query

        # Queries create views. Keep the frozen seed immutable.
        scratch = root / "source-preview"
        if not scratch.exists():
            shutil.copytree(root / "seed", scratch)
        return query(scratch, data)
    w = work(root)
    design, plan = design_of(w, c)
    if c.get("growth"):
        from verification.refinement.region_expansion import grants, region

        if read(w / "edit_region.json") != region(c, grants(root)):
            raise ValueError(
                "Active edit region differs from audited grants. Select a saved recipe."
            )
    if op == "assembly_probe":
        from verification.refinement.assembly_probe import inspect

        return inspect(w, **data)
    if op == "edit_native" and "witness_id" in data:
        from verification.witnesses import locate
        from verification.incremental import revision as current_revision
        evidence = locate(root, data["witness_id"])
        if current_revision(w) != evidence["revision"]:
            raise ValueError("Witness-guided editing needs the originating revision. Replay on the current candidate first.")
        data = {k:v for k,v in data.items() if k != "witness_id"}
    if op in ("locate_witness", "range_extent") or (op in ("replay", "repair", "propose") and "witness_id" in data):
        from verification.witnesses import locate, replay, repair_arguments
        if set(data) != {"witness_id"}:
            raise ValueError("Supply witness_id alone. Path, joint and landmarks are frozen.")
        ident = data["witness_id"]
        evidence = locate(root, ident)
        if evidence["kind"] == "mechanism_tracking" and op not in ("locate_witness", "replay"):
            raise ValueError("Use locate_witness and replay for recorded motion. After edit_native, "
                             "run a new verification. A tracking sample is not an axial stop.")
        if op == "range_extent":
            from verification.range_extent import measure
            return dict(measure(w, evidence), witness_id=ident, revision=revision(w))
        if op == "locate_witness":
            return dict(witness_id=ident, **evidence)
        if op == "replay":
            return dict(replay(w, evidence), witness_id=ident)
        action = op
        data = repair_arguments(w, evidence)
        if evidence["kind"] != "off_axis":
            if evidence["kind"] != "axial":
                raise ValueError("Inspect locate_witness, edit_native with this ID, then compile and replay. Automatic stop placement requires an axial overshoot.")
            op = "stop_candidates" if action == "propose" else "apply_stop"
            data["side"] = evidence["side"]
        else:
            from verification.refinement.counterexample import probe
            current_search = probe(read(w / "report.json"), data["joint"])
            if (current_search.get("witness") or {}).get("path") != evidence["path"] or current_search.get("contract") != evidence["contract"]:
                raise ValueError("This search differs from the current compiled repair objective. Use locate_witness to guide a local edit.")
    if op == "sector_candidates":
        from verification.refinement.sector_stop import propose

        return propose(w, **data)
    if op == "stop_candidates":
        from verification.refinement.stop_patch import propose

        return propose(w, **data)
    if op in ("apply_stop", "apply_sector"):
        if op == "apply_stop":
            from verification.refinement.stop_patch import edit
        else:
            from verification.refinement.sector_stop import edit

        revised, patch = edit(w, design, **data)
        full = checked_design(revised, plan, c)
        store_design(w, revised, full)
        return dict(
            candidate=w.name, revision=revision(w), patch=patch, needs_compile=True
        )
    if op == "compare_design":
        from verification.refinement.ranking import consider

        if set(data) != {"joint", "family", "rationale"}:
            raise ValueError("Provide joint, family, rationale")
        snapshot = key(dict(design=design, plan=plan))
        return consider(root, w, c, snapshot, **data)
    if op in ("region_probe", "expand_region"):
        from verification.refinement.region_expansion import request

        return request(root, w, c, commit=op == "expand_region", **data)
    if op == "edit_native":
        if set(data) - {"replace", "plan"}:
            raise ValueError("Only native design text and editable plan are supported")
        for old, new in data.get("replace", []):
            if not old or design.count(old) != 1:
                raise ValueError("Expected one exact occurrence of " + old[:80])
            design = design.replace(old, new, 1)
        op, data = "revise", dict(design=design, plan=data.get("plan", plan))
    if op == "revise":
        if set(data) != {"design", "plan"}:
            raise ValueError("Only design and plan are editable")
        full = checked_design(data["design"], data["plan"], c)
        store_design(w, data["design"], full)
        return dict(candidate=w.name, revision=revision(w))
    if op == "design":
        return dict(design=design, plan=plan)
    if op == "verify":
        # Ignore all previous outputs and candidate copies of frozen inputs.
        clean = candidate(root, design, plan)
        result = build(root, clean, True)
        (root / "current").write_text(clean.name)
        return result
    if op == "compile":
        return build(root, w, False)
    if op == "query":
        from synthesis.geometry_query import query

        return query(w, data)
    if op in ("repair", "propose"):
        from verification.refinement.counterexample import repair

        result = repair(
            candidate,
            build,
            root,
            w,
            c,
            design,
            plan,
            propose_only=op == "propose",
            **data,
        )
        if result.get("needs_verification"):
            (root / "current").write_text(result["candidate"])
        return result
    if op in (
        "preview",
        "coupled",
        "play",
        "search",
        "replay",
        "locality",
        "coverage",
        "bound",
        "physical",
        "retention_path",
        "disassembly",
        "order",
        "gravity",
        "contacts",
    ):
        result = analyze(w, op, data)
        if op in ("search", "physical"):
            from verification.witnesses import collect
            report = read(w / "report.json")
            evidence = dict(directory=report["directory"], input_revision=report["input_revision"], checks=[result])
            result["witnesses"] = collect(root, evidence, read(root/"seed/source.json"))
        return result
    if op == "report":
        report = read(w / "report.json")
        report["current"] = report.get("input_revision") == revision(w)
        return report
    if op == "optimize":
        from verification.refinement.grid import optimize

        import math
        from verification.refinement.counterexample import used

        count = math.prod(len(v) for v in data["grid"].values())
        if "compile_limit" in c and used(root) + count > c["compile_limit"]:
            raise ValueError("compile budget exhausted")
        result = optimize(root, plan, data["template"], data["grid"], candidate, build)
        if (w / "report.json").is_file():
            previous = read(w / "report.json")
            if previous.get("input_revision") == revision(w):
                from verification.refinement.priority import decision

                choice = decision(previous, read(Path(result["best"]["report"])))
                result["against_current"] = choice
                if choice["choice"] != "advance":
                    result["best_trial"] = result["best"]
                    result["best"] = dict(candidate=w.name, retained=True)
        (root / "current").write_text(result["best"]["candidate"])
        return result
    raise ValueError("Unsupported generation action")


@contextmanager
def _session_lock(root):
    """Serialize host calls and audit updates across threads and processes."""
    with LOCK, (root / ".lock").open("a+b") as lock:
        if os.name == "nt":
            import msvcrt

            # Windows permits locking a byte beyond EOF. Always use offset zero,
            # even for an existing lock file. LK_LOCK itself gives up after 10s.
            lock.seek(0)
            while True:
                try:
                    msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
                    break
                except OSError as exc:
                    if exc.errno != errno.EACCES:
                        raise
                    time.sleep(0.05)
            try:
                yield
            finally:
                msvcrt.locking(lock.fileno(), msvcrt.LK_UNLCK, 1)
            return

        import fcntl

        fcntl.flock(lock, fcntl.LOCK_EX)
        yield


def call(root, anchor, op, data):
    with _session_lock(root):
        previous = audit(root)
        event = dict(
            previous=previous,
            time=datetime.now(UTC).isoformat(),
            anchor=anchor,
            op=op,
            arguments=data,
        )
        try:
            m = read(root / "manifest.json")
            if (
                key(m) != anchor
                or tree(root / "seed") != m["seed"]
                or code() != m["sdk"]
            ):
                raise ValueError("Frozen input, host contract or SDK changed")
            result = dispatch(root, m["mode"], op, data)
            if tree(root / "seed") != m["seed"] or code() != m["sdk"]:
                raise ValueError("Frozen state changed during execution")
            event["snapshots"] = snapshots(root, m["mode"], op, result)
            if op in ("compile", "verify"):
                result["snapshot"] = event["snapshots"][0]["snapshot"]
            if op in ("compile", "visual_pair"):
                from .preferences import attach

                attach(root, event, result)
            # The frozen guides can be reproduced from the SDK. Record what the
            # agent read without duplicating the entire handbook on every call.
            event["result"] = (
                dict(response_sha256=key(result)) if op == "manual" else result
            )
        except Exception as exc:
            event["error"] = str(exc)
            raise
        finally:
            token = key(event)
            with (root / "audit.jsonl").open("a", encoding="utf-8", newline="\n") as f:
                f.write(json.dumps(dict(event, hash=token), allow_nan=False) + "\n")
        return dict(audit_head=token, result=result)


def review(root, anchor, expected_head=None):
    """Check externally saved anchors and bind the last verification to current files."""
    m = read(root / "manifest.json")
    if key(m) != anchor or code() != m["sdk"] or tree(root / "seed") != m["seed"]:
        raise ValueError("Host manifest, inputs or SDK changed")
    head = audit(root)
    if expected_head is not None and head != expected_head:
        raise ValueError("Audit head differs from external record")
    events = [
        json.loads(line) for line in (root / "audit.jsonl").read_text().splitlines()
    ]
    verified = next(
        (e for e in reversed(events) if e["op"] == "verify" and "result" in e), None
    )
    out = dict(
        mode=m["mode"],
        audit_head=head,
        external_head_checked=expected_head is not None,
        operations=[e["op"] for e in events],
        rejected=sum("error" in e for e in events),
        current_verification=False,
        print_ready=False,
    )
    if m["mode"] == "fabrication":
        from .preferences import recorded_votes

        out["visual_preferences"] = recorded_votes(root, events)
    if verified:
        w = work(root)
        result = verified["result"]
        if (
            w.name == result["candidate"]
            and revision(w) == result["revision"]
            and digest((w / "report.json").read_bytes()) == result["report_sha256"]
            and tree(Path(result["report"]).parent) == result["build_sha256"]
        ):
            out.update(
                current_verification=True,
                automatic_checks=result["automatic_checks"],
                function_targets=result.get("function_targets", {}),
                fabrication_route=result.get("fabrication_route", {"status":"unknown"}),
                report=result["report"],
                report_sha256=result["report_sha256"],
            )
            for event in reversed(events):
                if event is verified:
                    break
                if event["op"] == "assess_function" and "result" in event:
                    out["functional_assessment"] = event["result"]
                    break
    return out
