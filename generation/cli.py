"""ArtiAgent CAD and verification tools. Only generate launches a model client."""

import argparse
import json
import sys
from collections import Counter
from pathlib import Path


def payload(value):
    if value == "-":
        # Let JSON decode piped bytes as UTF-8, independent of the Windows locale.
        value = getattr(sys.stdin, "buffer", sys.stdin).read()
    return json.loads(value)


def emit(obj):
    # JSON escapes keep redirected output lossless on legacy Windows code pages.
    encoding = getattr(sys.stdout, "encoding", None)
    print(json.dumps(obj, ensure_ascii=encoding not in (None, "utf-8", "utf8"), allow_nan=False))


def summarize(report, verified):
    from verification.external import drive_readout
    from verification.manufacturing.fidelity import brief
    from verification.manufacturing.route import PRINT_SCREENS, report_view
    from verification.validation import blockers

    view = report_view(report)
    if view is not report:
        from verification.compiler import checks_status
        from verification.external import categories
        report = view
        report["status"] = checks_status(report["checks"])
        report["categories"] = categories(report)
    issues = blockers(report)
    counts = Counter((c["stage"], c["status"]) for c in report["checks"])
    if issues:
        verdict = "blocked"
    elif report["status"] != "success":
        verdict = "incomplete"
    elif verified:
        verdict = "validated"
    else:
        verdict = "needs_full_verification"
    simulation = report.get("physical_simulation", {"status": "unknown"})
    return dict(
        report=str(Path(report["directory"]) / "report.json"),
        status=report["status"],
        print_ready=False,
        **({"categories": report["categories"]} if "categories" in report else {}),
        physical_simulation=(drive_readout(simulation) if report.get("mechanisms")
                             or simulation.get("protocol") == "adaptive" else simulation),
        **({"mechanisms": report["mechanisms"]} if report.get("mechanisms") else {}),
        automatic_checks=verdict,
        independent_c2=report.get("independent_c2"),
        joint_protocols=report.get("joint_protocols"),
        snap_contact=report.get("snap_contact"),
        fabrication_route=report.get("fabrication_route", {"status":"unknown", "reason":"Incomplete build"}),
        print_review=dict(
            poses=report.get("orientation_comparison", {}),
            plates=[{k: c[k] for k in ("plate", "status", "support_used", "diagnostics", "warnings",
                                        "error", "reason") if k in c}
                    for c in report["checks"] if c["stage"] == "slice"],
            findings=[c for c in report["checks"] if c["stage"] in PRINT_SCREENS
                      and c["status"] not in ("pass", "not_applicable")],
        ),
        scope="Declared automatic checks only. Review unknowns and physical tests separately.",
        cache=report.get("cache"),
        missing=report.get("missing_parts", []),
        checks={f"{s}/{v}": n for (s, v), n in counts.items()},
        c1_booleans=report.get("c1_booleans", {}),
        **brief(report),
        blockers=[
            {
                k: c[k]
                for k in (
                    "stage",
                    "part",
                    "parts",
                    "plate",
                    "floating_parts",
                    "member_min_z_mm",
                    "support_used",
                    "next_action",
                    "joint",
                    "mechanism",
                    "driver",
                    "role",
                    "reason",
                    "error",
                    "diagnostics",
                    "stock_diagnosis",
                    "topology",
                    "location_mm",
                    "required_mm",
                    "no_flat_contact",
                    "missing",
                    "minimum_surface_gap_mm",
                    "bad_bounds_mm",
                    "state",
                )
                if k in c
            }
            for c in issues
        ],
        views=[
            r.get("image", r.get("visual_error"))
            for r in report.get("visual_feedback", [])
        ],
    )


def calculate(op, data):
    from synthesis.parameters import bearing, journal_fit
    from verification.mobility import mobility
    from verification.physics import trial

    if op == "simulate":
        return trial(data)
    return {"fit": journal_fit, "bearing": bearing, "mobility": mobility}[op](**data)


def run(args):
    if args.command == "export-results":
        from generation.artifacts import export_results

        directory = args.run.resolve()
        result = json.loads((directory / "result.json").read_bytes())
        exported = export_results(directory / "session", result.get("evidence", {}), progress=True)
        emit(exported)
        return 2 if exported["errors"] else 0
    if args.command == "slice-fidelity":
        from verification.manufacturing.fidelity import scan_build
        result = scan_build(args.build, inputs=args.inputs)
        emit(result)
        state = result["slicing_fidelity"]["status"]
        return 1 if state == "fail" else 0 if state == "pass" and result["local_cut_quality"]["status"] != "unknown" else 2
    if args.command == "c2-dof":
        from verification.dof import inspect_build
        result = inspect_build(args.build, subdivisions=args.subdivisions)
        emit(result)
        return 1 if result["status"] == "fail" else 0 if result["status"] == "pass" else 2
    if args.command == "joint-catalog":
        from verification.joint_protocols import describe
        emit(describe(args.family))
        return 0
    if args.command == "joint-build":
        from modeling.joint_assets import export_template
        result = export_template(args.family, payload(args.options), args.output)
        emit(result)
        return 1 if result["c2"]["status"] == "fail" else 0
    if args.command == "clearance-coupons":
        from verification.manufacturing.coupons import generate
        result = generate(args.output, slice_a1=args.slice_a1)
        emit(result)
        return 0 if all(c["status"]=="pass" for c in result["checks"]) else 2
    if args.command == "c2-evaluate":
        from verification.external import drive_readout, evaluate
        result = evaluate(args.build, args.output, slicing=args.slice_a1,
                          dynamics=args.dynamics, fine=args.fine, drive_past_s=args.drive_past_s,
                          cycles=args.cycles, bidirectional=args.bidirectional,
                          robustness=args.robustness, inversion=args.inversion, operation=args.operation,
                          holding=args.holding, tolerance=args.tolerance, loaded_hold=args.loaded_hold,
                          offsets_mm=args.offsets_mm, joint_protocols=args.joint_protocols,
                          mechanism_file=args.mechanisms, adaptive=args.adaptive,
                          adaptive_plan=args.adaptive_plan)
        if result.get("mechanisms") or "adaptive" in result:
            # Full per-part geometry and frame traces stay in the output archive.
            view = dict(result, report=str(args.output.resolve() / "report.json"))
            view["mechanism_checks"] = [
                {k: v for k, v in row.items() if k in {"stage", "mechanism", "joint", "driver",
                                                        "status", "reason", "segments", "part_path"}}
                for row in result.get("mechanism_checks", [])
                if row["stage"] in {"coupled", "output_linkage", "mechanism_tracking"}
            ]
            if "dynamics" in view:
                view["dynamics"] = drive_readout(result["dynamics"])
            if "adaptive" in view:
                view["adaptive"] = drive_readout(result["adaptive"])
            emit(view)
            if result.get("mechanism_status") == "fail":
                return 1
        else:
            emit(result)
        if args.joint_protocols:
            state = result["joint_protocols"]["status"]
            if state == "fail":
                return 1
            if state != "conditional":
                return 2
        if result.get("slice", {}).get("status") == "fail":
            return 1
        if result.get("slice", {}).get("status", "pass") != "pass":
            return 2
        if "adaptive" in result and result["adaptive"]["status"] not in ("planned", "sampled"):
            return 2
        if result.get("mechanism_status", "pass") != "pass" and (
            args.dynamics or "adaptive" not in result
        ):
            return 2
        if args.dynamics:
            if result["dynamics"].get("status") == "not_applicable":
                state = result.get("fixed_attachment", {}).get("status")
                if state != "pass":
                    return 1 if state == "fail" else 2
            else:
                from verification.evidence import staged_drive
                alternate = {op["joint"] for op in result.get("operation", {}).get("joints", [])
                             if staged_drive(op, args.cycles)}
                trials = result["dynamics"].get("trials", [])
                required = set(result["dynamics"].get("drive_targets", []))
                if required - {t.get("joint") for t in trials} - alternate:
                    return 2
                if not trials or any(t["outcome"] != "traversed" and t.get("joint") not in alternate
                                     for t in trials):
                    return 2
        # Exit 0 denotes measurement completion only, not robustness or printability.
        if any(result[key].get("status") != "measured"
               for key in ("environment", "tolerance", "operation", "loaded_hold") if key in result):
            return 2
        return 0
    if args.command == "c2-step-range":
        from verification.step_range import audit

        result = audit(args.design, horizon=args.horizon)
        emit(result)
        return 1 if result.get("witness") else 2  # Finite search alone gives no global upper bound.
    if args.command == "serve-step-review":
        from verification.refinement.step_review import serve
        serve(args.directory)
        return 0
    if args.command == "refine-step-stop":
        from verification.refinement.step_refinement import refine

        paths = []
        for filename in args.replay:
            path = json.loads(filename.read_bytes())["path"]
            if any(len(p) != 4 for p in path):
                raise ValueError("Replay vertices must be [degrees, dx, dy, dz] in mm")
            paths.append(path)
        result = refine(args.design, args.output, paths, args.translation_mm, args.tilt_deg, args.selection)
        emit(result)
        return 0 if result["status"] in ("repaired_in_tested_domain", "awaiting_review") else 2
    if args.command in ("c2-audit", "c2-compare"):
        options = dict(
            seeds=args.seeds,
            budget=args.budget,
            attempts=args.attempts,
            tolerance_mm=args.tolerance_mm,
            hard_stops=args.hard_stops,
        )
        if args.command == "c2-compare":
            from verification.comparison import compare

            emit(compare(args.index, args.output, args.workers, **options))
            return 0
        from verification.independent import audit

        result = audit(args.seed_dir, args.build, args.output, **options)
        emit(result)
        return {"fail": 1, "unknown": 2}.get(result["status"], 0)
    if args.command == "benchmark":
        from verification.finite_motion.benchmark import batch

        report = batch(
            args.dataset,
            args.work,
            args.tolerance_mm,
            args.budget,
            args.seed,
            args.baseline,
        )
        emit(report)
        return int(
            bool(
                report["errors"]
                or report["counts"].get("error")
                or report["metric"].get("fail")
            )
        )
    if args.command == "benchmark-build":
        from verification.finite_motion.benchmark import benchmark_build

        emit(
            benchmark_build(args.build, args.output, payload(args.json), args.baseline)
        )
        return 0
    if args.command == "pose-error":
        from verification.finite_motion.pose_error import pose_error

        emit(pose_error(**payload(args.json)))
        return 0
    if args.command in ("bearing", "mobility", "simulate"):
        emit(calculate(args.command, payload(args.json)))
        return 0
    if args.command in (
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
        "preview",
        "gravity",
        "contacts",
    ):
        from verification.analysis import analyze

        result = analyze(args.work.resolve(), args.command, payload(args.json))
        emit(result)
        return {"fail": 1, "unknown": 2}.get(result.get("status"), 0)
    if args.command in ("freeze", "call", "serve", "generate", "review"):
        from generation.session import call, init

        root = args.session.resolve()
        if args.command == "freeze":
            if args.virtual and args.source:
                raise ValueError("Virtual mode takes no prepared input")
            if not args.virtual and not (args.source and args.contract):
                raise ValueError("Provide --source and --contract or --virtual")
            emit(
                init(
                    root,
                    args.source,
                    json.loads(args.contract.read_bytes()) if args.contract else None,
                )
            )
        elif args.command == "review":
            from generation.session import review

            emit(review(root, args.anchor, args.head))
        elif args.command == "call":
            emit(call(root, args.anchor, args.action, payload(args.json)))
        elif args.command == "serve":
            from generation.server import serve

            serve(root, args.anchor)
        else:
            from generation.launch import launch

            result = launch(root, args.anchor, args.prompt, args.image,
                            acceptance=args.acceptance, progress=args.progress)
            evidence = result.get("evidence", {})
            if evidence.get("mode") == "fabrication":
                from generation.artifacts import export_results

                result["exports"] = export_results(root, evidence, progress=args.progress)
            emit(result)
            return result["exit_code"]
        return 0
    if args.command == "fit":
        from synthesis.parameters import journal_fit

        result = journal_fit(**payload(args.json))
        emit(result)
        return 0 if result["feasible"] else 1
    if args.command == "prepare":
        from synthesis.source import ROOT, prepare

        path = Path(args.source)
        if not path.is_file():
            if path.name != args.source or args.source in (".", ".."):
                raise ValueError("Expected a record ID or existing mesh URDF")
            path = (
                ROOT / "data/cache/record_materialization" / args.source / "model.urdf"
            )
        work = args.work.resolve()
        meta = prepare(path, work, motion_spec=args.motion_spec)
        emit(
            dict(
                work=str(work),
                source=str(path.resolve()),
                joints=[j["name"] for j in meta["joints"]],
                source_quality=json.loads((work / "source_quality.json").read_bytes()),
            )
        )
        return 0
    if args.command == "author":
        from modeling.blender import build

        emit(
            build(
                args.out.resolve(),
                args.model.read_text(encoding="utf-8-sig"),
                json.loads(args.spec.read_bytes()),
                "bpy",
            )
        )
        return 0
    w = args.work.resolve()
    if not (w / "source.json").is_file():
        raise ValueError("Expected a prepared fabrication workspace with source.json")
    if args.command == "synthesize":
        from synthesis.analysis import analyze, select, summary

        report = analyze(w)
        emit(
            select(report, args.joint)
            if args.joint
            else report if args.full else summary(report)
        )
        return 0
    if args.command == "preflight":
        from verification.preflight import screen

        if args.output:
            from verification.revalidate import stage

            w = stage(w, args.output.resolve(), repair=True)
        result = screen(w)
        emit(dict(work=str(w), **result))
        return {"pass": 0, "fail": 1, "unknown": 2}[result["status"]]
    if args.command == "query":
        from synthesis.geometry_query import query

        value = payload(args.json)
        if isinstance(value, dict):
            emit(query(w, value))
            return 0
        if not isinstance(value, list) or not value:
            raise ValueError("Expected a query object or a nonempty array")
        failures = 0
        solids = {}
        for index, item in enumerate(value):
            try:
                if not isinstance(item, dict):
                    raise ValueError("Expected an object")
                emit(dict(index=index, result=query(w, item, solids=solids)))
            except (ValueError, TypeError, KeyError, OSError, RuntimeError) as exc:
                failures += 1
                emit(dict(index=index, error=str(exc)))
        return int(bool(failures))
    if args.command == "status":
        report = json.loads((w / "report.json").read_bytes())
        summary = summarize(report, False)
        summary["automatic_checks"] = "historical_only"
        emit(summary)
        return 0
    from verification.validation import evaluate

    full = args.command == "verify"
    report = evaluate(w, full=full, visual=not args.no_views)
    summary = summarize(report, full)
    emit(summary)
    if summary["blockers"]:
        return 1
    return 2 if report["status"] == "incomplete" else 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    a = sub.add_parser("export-results", help="Export a saved experiment locally without starting Codex")
    a.add_argument("run", type=Path, help="Experiment directory containing result.json and session/")
    a = sub.add_parser("slice-fidelity", help="Replay local cut and deposited-path checks without rebuilding")
    a.add_argument("build", type=Path)
    a.add_argument("--inputs", type=Path, help="Frozen original STL directory if the build was moved")
    a = sub.add_parser("c2-dof", help="Inspect motion coordinates of the actual part meshes")
    a.add_argument("build", type=Path)
    a.add_argument("--subdivisions", type=int, default=2)
    a = sub.add_parser("joint-catalog", help="List joint templates, roles and evidence requirements")
    a.add_argument("family", nargs="?")
    a = sub.add_parser("joint-build", help="Export and screen a local joint template in mm")
    a.add_argument("family")
    a.add_argument("--options", default="{}", help="JSON drawing inputs")
    a.add_argument("--output", required=True, type=Path)
    a = sub.add_parser("clearance-coupons", help="Prepare a radial and bridge gap test plate")
    a.add_argument("--output", required=True, type=Path)
    a.add_argument("--slice-a1", action="store_true")
    a = sub.add_parser("c2-evaluate", help="Independent physical checks of a saved build",
                       epilog="Robustness checks are measurements. Completion does not certify printability.")
    a.add_argument("build", type=Path)
    a.add_argument("--output", type=Path, required=True)
    a.add_argument("--slice-a1", action="store_true")
    a.add_argument("--joint-protocols", action="store_true", help="Recheck role geometry and bound observations")
    a.add_argument("--mechanisms", type=Path, metavar="JSON",
                   help="Select closed-loop drivers for existing coupled tests. Add --dynamics for measured tracking.")
    a.add_argument("--dynamics", action="store_true")
    local = a.add_mutually_exclusive_group()
    local.add_argument("--adaptive", action="store_true",
                       help="Probe selected poses with independent local reversals. No full-cycle credit.")
    local.add_argument("--adaptive-plan", action="store_true",
                       help="List selected motion events and starting poses without running local drives")
    a.add_argument("--inversion", action="store_true", help="Free-body retention under gravity reorientation")
    a.add_argument("--holding", action="store_true", help="Drift with and without a sustained load")
    a.add_argument("--operation", action="store_true", help="Operating states, gravity torque and conditional preload from saved plan")
    a.add_argument("--loaded-hold", action="store_true", help="Run --operation plus experimental free-body release with internal screw elasticity")
    a.add_argument("--tolerance", action="store_true", help="Manufacturing sensitivity of sampled clearances")
    a.add_argument("--robustness", action="store_true", help="Run --inversion --holding --tolerance")
    a.add_argument("--offsets-mm", type=float, nargs="+", metavar="MM",
                   help="Positive error magnitudes per surface for tight and loose cases (0.05 0.10 0.15)")
    a.add_argument("--fine", action="store_true", help="Half timestep, extra contact samples")
    a.add_argument("--cycles", type=int, default=1,
                   help="Consecutive complete turns or bounded cycles per start")
    a.add_argument("--bidirectional", action="store_true",
                   help="Drive each feasible starting direction from rest")
    a.add_argument("--drive-past-s", type=float, default=0.,
                   help="Continue the same drive past each bounded target for up to 1 s")
    a = sub.add_parser("c2-step-range", help="Find opening-stop bypasses in a world-X STEP hinge scene")
    a.add_argument("design", type=Path)
    a.add_argument("--horizon", type=float, default=180.)
    a = sub.add_parser("refine-step-stop", help="Check a STEP stop, revise its geometry and independently replay the path")
    a.add_argument("design", type=Path)
    a.add_argument("output", type=Path)
    a.add_argument("--replay", action="append", type=Path, default=[])
    a.add_argument("--translation-mm", type=float, default=.8)
    a.add_argument("--tilt-deg", type=float, default=.5)
    a.add_argument("--selection", choices=("auto","review"), default="auto")
    a = sub.add_parser("serve-step-review", help="Expose a prepared STEP repair comparison over stdio MCP")
    a.add_argument("directory", type=Path)
    a = sub.add_parser(
        "fit", help="Size a cylindrical bore using measured diameter errors"
    )
    a.add_argument(
        "json",
        help="JSON with shaft_mm, gap_mm (radial interval), shaft_error_mm and bore_error_mm (signed diameter intervals), optional max_bore_mm. Use - for stdin.",
    )
    a = sub.add_parser(
        "prepare", help="Prepare a record ID or mesh URDF for joint design"
    )
    a.add_argument("source")
    a.add_argument("--motion-spec", type=Path, help="Joint-local multi-axis ranges in radians and mm")
    a.add_argument("--work", type=Path, required=True)
    a = sub.add_parser(
        "synthesize",
        help="Recompute source C1 analysis in a seed or candidate directory without changing files",
    )
    a.add_argument("work", type=Path)
    details = a.add_mutually_exclusive_group()
    details.add_argument("--joint", help="Full evidence for one movable joint")
    details.add_argument("--full", action="store_true", help="All evidence")
    a = sub.add_parser(
        "preflight", help="Inspect a source and frozen edit region before synthesis"
    )
    a.add_argument("work", type=Path)
    a.add_argument(
        "--output", type=Path, help="Stage bounded seam repairs in a new workspace"
    )
    for command in ("c2-audit", "c2-compare"):
        a = sub.add_parser(command, help="Independent C2 checks on frozen geometry")
        if command == "c2-audit":
            a.add_argument(
                "seed_dir", type=Path, help="Original source, edit region and inputs"
            )
            a.add_argument(
                "build", type=Path, help="Saved build with plan and part STLs"
            )
        else:
            a.add_argument(
                "index", type=Path, help="Archive with one evaluation.json per case"
            )
            a.add_argument("--workers", type=int, default=3)
        a.add_argument("--output", type=Path, required=True)
        a.add_argument("--seeds", nargs="+", type=int, default=[0, 1, 2])
        a.add_argument("--budget", type=int, default=8000)
        a.add_argument("--attempts", type=int, default=180)
        a.add_argument("--tolerance-mm", type=float,
                       help="Explicit task limit for off-path deviation. Default is measurement only.")
        a.add_argument("--hard-stops", action="store_true")
    a = sub.add_parser(
        "benchmark",
        help="Check local Articraft URDF archives without generating models",
    )
    a.add_argument("dataset", type=Path)
    a.add_argument("--work", type=Path, required=True)
    a.add_argument("--tolerance-mm", type=float,
                   help="Explicit task limit for off-path deviation. Default is measurement only.")
    a.add_argument("--budget", type=int, default=16000)
    a.add_argument("--seed", type=int, default=0)
    a.add_argument(
        "--baseline",
        action="store_true",
        help="Also run the more expensive legacy 54 probes",
    )
    a = sub.add_parser(
        "benchmark-build", help="Search and replay a saved build without modifying it"
    )
    a.add_argument("build", type=Path)
    a.add_argument("json")
    a.add_argument("--output", type=Path, required=True)
    a.add_argument("--baseline", action="store_true")
    a = sub.add_parser("pose-error", help="Single-pose common-angle numerical error")
    a.add_argument("json")
    a = sub.add_parser("author", help="Build a native bpy model in the isolated worker")
    a.add_argument("model", type=Path)
    a.add_argument("spec", type=Path)
    a.add_argument("--out", type=Path, required=True)
    for name, desc in (
        ("query", "Probe geometry or render views"),
        ("status", "Read historical report only"),
        ("compile", "Incremental fabrication checks"),
        ("verify", "Uncached final checks"),
    ):
        a = sub.add_parser(name, help=desc)
        a.add_argument("work", type=Path)
        if name == "query":
            a.add_argument(
                "json", help="JSON object, array for JSONL batch output, or - for stdin"
            )
        if name in ("compile", "verify"):
            a.add_argument(
                "--no-views", action="store_true", help="Skip diagnostic images"
            )
    for name, desc in dict(
        contacts="Extract planar contact constraints",
        gravity="Static gravity loads from assembled meshes",
        bearing="Rank two-guide dimensions",
        mobility="Test a supplied contact cone",
        simulate="Run explicit MuJoCo contact proxies",
        coupled="Check simultaneous joint paths",
        play="Search for off-axis motion",
        search="Search reachable multi-segment hinge deviations",
        coverage="Check a reachable traversal with bounded tracking error",
        bound="Enclose reachable hinge motion with validated material balls",
        physical="Evaluate coverage, play, and independent connector retention",
        retention_path="Check passive operational retention. Use physical for cyclic trials",
        disassembly="Probe deliberate connector removal independently of retention",
        locality="Check whether a verified violating path survives bounded local edits",
        replay="Recheck a relative path on the current assembly",
        order="Search assembly sequences",
        preview="Offline articulated WebGL viewer",
    ).items():
        a = sub.add_parser(name, help=desc)
        if name in (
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
            "preview",
            "gravity",
            "contacts",
        ):
            a.add_argument("work", type=Path)
        a.add_argument("json", nargs="?", default="{}")
    a = sub.add_parser("freeze", help="Host creates a new anchored experiment")
    a.add_argument("session", type=Path)
    a.add_argument("--source", type=Path)
    a.add_argument("--contract", type=Path)
    a.add_argument("--virtual", action="store_true")
    for name in ("call", "serve", "generate", "review"):
        a = sub.add_parser(
            name,
            help={
                "review": "Check session hashes and current verification",
                "call": "Local generation action",
                "serve": "Run restricted MCP server",
                "generate": "Run Codex CLI with restricted tools (uses your account)",
            }[name],
        )
        a.add_argument("session", type=Path)
        a.add_argument("anchor")
        if name == "review":
            a.add_argument("--head")
        if name == "call":
            a.add_argument("action")
            a.add_argument("json", nargs="?", default="{}")
        if name == "generate":
            a.add_argument("--progress", action="store_true",
                           help="Show live agent updates, tool calls and build stages on stderr")
            a.add_argument("--acceptance", choices=("fabrication", "joint-function"),
                           help="Physical sessions default to joint-function. Use fabrication for strict checks.")
            a.add_argument("prompt")
            a.add_argument("--image", type=Path)
    try:
        return run(parser.parse_args(argv))
    except (OSError, ValueError, TypeError, RuntimeError, KeyError, ImportError) as exc:
        emit(dict(error=str(exc)))
        return 1
