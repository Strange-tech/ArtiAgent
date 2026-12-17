"""Publish presentation files and print plates outside the audited build tree."""

import json
import os
import re
import shutil
import sys
import tempfile
from functools import partial
from pathlib import Path

from .session import audit, digest, read, revision, tree, work


def _current_build(session, evidence):
    """Resolve an existing archive without re-running or re-certifying old SDK code."""
    if not evidence.get("audit_head") or audit(session) != evidence["audit_head"]:
        raise ValueError("Session audit does not match this result")
    candidate = work(session)
    if candidate.resolve() != candidate:
        raise ValueError("Invalid candidate directory")
    record = None
    with (session / "audit.jsonl").open(encoding="utf-8") as f:
        for line in f:
            event = json.loads(line)
            if (event["op"] in ("compile", "verify")
                    and event.get("result", {}).get("candidate") == candidate.name):
                record = event["result"]
    if not record or revision(candidate) != record["revision"]:
        raise ValueError("No compiled model matches the current design")
    report = Path(record["report"])
    build = candidate / "runs" / report.parent.name
    if (not build.name.startswith("build-") or build.resolve() != build
            or report.name != "report.json" or report.parent.parent.parent.name != candidate.name):
        raise ValueError("Invalid build path")
    if evidence.get("current_verification") and evidence["report_sha256"] != record["report_sha256"]:
        raise ValueError("Verified report differs from the selected build")
    if (tree(build) != record["build_sha256"]
            or digest((build / "report.json").read_bytes()) != record["report_sha256"]):
        raise ValueError("Archived build differs from the audited model")
    return build


def _gallery(build, evidence, output):
    from verification.witness_view import gallery as render_gallery

    gallery = build / "independent"
    if not gallery.is_dir():
        # A compile-only candidate can have a separate post-generation C2 audit.
        session = build.parents[2]
        name = Path(evidence.get("independent_c2", {}).get("directory", "")).name
        gallery = session / name
        if (not name.startswith("independent-") or gallery.resolve() != gallery
                or Path(read(gallery / "preflight.json")["build"]).resolve() != build):
            raise ValueError("No independent C2 gallery for this build")
    if gallery.resolve() != gallery:
        raise ValueError("Unexpected C2 gallery path")
    render_gallery(gallery, standalone=output, build=build)


def _plate_exports(build, skipped):
    """Copy only named plates and successful slice outputs from this build."""
    checks = read(build / "report.json").get("checks", [])
    layout = next((row for row in checks if row.get("stage") == "plate_layout"), {})
    slices = {row.get("plate"): row for row in checks if row.get("stage") == "slice"}
    for plate in layout.get("plates", []):
        name = plate.get("file", "")
        if not isinstance(name, str) or not re.fullmatch(r"plate-[0-9]{2,}\.3mf", name):
            skipped["plate_layout"] = "Unexpected print plate filename"
            continue
        yield name, partial(shutil.copyfile, build / "print" / name)
        key = Path(name).stem
        sliced = key + ".sliced.3mf"
        row = slices.get(key, slices.get(None, {}))
        # A failed slicer can leave a partial archive with the expected name.
        if row.get("status") == "pass" and row.get("plate") == key and row.get("file") == sliced:
            yield sliced, partial(shutil.copyfile, build / "print" / sliced)
        else:
            skipped[sliced] = row.get("reason") or row.get("error") or "No successful slice for this plate"


def _publish(build, evidence, dest, progress):
    from modeling import blender, presentation, visualization
    from modeling.sandbox import IDENT
    from synthesis.mechanism_contract import resolve_mechanisms
    from verification.finite_motion.benchmark import load_build

    names = read(build / "plan.json")["parts"]
    if not names or not all(IDENT.fullmatch(name) for name in names):
        raise ValueError("Expected named assembly parts")
    meshes, plan, source = load_build(build)
    results = dict(directory=str(dest), build=build.name, files={}, preserved=[], skipped={}, errors={})
    colors = presentation.COLORS

    def preview(path):
        groups = resolve_mechanisms(source, read(build / "constraints.json"))
        page = visualization.html(meshes, plan, source, mechanisms=groups, colors=colors)
        path.write_text(page, encoding="utf-8")

    def video(path):
        from verification.physics.replay_video import write_video

        if not (build / "dynamics/trials.json").is_file():
            raise ValueError("No recorded MuJoCo trials for this build")
        results["simulation"] = write_video(build, path)

    jobs = {
        "model.blend": lambda p: blender.assembly_scene(p.parent, meshes, colors),
        "preview.html": preview,
        "assembly.png": lambda p: presentation.still(meshes, p),
        "exploded.png": lambda p: presentation.still(meshes, p, exploded=True),
        "verification.html": lambda p: _gallery(build, evidence, p),
        "simulation.mp4": video,
    }
    jobs.update(_plate_exports(build, results["skipped"]))
    if progress:
        for name, reason in results["skipped"].items():
            print(f"[跳过导出] {name} · {reason}", file=sys.stderr, flush=True)
    dest.mkdir(parents=True, exist_ok=True)
    for name, render in jobs.items():
        path = dest / name
        if os.path.lexists(path):
            results["preserved"].append(name)
            if progress:
                print(f"[保留现有文件] {name}", file=sys.stderr, flush=True)
            continue
        if progress:
            print(f"[导出] {name}", file=sys.stderr, flush=True)
        try:
            with tempfile.TemporaryDirectory(dir=dest, prefix=".export-") as folder:
                temp = Path(folder) / name
                render(temp)
                if not temp.stat().st_size:
                    raise ValueError("Empty export")
                # Publish only complete files. Do not replace edits made during a long export.
                if os.name == "nt":
                    temp.rename(path)
                else:
                    os.link(temp, path)
                results["files"][name] = str(path)
        except Exception as exc:
            results["errors"][name] = str(exc)
            if progress:
                print(f"[导出警告] {name} · {exc}", file=sys.stderr, flush=True)
    return results


def export_results(session, evidence, *, progress=False):
    """Keep presentation failures separate from the experiment's exit code and evidence."""
    session = Path(session).resolve()
    dest = session.parent if session.name == "session" else session / "exports"
    try:
        if dest.resolve() != dest:
            raise ValueError("Unexpected export directory")
        build = _current_build(session, evidence)
        return _publish(build, evidence, dest, progress)
    except Exception as exc:
        if progress:
            print(f"[导出警告] {exc}", file=sys.stderr, flush=True)
        return dict(directory=str(dest), files={}, errors={"build": str(exc)})
