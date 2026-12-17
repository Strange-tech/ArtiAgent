"""Shared CLI and generation operations."""

import json
from pathlib import Path
from uuid import uuid4

from . import explore
from .connector_retention import disassembly, retention
from .finite_motion.physical import physical
from .incremental import revision
from .motion_coverage import coverage
from .unintended_motion import bound, enclose_searches, replay_path, search

FINITE = dict(
    search=search,
    coverage=coverage,
    bound=bound,
    physical=physical,
    retention_path=retention,
    disassembly=disassembly,
)


def finite(op, meshes, plan, source, args):
    if op in ("retention_path", "disassembly") and "operating" in args:
        raise ValueError("Use physical to generate and check operating prefixes")
    return FINITE[op](meshes, plan, source, **args)


from .solids import load_volume


def read(p):
    return json.loads(p.read_bytes())


def current(w):
    report = read(w / "report.json")
    d = Path(report["directory"]).resolve()
    if d.parent != w.resolve() / "runs" or report.get("input_revision") != revision(w):
        raise ValueError("Stale or foreign report. Recompile.")
    plan = read(d / "plan.json")
    if report.get("missing_parts") or set(plan["parts"]) != {
        r["part"] for r in report["renders"]
    }:
        raise ValueError("Complete rendered assembly required")
    return (
        {n: load_volume(d / (n + ".stl"))[0] for n in plan["parts"]},
        plan,
        read(d / "source.json"),
    )


def analyze(w, op, args):
    meshes, plan, source = current(w)
    if op in FINITE:
        return finite(op, meshes, plan, source, args)
    if op == "locality":
        from .finite_motion.locality import locality

        return locality(meshes, plan, source, **args)
    if op == "replay":
        return replay_path(meshes, plan, source, **args)
    if op == "contacts":
        from .contact import contacts

        return contacts(meshes, plan, source, **args)
    if op == "order":
        return explore.order(meshes, plan, **args)
    if op == "preview":
        from modeling.visualization import html

        path = w / "views" / ("assembly-" + uuid4().hex[:10] + ".html")
        path.parent.mkdir(exist_ok=True)
        path.write_text(html(meshes, plan, source), encoding="utf-8")
        return dict(view=str(path), revision=revision(w))
    if op not in ("play", "coupled", "gravity"):
        raise ValueError("Unknown analysis")
    return getattr(explore, op)(meshes, plan, source, **args)


def required(meshes, plan, source, contract, *, progress=None, completed=()):
    rows = []
    for idx, item in enumerate(contract.get("tests", [])):
        op = item["op"]
        if op == "coupled" and idx in completed:
            continue  # Already evaluated on this build as the prescribed motion.
        if progress:
            joint = item.get("args", {}).get("joint")
            progress(f"required/{op}" + (f"/{joint}" if joint else ""))
        if op not in ("play", "coupled") and op not in FINITE:
            raise ValueError("Unsupported required test")
        try:
            rows.append(
                finite(op, meshes, plan, source, item["args"])
                if op in FINITE
                else getattr(explore, op)(meshes, plan, source, **item["args"])
            )
        except (ValueError, KeyError, TypeError, RuntimeError) as e:
            rows.append(
                dict(
                    stage=op,
                    status="unknown" if op in FINITE else "fail",
                    error=str(e),
                )
            )
    if contract.get("growth"):
        enclose_searches(rows, meshes, plan, source, progress)
    return rows
