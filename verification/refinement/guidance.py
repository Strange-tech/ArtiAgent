"""Compare verified paths across revisions and suggest edits to the agent."""

import json
from pathlib import Path

from ..incremental import digest
from ..range_witnesses import passed, replay, witnesses
from .priority import advice, decision


def history(root):
    """Load immutable per-build reports, including individual grid trials."""
    log = root / "audit.jsonl"
    if not log.exists():
        return
    for line in log.read_text().splitlines():
        event = json.loads(line)
        if event["op"] not in ("compile", "verify", "optimize", "repair"):
            continue
        result = event.get("result", {})
        for item, snap in zip(
            result.get("trials", [result]), event.get("snapshots", [])
        ):
            if "report" not in item:
                continue
            p = Path(item["report"])
            raw = p.read_bytes()
            if digest(raw) != item["report_sha256"]:
                raise ValueError("Archived build changed")
            yield snap["snapshot"], json.loads(raw)


def feedback(root, report, current):
    old = list(history(root))
    out = dict(
        tasks=[],
        prior_paths=[],
        comparison=[],
        scope="Draft advice. A blocked replay excludes one path only. Inspect visible tradeoffs, select an earlier snapshot if needed and verify independently.",
    )
    if current is not None and passed(report, "geometry"):
        meshes, plan, source = current
        paths = [w for _, r in old for w in witnesses(r, source)]
        out["prior_paths"] = replay(meshes, plan, source, paths)
        from .assembly_feedback import diagnose

        try:
            installation = diagnose(report, meshes, plan)
        except (ValueError, RuntimeError, ArithmeticError, KeyError) as exc:
            installation = dict(state="unknown", reason=str(exc))
        if installation is not None:
            out["installation"] = installation
    report = dict(report, refinement=out)
    out["tasks"] = advice(report)
    incumbent = None
    for snap, previous in old:
        if incumbent is None or decision(incumbent[1], previous)["choice"] == "advance":
            incumbent = (snap, previous)
        out["comparison"].append(dict(snapshot=snap, **decision(previous, report)))
    if incumbent:
        out["compare_to_saved"] = dict(
            snapshot=incumbent[0], **decision(incumbent[1], report)
        )
    return out
