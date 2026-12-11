"""Reuse C2's path representation and replay kernel across changes of hardware."""

import json
import math
from pathlib import Path

import numpy as np

from verification.finite_motion.multi_paths import MultiScene
from verification.finite_motion.paths import edge
from verification.finite_motion.search import group
from verification.incremental import key, digest
from verification.solids import unit
from .priority import advice, decision, passed, travel


def witnesses(report, source):
    """Short, reachable counterexamples just outside a limit, plus coupled detours."""
    specs = {j["name"]: j for j in source["joints"]}
    for name, row in travel(report).items():
        if row.get("coverage") != "pass" or row.get("mode") != "bounded":
            continue
        j = specs[name]
        slide = j["type"] == "prismatic"
        axis = unit(j["axis"])
        zero = np.zeros(3)
        for sign, side in ((-1, "lower"), (1, "upper")):
            end = row.get(side) or {}
            esc = (row.get("escape") or {}).get(side) or {}
            if esc.get("status") == "fail" and esc.get("path"):
                yield dict(joint=name, side=side, kind="detour", path=esc["path"])
            if end.get("status") != "fail" or not end.get("replay"):
                continue
            tol = end["tolerance"]
            step = min(end["clear_extra"] - tol, 0.25 if slide else math.radians(1))
            if step <= 0:
                continue
            q = end["limit"] + sign * (tol + step)
            move = edge(zero, axis * q) if slide else edge(axis * q, zero)
            yield dict(joint=name, side=side, kind="axial", path=[dict(child=move)])


def replay(meshes, plan, source, records):
    """Replay in the new child subtree. Never transfer a free connector by name."""
    specs = {j["name"]: j for j in source["joints"]}
    scenes = {}
    seen = set()
    results = []
    for witness in records:
        token = key(witness)
        if token in seen:
            continue
        seen.add(token)
        name = witness["joint"]
        row = dict(
            id=token[:12],
            joint=name,
            side=witness["side"],
            kind=witness["kind"],
            path=witness["path"],
        )
        try:
            if name not in scenes:
                j = specs[name]
                moving = group(plan, source, j, None)
                scenes[name] = MultiScene(meshes, moving, j["origin_mm"], 0)
            checked = scenes[name].recheck(witness["path"])
            row.update(
                {
                    k: v
                    for k, v in checked.items()
                    if k in ("status", "parts", "segment", "fraction")
                }
            )
        except (KeyError, ValueError, RuntimeError, ArithmeticError) as exc:
            row.update(status="unknown", reason=str(exc))
        results.append(row)
    return results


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


def detours(report, assembly, budget=24):
    """Use C2 on promising nominal stops before spending the final verify.

    Keep these exploratory witnesses separate from the unmodified C2 rows.
    """
    from verification.range_escape import search_escape
    from verification.solids import SurfaceDistances, solid

    if assembly is None or not passed(report, "geometry"):
        return {}
    meshes, plan, source = assembly
    result = {}
    bodies = None
    for j in source["joints"]:
        r = travel(report).get(j["name"], {})
        if r.get("mode") != "bounded" or r.get("coverage") != "pass":
            continue
        if all((r.get(s) or {}).get("status") == "fail" for s in ("lower", "upper")):
            continue
        if bodies is None:
            bodies = {n: solid(m) for n, m in meshes.items()}
        result[j["name"]] = search_escape(
            meshes,
            plan["parts"],
            source,
            bodies,
            SurfaceDistances(),
            j,
            r,
            budget=budget,
        )
    return result
