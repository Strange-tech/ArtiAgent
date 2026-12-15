"""Read, extract and replay motion-range evidence without editing a candidate."""

import math

import numpy as np

from .finite_motion.multi_paths import MultiScene
from .finite_motion.paths import edge
from .finite_motion.search import group
from .incremental import key
from .solids import unit


def rows(report, stage):
    return [r for r in report.get("checks", []) if r["stage"] == stage]


def passed(report, stage):
    items = rows(report, stage)
    return bool(items) and all(r["status"] == "pass" for r in items)


def travel(report):
    probes = report.get("draft_detours", {})
    result = {}
    for row in rows(report, "motion_range"):
        name = row["joint"]
        result[name] = dict(
            row, escape=dict(row.get("escape") or probes.get(name) or {})
        )
    for path in report.get("refinement", {}).get("prior_paths", []):
        if path["status"] != "clear" or path["joint"] not in result:
            continue
        row = result[path["joint"]]
        side = path["side"]
        row.setdefault("surviving", {})[side] = path
    return result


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
        if r.get("mechanism") or r.get("mode") != "bounded" or r.get("coverage") != "pass":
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
