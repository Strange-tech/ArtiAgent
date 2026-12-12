"""Host-side comparisons of consecutive physical recipes. No change to pass criteria."""

import json
from pathlib import Path

import numpy as np
import trimesh

from verification.analysis import current, read
from verification.finite_motion.paths import edge
from verification.finite_motion.search import replay_path
from verification.incremental import digest, key

from ..shape_preservation import measure

STAGES = (
    "geometry",
    "assembly",
    "interface",
    "motion",
    "fixed_joint",
    "thread_pull",
    "preservation",
    "source_preflight",
)


def searches(report):
    return {
        x["joint"]: x
        for x in report["checks"]
        if x["stage"] == "search" and "contract" in x
    }


def gates(before, report, old, plan):
    def rows(r, stage):
        return [x for x in r["checks"] if x["stage"] == stage]

    def pairs(p):
        return {
            (tuple(sorted(x["parts"])), tuple(x["gap_mm"])) for x in p["interfaces"]
        }

    from .priority import protected_losses

    bad = protected_losses(before, report)
    for stage in STAGES:
        prev, now = rows(before, stage), rows(report, stage)
        if len(now) < len(prev) or any(x["status"] != "pass" for x in now):
            bad.append(stage)
    if (
        not rows(report, "geometry")
        or not rows(report, "motion")
        or report.get("missing_parts")
    ):
        bad.append("incomplete")
    if any(plan["parts"].get(k) != v for k, v in old["parts"].items()) or old.get(
        "fused"
    ) != plan.get("fused"):
        bad.append("ownership")
    if not pairs(old) <= pairs(plan):
        bad.append("interfaces_removed")
    if {x["joint"] for x in rows(before, "motion")} != {
        x["joint"] for x in rows(report, "motion")
    }:
        bad.append("motion_set")
    a, b = searches(before), searches(report)
    if set(a) != set(b) or any(a[k]["contract"] != b[k]["contract"] for k in a):
        bad.append("measurement")
    for j, v in a.items():
        if (
            v.get("fixed_group_bracket", {}).get("upper_mm") is not None
            and b.get(j, {}).get("fixed_group_bracket", {}).get("upper_mm") is None
        ):
            bad.append("lost_bound:" + j)
    return bad


def consider(root, w, c, snapshot, /, joint, family, rationale):
    if not all(
        isinstance(x, str) and 0 < len(x.strip()) <= 1800 for x in (family, rationale)
    ):
        raise ValueError("State family and rationale in plain text")
    box = c["edit_region"]["boxes_mm"][c["growth"][joint]["box"]]
    m, p, s = current(w)
    report = read(w / "report.json")
    ev = [json.loads(x) for x in (root / "audit.jsonl").read_text().splitlines()]
    builds = [
        e["result"] for e in ev if e["op"] in ("compile", "verify") and "result" in e
    ]

    def audited(b):
        path = Path(b["report"])
        if digest(path.read_bytes()) != b["report_sha256"]:
            raise ValueError("Historical report changed")
        return read(path)

    if not builds or not any(
        b["report_sha256"] == digest((w / "report.json").read_bytes()) for b in builds
    ):
        raise ValueError("Compile before comparing")
    first = audited(builds[0])
    old = read(Path(first["directory"]) / "plan.json")
    bad = gates(first, report, old, p)
    row = searches(report)[joint]
    contract = row["contract"]
    args = {
        k: contract[k]
        for k in ("joint", "moving", "landmarks_mm", "tolerance_mm", "allowed_rad")
    }
    # A virtual landmark that was cut away cannot substantiate a physical comparison.
    surfaces = np.concatenate([m[name].triangles for name in args["moving"]])
    distance = max(
        float(
            np.linalg.norm(
                trimesh.triangles.closest_point(
                    surfaces, np.broadcast_to(q, (len(surfaces), 3))
                )
                - q,
                axis=1,
            ).min()
        )
        for q in np.asarray(args["landmarks_mm"])
    )
    if distance > 0.01:
        bad.append("landmark_surface")
    paths = {}
    for e in ev:
        result = e.get("result", {})
        if e["op"] in ("compile", "verify") and "report" in result:
            x = searches(audited(result)).get(joint, {})
            if (
                contract["tolerance_mm"] is not None
                and x.get("witness")
                and x.get("lower_bound_mm", 0) > contract["tolerance_mm"]
            ):
                path = x["witness"]["path"]
                paths[key(path)] = path
        if (
            e["op"] == "expand_region"
            and result.get("grant", {})
            and result["grant"]["joint"] == joint
        ):
            path = result["evidence"]["path"]
            paths[key(path)] = path

    def replay(path, kw):
        q = replay_path(m, p, s, path=path, **kw)
        return dict(status=q["status"], lower_mm=q.get("error", {}).get("lower_mm"))

    previous = {k[:12]: replay(v, args) for k, v in paths.items()}
    strict = {}
    lo, hi = contract["required_rad"]
    if hi - lo < 2 * np.pi - 1e-7:
        for angle in [lo - 0.003, lo - 0.03, hi + 0.003, hi + 0.03]:
            path = [edge(np.array(contract["axis"]) * angle, [0, 0, 0])]
            strict[str(round(angle, 9))] = replay(
                path, dict(args, allowed_rad=[lo, hi])
            )
    from .guidance import history as builds_history

    for _, prior in builds_history(root):
        from .priority import protected_losses

        bad.extend(protected_losses(prior, report))
    bad = sorted(set(bad))
    history = [
        e["result"]["current"]
        for e in ev
        if e["op"] == "compare_design"
        and e.get("result", {}).get("current", {}).get("joint") == joint
    ]
    if history:
        for k, x in history[0]["endpoints"].items():
            if x["status"] == "blocked" and strict[k]["status"] != "blocked":
                bad.append("lost_stop:" + k)
    proof = row.get("fixed_group_bracket", {})
    upper = proof.get("enclosure", {}).get("global_upper_mm")
    lower = max(
        [row.get("lower_bound_mm") or 0]
        + [v["lower_mm"] or 0 for v in previous.values() if v["status"] == "clear"]
    )
    tol = contract["tolerance_mm"]
    if upper is not None and lower > upper:
        bad.append("bound_conflict")
    state = hard = "unresolved"
    if tol is None:
        if row.get("witness") or upper is not None:
            state = "measured"
    else:
        if lower > tol:
            state = "violated"
        elif proof.get("status") == "pass" and upper is not None and upper <= tol:
            state = "bounded"
        if any(
            v["status"] == "clear" and (v["lower_mm"] or 0) > tol
            for v in strict.values()
        ):
            hard = "violated"
    a = measure(w, m, s, joint, box)
    from verification.finite_motion.tolerance import sensitivity

    item = dict(
        sensitivity=sensitivity(contract, lower, upper, levels=(tol,)) if tol is not None else None,
        snapshot=snapshot,
        joint=joint,
        family=family,
        rationale=rationale,
        report_sha256=digest((w / "report.json").read_bytes()),
        regressions=bad,
        landmark_surface_distance_mm=distance,
        off_axis=state,
        lower_mm=lower,
        upper_mm=upper,
        hard_arc=hard if strict else state,
        endpoints=strict,
        prior_paths=previous,
        appearance={
            k: a[k]
            for k in ("visible_change_pct", "mean_silhouette_xor_mm2", "edited_cm3")
        },
    )
    return dict(
        current=item,
        appearance_detail=a,
        ranking=rank(history + [item]),
        scope="Screening only. Compare like evidence tiers. Recheck old and newly found paths on finalists. Endpoint probes cannot establish hard-arc success. Inspect full reports for manufacturing and retention.",
    )


def rank(items):
    """Keep tradeoffs. Compare enclosure quality separately from search-only evidence.

    A frontier of measured objectives does not establish dominance of physical motion.
    In particular, lower bounds are diagnostic and cannot prove improvement.
    """
    latest = {v["snapshot"]: v for v in items}

    def cohort(v):
        return ("upper" if v["upper_mm"] is not None else "search_only", v["hard_arc"])

    def objectives(v):
        a = v["appearance"]
        motion = v["upper_mm"] if v["upper_mm"] is not None else v["lower_mm"]
        return np.array(
            [
                motion,
                a["visible_change_pct"],
                a["mean_silhouette_xor_mm2"],
                a["edited_cm3"],
            ]
        )

    def dominates(x, y):
        a, b = objectives(x), objectives(y)
        return bool(np.all(a <= b) and np.any(a < b))

    result = []
    for v in latest.values():
        eligible = not v["regressions"]
        frontier = eligible and not any(
            not x["regressions"] and cohort(x) == cohort(v) and dominates(x, v)
            for x in latest.values()
        )
        result.append(
            dict(
                **{
                    k: v[k]
                    for k in (
                        "snapshot",
                        "family",
                        "regressions",
                        "off_axis",
                        "hard_arc",
                        "lower_mm",
                        "upper_mm",
                        "appearance",
                    )
                },
                motion_evidence=cohort(v)[0],
                observed_frontier=frontier,
            )
        )
    return sorted(
        result,
        key=lambda r: (
            bool(r["regressions"]),
            not r["observed_frontier"],
            r["appearance"]["visible_change_pct"],
        ),
    )
