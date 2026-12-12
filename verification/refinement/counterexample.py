"""Audited counterexample-guided local trials. Each trial consumes one compile."""

import json
from collections import Counter

from .constraint_analysis import apply_box, patches, relief, variants
from modeling.export import save
from synthesis.parameters import stock_allowance
from verification.analysis import current, read
from verification.finite_motion.coverage import coverage
from verification.finite_motion.paths import recheck
from verification.finite_motion.search import search
from verification.fixed import groups
from verification.incremental import key
from verification.preflight import link_boxes


def rows(report, joint):
    for row in report["checks"]:
        if row.get("joint") == joint:
            yield row


def probe(report, joint):
    for row in rows(report, joint):
        if row["stage"] == "search" and "contract" in row:
            return row
        if row["stage"] == "physical" and "search" in row:
            return row["search"]
    raise ValueError(
        "Compile a complete frozen search or physical test for this joint first"
    )


def operating_cases(report):
    """Re-evaluate the same inputs on each rebuilt design. Never force the old screw motion."""
    result = {}
    for row in report["checks"]:
        entries = (
            [row]
            if row["stage"] == "retention_path"
            else row.get("retention", [])
            if row["stage"] == "physical"
            else []
        )
        for item in entries:
            for category, trials in (
                ("dwell", item.get("gravity_trials", [])),
                ("cycle", item.get("cycles", {}).get("trials", [])),
                ("stationary_control", item.get("cycles", {}).get("controls", [])),
            ):
                for t in trials:
                    ident = key(
                        [
                            row.get("joint"),
                            item["part"],
                            item["criteria"],
                            item["operation_profile"],
                            category,
                            t["gravity_m_s2"],
                        ]
                    )
                    if category != "dwell":
                        state = t["outcome"]
                    elif t["status"] == "fail":
                        state = "violation"
                    elif t.get("check", {}).get("status") == "blocked":
                        state = "free_fall_interrupted"
                    else:
                        state = t.get("reason", "unresolved")
                    result[ident] = dict(
                        part=item["part"],
                        operation=category,
                        gravity_m_s2=t["gravity_m_s2"],
                        state=state,
                    )
    return result


def operation_regression(before, after):
    for k, case in before.items():
        if k not in after:
            return True
        a, b = case["state"], after[k]["state"]
        if b == a:
            continue
        if b in (
            "violation",
            "candidate_loss",
            "inconclusive",
            "distance_budget",
            "contact_or_unresolved_before_loss",
            "invalid_rest",
        ):
            return True
    return False


def retention_edits(meshes, plan, report, joint, c, target, boxes, wall, margin, limit):
    proposals = []
    evidence = []
    for row in rows(report, joint):
        if row["stage"] != "physical":
            continue
        for item in row.get("retention", []):
            for t in item.get("cycles", {}).get("trials", []):
                if t.get("first_crossing"):
                    evidence.append(
                        dict(
                            part=item["part"],
                            operation="cycle",
                            gravity_m_s2=t["gravity_m_s2"],
                            first_crossing=t["first_crossing"],
                            action="Recheck contact transfer and resolution before proposing a barrier.",
                        )
                    )
            for t in item.get("gravity_trials", []):
                if t["status"] != "fail":
                    continue
                detail = dict(
                    part=item["part"],
                    operation="held_at_rest",
                    gravity_m_s2=t["gravity_m_s2"],
                    loss=t["loss"],
                    first_boundary_mm=t["first_boundary_mm"],
                )
                evidence.append(detail)
                if (
                    target in c["moving"]
                    or target == item["part"]
                    or not t["first_boundary_mm"]
                ):
                    continue
                import math

                fraction = t["first_boundary_mm"] / math.dist(
                    t["path"][0]["shift_mm"], [0, 0, 0]
                )
                prefix = dict(
                    path=t["path"], crossing=dict(first_observed=dict(time=fraction))
                )
                trial = patches(
                    meshes,
                    plan,
                    dict(status="fail", contract=c, witness=prefix),
                    target,
                    boxes,
                    wall,
                    margin,
                    limit,
                    escape=dict(part=item["part"], prefix=prefix),
                )
                detail["rejected"] = trial["rejected"]
                for edit in trial["proposals"]:
                    proposals.append(dict(edit, operation=detail))
    return proposals, evidence


def guard(report):
    """Keep per-part and per-interface evidence, including partial failures."""
    result = Counter()
    for row in report["checks"]:
        label = key(
            [
                row.get(k)
                for k in ("stage", "joint", "part", "parts", "link", "receiver")
            ]
        )
        result[label, "fail"] += int(row["status"] == "fail")
        result[label, "not_pass"] += int(row["status"] != "pass")
        if row["stage"] == "physical" and "coverage" in row:
            for item in row.get("retention", []):
                result[label, "connector", item["part"], "fail"] += int(
                    item["status"] == "fail"
                )
                result[label, "connector", item["part"], "not_pass"] += int(
                    item["status"] != "pass"
                )
            for k, state in [
                ("coverage", row["coverage"]["status"]),
                ("retention", row["retention_status"]),
                ("play", row.get("system_play", "unknown")),
            ]:
                result[label, k, "fail"] += int(state == "fail")
                result[label, k, "not_pass"] += int(state != "pass")
    return result


def fresh_probe(meshes, plan, src, c, seed):
    args = {
        k: c[k]
        for k in (
            "joint",
            "moving",
            "landmarks_mm",
            "tolerance_mm",
            "allowed_rad",
            "required_rad",
            "tracking_mm",
            "budget",
            "attempts",
            "guided",
        )
    }
    args["seed"] = seed
    return search(meshes, plan, src, **args)


def memory(root, joint):
    folder = root / "counterexamples" / key(joint)
    return folder, [read(p) for p in sorted(folder.glob("*.json"))]


def remember(folder, records, probe):
    if probe.get("status") != "fail" or not probe.get("witness"):
        return
    c = probe["contract"]
    for w in (probe["witness"], probe.get("first_failure")):
        if not w:
            continue
        record = dict(
            path=w["path"],
            moving=c["moving"],
            origin_mm=c["origin_mm"],
            landmarks_mm=c["landmarks_mm"],
            allowed_rad=c["allowed_rad"],
            lower_mm=w["error"]["lower_mm"],
        )
        if record not in records:
            folder.mkdir(parents=True, exist_ok=True)
            save(folder / (key(record) + ".json"), record)
            records.append(record)


def replay_all(meshes, c, records):
    out = []
    for record in records:
        if any(
            record[k] != c[k]
            for k in ("moving", "origin_mm", "landmarks_mm", "allowed_rad")
        ):
            out.append(dict(status="unknown", reason="changed_correspondence"))
            continue
        check = recheck(meshes, c["moving"], c["origin_mm"], record["path"])
        out.append(
            dict(check, path_hash=key(record["path"]), lower_mm=record["lower_mm"])
        )
    return out


def describe(meshes, plan, src, report, joint, target, contract, limit, region):
    p = probe(report, joint)
    c = p["contract"]
    margin = contract["gap_mm"][0]
    wall = stock_allowance(contract["fixed_plan"])
    if target not in meshes:
        raise ValueError("Unknown edit target")
    represented = groups(src, plan)[plan["parts"][target]]
    boxes = link_boxes(region, represented)
    cov = next(
        (
            r["coverage"]
            for r in rows(report, joint)
            if r["stage"] == "physical" and "coverage" in r
        ),
        None,
    )
    if cov is None:
        cov = coverage(
            meshes, plan, src, joint, c["moving"], c["required_rad"], c["tracking_mm"]
        )
    out = dict(
        proposals=[], coverage_status=cov["status"], obstruction=cov.get("obstruction")
    )
    if p["status"] == "fail" and target not in c["moving"]:
        out.update(patches(meshes, plan, p, target, boxes, wall, margin, limit))
    stops, signals = retention_edits(
        meshes, plan, report, joint, c, target, boxes, wall, margin, limit
    )
    out["operational_evidence"] = signals
    out["proposals"] = (
        stops + relief(meshes, cov, target, boxes, margin) + out["proposals"]
    )
    return out


def used(root):
    log = root / "audit.jsonl"
    direct = (
        sum(json.loads(l)["op"] == "compile" for l in log.read_text().splitlines())
        if log.exists()
        else 0
    )
    return direct + len(list((root / "repair-charges").glob("*.json")))


def alternatives(meshes, plan, report):
    """Retry blocked straight insertions without changing the order or thread policy."""
    from copy import deepcopy

    import numpy as np

    from verification.connector_retention import withdraw
    from verification.manufacturing.route import groups
    from verification.solids import SurfaceDistances, solid

    if groups(plan):
        raise ValueError("Replan loose parts only. Preserve and replay complete print_with units.")
    failed = {
        r.get("part")
        for r in report["checks"]
        if r["stage"] == "assembly" and r["status"] != "pass"
    }
    result = deepcopy(plan)
    installed = []
    bodies = {n: solid(m) for n, m in meshes.items()}
    distances = SurfaceDistances()
    for step in result["assembly"]:
        n = step["part"]
        if installed and n in failed and "thread" not in step and "route" not in step:
            for axis in np.vstack([np.eye(3), -np.eye(3)]):
                if withdraw(n, -axis, installed, bodies, distances)["state"] == "clear":
                    step["insert"] = axis.tolist()
                    break
        installed.append(n)
    return result


def repair(
    candidate,
    build,
    /,
    root,
    w,
    contract,
    design,
    plan,
    joint,
    target,
    limit=2,
    knobs=None,
    seed=71,
    propose_only=False,
    replan=False,
):
    if not isinstance(design, str) or not (w / "design.py").exists():
        raise ValueError("Automatic edits require a native Blender design")
    if type(limit) != int or not 1 <= limit <= 8:
        raise ValueError("Use 1..8 trials")
    meshes, full, src = current(w)
    report = read(w / "report.json")
    original = probe(report, joint)
    c = original["contract"]
    if seed == c["seed"] or type(seed) != int or seed < 0:
        raise ValueError("Use a different nonnegative validation seed")
    if target not in meshes:
        raise ValueError("Unknown edit target")
    proposals = (
        describe(
            meshes,
            full,
            src,
            report,
            joint,
            target,
            contract,
            limit,
            read(w / "edit_region.json"),
        )
        if not knobs or propose_only
        else dict(proposals=[])
    )
    if propose_only:
        return proposals
    remaining = contract.get("compile_limit", used(root) + limit) - used(root)
    if remaining <= 0:
        raise ValueError("compile budget exhausted")
    limit = min(remaining, limit)
    if type(replan) is not bool:
        raise ValueError("replan must be a boolean")
    if replan:
        plan = alternatives(meshes, plan, report)
    choices = (
        list(variants(design, plan, knobs, limit))
        if knobs
        else [(apply_box(design, q), plan, q) for q in proposals["proposals"][:limit]]
    )
    if not choices:
        return dict(
            candidate=w.name,
            trials=[],
            proposals=proposals,
            reason="no_local_candidate",
            changed=False,
        )
    folder, records = memory(root, joint)
    prior = guard(report)
    prior_ops = operating_cases(report)
    fresh = fresh_probe(meshes, full, src, c, seed)
    remember(folder, records, original)
    remember(folder, records, fresh)
    if (
        not records
        and not any(
            x["state"] in ("violation", "candidate_loss") for x in prior_ops.values()
        )
        and not any(q["kind"] == "remove" for _, _, q in choices)
    ):
        raise ValueError("Need a reachable violation or an obstructed target path")
    trials = []
    pool = [(w, meshes, report, original, fresh, None)]
    for text, recipe, change in choices:
        trial = candidate(root, text, recipe)
        charges = root / "repair-charges"
        charges.mkdir(exist_ok=True)
        save(charges / (trial.name + ".json"), dict(parent=w.name, change=change))
        entry = build(root, trial, False)
        entry.update(change=change, eligible=False)
        trials.append(entry)
        try:
            new, updated, src = current(trial)
            if set(new) != set(meshes) or updated["parts"] != full["parts"]:
                raise ValueError("Changed part correspondence")
            report2 = read(trial / "report.json")
            primary = probe(report2, joint)
            independent = fresh_probe(new, updated, src, c, seed)
            remember(folder, records, primary)
            remember(folder, records, independent)
            pool.append((trial, new, report2, primary, independent, entry))
        except (ValueError, RuntimeError, KeyError, TypeError) as exc:
            entry["rejected"] = str(exc)
    # Compare all candidates against the same union of old and newly discovered paths.
    candidates = []
    for directory, bodies, rep, primary, independent, entry in pool:
        playback = replay_all(bodies, c, records)
        alive = [r for r in playback if r["status"] == "clear"]
        unknown = sum(r["status"] == "unknown" for r in playback)
        scenarios = operating_cases(rep)
        from .priority import protected_losses, appearance, motion_key

        regressed = (
            bool(protected_losses(report, rep))
            or bool(guard(rep) - prior)
            or operation_regression(prior_ops, scenarios)
        )
        preserved = [
            r["status"]
            for r in rep["checks"]
            if r["stage"] in ("preservation", "export_fidelity", "source_preflight")
        ]
        geometry = [r["status"] for r in rep["checks"] if r["stage"] == "geometry"]
        valid = (
            not regressed
            and (
                directory == w
                or (
                    appearance(rep)[0] < 1e12
                    and all(
                        a <= b + 1e-6
                        for a, b in zip(appearance(rep)[:2], appearance(report)[:2])
                    )
                )
            )
            and set(preserved) == {"pass"}
            and geometry == ["pass"]
            and not unknown
            and not primary.get("rest_issues")
            and not independent.get("rest_issues")
            and min(
                primary.get("off_axis_attempts", 0),
                independent.get("off_axis_attempts", 0),
            )
            > 0
            and primary.get("witness") is not None
            and independent.get("witness") is not None
        )
        # Prefer fewer surviving violations, then the strongest known deviation,
        # then fewer failed checks. Preserve the incumbent on ties.
        score = motion_key(rep) + [
            sum(t["state"] == "violation" for t in scenarios.values()),
            sum(t["state"] == "candidate_loss" for t in scenarios.values()),
            len(alive) + unknown,
            max(
                [primary["lower_bound_mm"], independent["lower_bound_mm"]]
                + [r["lower_mm"] for r in alive]
            ),
            sum(r["status"] == "fail" for r in rep["checks"]),
        ]
        record = dict(
            candidate=directory.name,
            eligible=valid,
            regressed=regressed,
            ranking=score,
            replays=playback,
            operating_retests=scenarios,
            independent=independent,
        )
        save(directory / "repair-evidence.json", record)
        if entry is not None:
            entry.update({k: v for k, v in record.items() if k != "independent"})
            entry["independent_lower_mm"] = independent["lower_bound_mm"]
        candidates.append(record)
    baseline = candidates[0]
    winner = min(
        [baseline] + [r for r in candidates[1:] if r["eligible"]],
        key=lambda r: r["ranking"],
    )
    return dict(
        candidate=winner["candidate"],
        changed=winner != baseline,
        trials=trials,
        proposals=proposals,
        baseline=baseline["ranking"],
        selected=winner["ranking"],
        paths=len(records),
        independent_seed=seed,
        needs_verification=True,
        scope="Provisional ranking. Rebuild with verify. A smaller observed lower bound does not certify an upper bound.",
    )
