"""Independent evaluation on immutable builds. No design-time paths or old scores."""

import json
import os
from pathlib import Path
import tempfile
import numpy as np

from .contract import data, digest, fingerprint, freeze, validate, support
from .geometry import check_geometry
from .assemblability import check_assembly
from .motion_coverage import check_motion
from .motion_range import evaluate_ranges, frozen_policies, unavailable, include_replayed_travel
from .solids import SurfaceDistances, load_volume, solid
from .finite_motion.search import group


def save(path, obj):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    raw = json.dumps(
        obj, indent=2, ensure_ascii=False, allow_nan=False, default=lambda a: a.tolist()
    )
    with tempfile.NamedTemporaryFile(
        "w", dir=path.parent, delete=False, encoding="utf8", newline="\n"
    ) as f:
        f.write(raw + "\n")
    os.replace(f.name, path)


def combine(states):
    # A replayed measurement has no pass/fail semantics without a task limit.
    states = [x for x in states if x not in ("not_applicable", "measured")]
    if "fail" in states:
        return "fail"
    if not states:
        return "not_applicable"
    if all(s == "pass" for s in states):
        return "pass"
    if all(s == "not_run" for s in states):
        return "not_run"
    return "unknown"


def build_hashes(b):
    parts = data(b / "plan.json")["parts"]
    return fingerprint(
        {s: b / s for s in ["plan.json", "source.json"] + [n + ".stl" for n in parts]}
    )


def preflight_digest():
    from importlib.metadata import version

    here = Path(__file__).parent
    names = [
        "geometry",
        "material",
        "assemblability",
        "routes",
        "thread_motion",
        "connector_retention",
        "motion_coverage", "endpoint_contact", "rotation_contact", "dof", "../synthesis/dof",
        "motion_range", "range_axis", "range_escape", "independent",
        "solids", "explore", "mechanism", "../synthesis/mechanism_contract",
        "contract",
    ]
    names += ["finite_motion/" + p.stem for p in sorted((here / "finite_motion").glob("*.py"))]
    versions = {
        k: version(k) for k in ("numpy", "manifold3d", "trimesh", "python-fcl", "scipy")
    }
    return digest([fingerprint({n: here / (n + ".py") for n in names}), versions, 1])


def preflight(b, frozen, *, ranges_only=False):
    b = Path(b)
    source, plan = data(b / "source.json"), data(b / "plan.json")
    rules = frozen_policies(source, frozen)
    owners = plan["parts"]
    meshes, missing = {}, {}
    for n in owners:
        try:
            meshes[n] = load_volume(b / (n + ".stl"))[0]
        except (ValueError, OSError, IndexError) as exc:
            missing[n] = str(exc)
    missing_links = sorted(
        {j[k] for j in source["joints"] for k in ("parent", "child")}
        - (
            {owners[n] for n in meshes}
            | {link for link, n in plan.get("fused", {}).items() if n in meshes}
        )
    )
    partial = bool(missing or missing_links)
    bodies = {n: solid(m) for n, m in meshes.items()}
    distances = SurfaceDistances()
    checks = check_geometry(bodies, distances, plan, partial=partial)
    geometry = next(x["status"] for x in checks if x["stage"] == "geometry")
    out = dict(
        build=str(b.resolve()),
        files=build_hashes(b),
        contract_sha256=frozen["sha256"],
        missing=missing,
        missing_links=missing_links,
        geometry=geometry,
        checks=checks,
        assembly="not_run",
        motion={},
        support={},
    )
    motions = []
    if not partial and not ranges_only:
        assembly = check_assembly(meshes, plan, bodies, distances)
        checks.extend(assembly)
        out["assembly"] = combine(
            x["status"] for x in assembly if x["stage"] == "assembly"
        )
    if not partial:
        mechanisms = frozen.get("mechanisms", [])
        if mechanisms:
            from .mechanism import interface_evidence
            checks.extend(interface_evidence(checks, plan, source, mechanisms, meshes))
        motions = check_motion(meshes, owners, source, bodies, distances,
                               joint_stages=plan.get("joint_stages"), mechanisms=mechanisms)
        checks.extend(motions)
        out["motion"] = {x["joint"]: x["status"] for x in motions if x["stage"] == "motion"}
        for t in ([] if ranges_only else frozen["targets"]):
            out["support"][t["joint"]] = support(meshes, owners, t)
    ranges = (unavailable(source, rules, "Incomplete assembly") if partial else
              evaluate_ranges(meshes, owners, source, bodies, distances, motions,
                              rules, geometry=geometry, full=True))
    out["ranges"] = {r["joint"]: r for r in ranges}
    checks.extend(ranges)
    out["range_policy_origin"] = ("legacy_v1_strict_recheck" if frozen["version"] == 1
                                  else "frozen_v2")
    out["preflight_engine"] = preflight_digest()
    return out


def contexts(b, frozen, base):
    """Attach measured evidence to the immutable target. Never accept a changed build."""
    from .inventory import inventory
    from .finite_motion.benchmark import load_build

    if base.get("preflight_engine") != preflight_digest():
        raise ValueError("Stale C2 preflight. Recompute the range checks.")
    if (
        build_hashes(b) != base["files"]
        or base["contract_sha256"] != frozen["sha256"]
        or Path(base["build"]) != b.resolve()
    ):
        raise ValueError("Preflight refers to another assembly or contract")
    validate(frozen, data(b / "source.json"))
    rows = []
    if base["geometry"] == "pass":
        meshes, plan, src = load_build(b)
    for k, t in enumerate(frozen["targets"]):
        j = t["joint"]
        r = dict(
            index=k,
            joint=j,
            motion=base["motion"].get(j, "not_run"),
            retention="not_run",
            state="not_run",
        )
        rows.append(r)
        if base["geometry"] != "pass":
            r["reason"] = "missing_or_invalid_rest_geometry"
            continue
        if t.get("range", {}).get("mode") == "multi_dof":
            r["reason"] = "Multi-coordinate nominal sweep only. Passive play and retention untested."
            continue
        inv = inventory(meshes, plan, src, j)
        r.update(inventory=inv, retention=inv["retention"]["status"])
        support_row = base["support"][j]
        if support_row["status"] != "pass":
            r["reason"] = "landmark_material_unconfirmed"
            continue
        joint = next(q for q in src["joints"] if q["name"] == j)
        moving = sorted(group(plan, src, joint, None))
        excluded = set(support_row["supporting_parts"])
        connectors = sorted({x["part"] for x in inv["candidates"]} - excluded)
        # A verified sweep certifies all prefixes from zero only when it contains zero.
        # Coupled sweeps do not clear single-coordinate prefixes for escape searches.
        nominal = (r["motion"] == "pass" and not base["ranges"][j].get("mechanism")
                   and t["required"][0] <= 0 <= t["required"][1])
        r.update(
            state="ready",
            target=dict(
                t,
                moving=moving,
                fixed=sorted(set(meshes) - set(moving)),
                connectors=connectors,
                nominal_clear=nominal,
                paired_budget=True,
            ),
            excluded_landmark_carriers=sorted(
                excluded & {x["part"] for x in inv["candidates"]}
            ),
        )
    return rows


def engine_digest():
    root = Path(__file__).parent
    files = [
        root / name
        for name in (
            "contract.py",
            "inventory.py",
            "solids.py",
            "geometry.py",
            "motion_coverage.py", "endpoint_contact.py", "rotation_contact.py", "dof.py", "../synthesis/dof.py",
            "motion_range.py", "range_axis.py", "range_escape.py", "independent.py",
            "material.py",
            "assemblability.py",
            "routes.py",
            "thread_motion.py",
        )
    ]
    files += sorted((root / "finite_motion").glob("*.py"))
    return digest(fingerprint({p.relative_to(root).as_posix(): p for p in files}))


def run_seed(job):
    from .finite_motion.benchmark import load_build
    from .finite_motion.new_search import search
    import time

    out, j, seed = job
    base, frozen = data(out / "preflight.json"), data(out / "contract.json")
    b = Path(base["build"])
    if build_hashes(b) != base["files"]:
        raise ValueError("Archived candidate changed")
    validate(frozen, data(b / "source.json"))
    c = data(out / "contexts.json")[j]["target"]
    token = digest([engine_digest(), base["files"], frozen["sha256"], c, seed])
    p = out / f"joint-{j}-seed-{seed}.json"
    if p.exists() and data(p).get("input_hash") == token:
        return str(p), "cached"
    meshes, _, _ = load_build(b)
    start = time.monotonic()
    result = search(
        meshes, c, seed=seed, budget=frozen["budget"], attempts=frozen["attempts"]
    )
    result.update(
        input_hash=token,
        engine_hash=engine_digest(),
        contract=c,
        seed=seed,
        elapsed_seconds=time.monotonic() - start,
        build=str(b),
    )
    save(p, result)
    return (
        str(p),
        result.get("status"),
        result.get("lower_bound_mm"),
        round(result["elapsed_seconds"], 1),
    )


def setup(out, b, frozen, base=None):
    out, b = Path(out), Path(b)
    if (out / "contract.json").exists() and data(out / "contract.json") != frozen:
        raise ValueError("Choose a new output for a different contract")
    save(out / "contract.json", frozen)
    if base is None:
        base = preflight(b, frozen)
    save(out / "preflight.json", base)
    rows = contexts(b, frozen, base)
    save(out / "contexts.json", rows)
    return [
        (out, r["index"], seed)
        for r in rows
        if r["state"] == "ready"
        for seed in frozen["seeds"]
    ]


def verified(result):
    w = result.get("witness")
    if not w:
        return None
    if w.get("replay", result.get("replay") or {}).get("status") != "clear":
        return None
    replay = w.get("replay") or result["replay"]
    value = float(w["error"]["lower_mm"])
    if not np.isfinite(value) or abs(float(replay["error"]["lower_mm"]) - value) > 2e-6:
        raise ValueError("Inconsistent replay evidence")
    return value


def summarize(out):
    base, frozen = data(out / "preflight.json"), data(out / "contract.json")
    b = Path(base["build"])
    validate(frozen, data(b / "source.json"))
    if build_hashes(b) != base["files"] or base["contract_sha256"] != frozen["sha256"]:
        raise ValueError("Stale build or contract at summary time")
    if base.get("preflight_engine") != preflight_digest():
        raise ValueError("Stale range evidence at summary time")
    rows = []
    for r, t in zip(data(out / "contexts.json"), frozen["targets"], strict=True):
        row = dict(
            joint=r["joint"],
            type=t["type"],
            motion=r["motion"],
            motion_range=dict(base["ranges"][r["joint"]]),
            retention=r["retention"],
            reason=r.get("reason"),
            reference_mm=t["tolerance_mm"],
            upper_mm=None,
            upper_status="not_run",
            operation="not_run",
            runs=[],
        )
        rows.append(row)
        for seed in frozen["seeds"] if r["state"] == "ready" else []:
            path = f"joint-{r['index']}-seed-{seed}.json"
            result = data(out / path)
            if result["input_hash"] != digest(
                [engine_digest(), base["files"], frozen["sha256"], r["target"], seed]
            ):
                raise ValueError(f"Stale evidence in {out/path}")
            include_replayed_travel(row["motion_range"], t, result, path)
            if result["fixed_group"].get("rest_issues"):
                row.update(
                    reason="strict_rest_unresolved",
                    rest_issues=result["fixed_group"]["rest_issues"],
                )
            row["runs"].append(
                dict(
                    path=path,
                    seed=seed,
                    lower_mm=verified(result),
                    fixed_mm=verified(result.get("fixed_group") or {}),
                    connector=(result.get("witness") or {}).get("connector"),
                )
            )
        for key, tag in [("lower_mm", "play"), ("fixed_mm", "fixed_play")]:
            best = max(
                (x for x in row["runs"] if x[key] is not None),
                key=lambda x: x[key],
                default=None,
            )
            row[key] = best[key] if best else None
            row[tag + "_path"] = best["path"] if best else None
            if not row["runs"]:
                row[tag] = "not_run"
            elif best is None:
                row[tag] = "unknown"
            elif t["tolerance_mm"] is None:
                row[tag] = "measured"
            else:
                row[tag] = "fail" if best[key] > t["tolerance_mm"] else "unknown"
        row["relative_to_span"] = (
            row["lower_mm"] / t["span_mm"] if row["lower_mm"] is not None else None
        )
    status = combine(
        [base["geometry"], base["assembly"]]
        + [c["status"] for c in base["checks"] if c["stage"] == "output_linkage"]
        + [r["motion_range"]["status"] for r in rows]
        + [
            r[k]
            for r in rows
            for k in ("motion", "fixed_play", "retention", "operation")
        ]
    )
    result = dict(
        status=status,
        range_status=combine(r["motion_range"]["status"] for r in rows),
        coverage=combine(r["motion_range"]["coverage"] for r in rows),
        containment={r["joint"]: r["motion_range"]["containment"] for r in rows},
        range_policy_origin=base["range_policy_origin"],
        geometry=base["geometry"],
        assembly=base["assembly"],
        joints=rows,
        print_ready=False,
        scope="Geometric reachability only. Independent hardware motion is a sensitivity test, not passive release.",
    )
    save(out / "summary.json", result)
    return result


def audit(seed, b, out, *, frozen=None, gallery=True, **options):
    frozen = freeze(seed, **options) if frozen is None else frozen
    for job in setup(out, b, frozen):
        run_seed(job)
    result = summarize(Path(out))
    if gallery:
        from .witness_view import gallery as render

        render(Path(out))
    return result


def full_check(work, report, *, visual=True):
    """Attach a held-out search to final verification. Never reward exhaustion."""
    b = Path(report["directory"])
    out = b / "independent"
    if not (b / "source.json").exists() or not (b / "plan.json").exists():
        return dict(
            stage="independent_c2",
            status="unknown",
            reason="No complete build metadata",
        )
    src = data(b / "source.json")
    if not any(j["type"] != "fixed" for j in src["joints"]):
        return None
    # Reuse only the just-computed uncached geometry and prescribed sweeps.
    options = (
        data(work / "constraints.json").get("independent_c2", {})
        if (work / "constraints.json").exists()
        else {}
    )
    contract_file = work / "c2_contract.json"
    frozen = (
        data(contract_file)
        if contract_file.exists()
        else freeze(work, **dict(dict(seeds=[0]), **options))
    )
    if "unavailable" in frozen:
        return dict(
            stage="independent_c2", status="unknown", reason=frozen["unavailable"]
        )
    checks = report["checks"]
    base = dict(
        build=str(b.resolve()),
        files=build_hashes(b),
        contract_sha256=frozen["sha256"],
        missing=report.get("missing_parts", []),
        checks=checks.copy(),
        ranges={r["joint"]: r for r in checks if r["stage"] == "motion_range"},
        range_policy_origin="legacy_v1_strict_recheck" if frozen["version"] == 1 else "frozen_v2",
        preflight_engine=preflight_digest(),
        geometry=next(
            (x["status"] for x in checks if x["stage"] == "geometry"), "unknown"
        ),
        motion={
            x["joint"]: x["status"]
            for x in checks
            if x["stage"] == "motion" and "joint" in x
        },
        assembly=combine(x["status"] for x in checks if x["stage"] == "assembly"),
        support={},
    )
    rules = frozen_policies(src, frozen)
    for name, rule in rules.items():
        r = base["ranges"].get(name, {})
        if any(r.get(k) != v for k, v in rule.items()):
            raise ValueError(f"Missing or mismatched range evidence for {name}")
    if base["missing"]:
        base["geometry"] = "unknown"
    if base["geometry"] == "pass":
        from .finite_motion.benchmark import load_build

        meshes, plan, _ = load_build(b)
        base["support"] = {
            t["joint"]: support(meshes, plan["parts"], t) for t in frozen["targets"]
        }
    for job in setup(out, b, frozen, base):
        run_seed(job)
    result = summarize(out)
    report["independent_c2"] = dict(
        directory=str(out), status=result["status"], joints=result["joints"],
        coverage=result["coverage"], containment=result["containment"],
        range_status=result["range_status"], range_policy_origin=result["range_policy_origin"]
    )
    if visual:
        try:
            from .witness_view import gallery

            gallery(out)
        except Exception as exc:
            report["independent_c2"]["view_error"] = str(exc)
    details = [
        fixed_verdict(t, j, ctx.get("target"), checks, base["motion"])
        for t, j, ctx in zip(
            frozen["targets"],
            result["joints"],
            data(out / "contexts.json"),
            strict=True,
        )
    ]
    # Surface a stronger independent finding in the main gate, without losing
    # the nominal bracket or mixing free hardware into fixed-group evidence.
    for check in checks:
        if check.get("stage") == "motion_range":
            joint = next(j for j in result["joints"] if j["joint"] == check["joint"])
            check.update(joint["motion_range"])
    for item, joint in zip(details, result["joints"], strict=True):
        item["play_status"] = item["status"]
        item["coverage"] = joint["motion_range"]["coverage"]
        item["containment"] = joint["motion_range"]["containment"]
        item["range_status"] = joint["motion_range"]["status"]
        item["play_reason"] = item["reason"]
        if item["range_status"] != "pass":
            item["reason"] = joint["motion_range"]["reason"]
        item["status"] = combine([item["range_status"], item["prescribed"], item["play_status"]])
    return dict(
        stage="independent_c2",
        coverage=result["coverage"], containment=result["containment"],
        range_status=result["range_status"],
        reason=" | ".join(x["joint"] + ": " + str(x["reason"]) for x in details if x["status"] != "pass"),
        status=combine(x["status"] for x in details),
        results=details,
        scope="Prescribed travel and range. Fixed-group deviation is measured unless explicitly limited. Independent hardware paths are diagnostic.",
    )


def fixed_verdict(target, row, c, checks, motion):
    """Only use bounds computed in this same full build, for the exact objective."""
    name = target["joint"]
    lower = row["fixed_mm"]
    uppers = []
    if c is not None and c["type"] != "prismatic":
        for test in checks:
            if test.get("stage") == "physical":
                if test.get("fixed_group_play", {}).get("inconsistent"):
                    continue
                test = test.get("enclosure", {})
            if (
                test.get("stage") != "bound"
                or test.get("joint") != name
                or test.get("moving") != c["moving"]
                or test.get("fixed") != c["fixed"]
                or test.get("landmarks_mm") != c["landmarks_mm"]
                or test.get("allowed_rad") != c["allowed"]
            ):
                continue
            u = test.get("global_upper_mm")
            if u is not None and np.isfinite(u) and u >= 0:
                uppers.append(u)
    upper = min(uppers, default=None)
    if upper is not None and lower is not None and lower > upper + 2e-6:
        status, reason = "unknown", "inconsistent_bounds"
    elif target["tolerance_mm"] is None:
        if lower is not None or upper is not None:
            status, reason = "measured", "deviation_bounds_only"
        else:
            status, reason = "unknown", row.get("reason") or "no_deviation_measurement"
    elif lower is not None and lower > target["tolerance_mm"]:
        status, reason = "fail", "replayed_fixed_group_violation"
    elif upper is not None and upper <= target["tolerance_mm"]:
        status, reason = "pass", "matching_fixed_group_upper_bound"
    else:
        status, reason = "unknown", row.get("reason") or "no_decisive_upper_bound"
    return dict(
        joint=name,
        status=status,
        reason=reason,
        lower_mm=lower,
        upper_mm=upper,
        prescribed=motion.get(name, "not_run"),
    )


def after_generation(root, evidence):
    """Audit the last submitted build when a fabrication client ended after compile."""
    from .incremental import revision
    from generation.session import work

    if evidence.get("current_verification"):
        r = data(Path(evidence["report"]))
        return r.get(
            "independent_c2",
            dict(status="not_run", reason="See full verification checks"),
        )
    w = work(root)
    if not (w / "report.json").is_file():
        return dict(status="not_run", reason="No compiled final candidate")
    r = data(w / "report.json")
    b = Path(r["directory"]).resolve()
    if b.parent != w.resolve() / "runs" or r.get("input_revision") != revision(w):
        return dict(status="not_run", reason="No current final build")
    dest = Path(tempfile.mkdtemp(prefix="independent-", dir=root))
    frozen = data(root / "seed" / "c2_contract.json")
    if "unavailable" in frozen:
        return dict(status="unknown", reason=frozen["unavailable"])
    result = audit(root / "seed", b, dest, frozen=frozen)
    return dict(directory=str(dest), status=result["status"], joints=result["joints"])
