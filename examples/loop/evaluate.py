"""Held-out C2 assessment. Score first and selected designs without modifying sessions."""

import argparse
import csv
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from examples.loop.check_pairs import compare
from examples.loop.run import read
from generation.session import audit as audit_head
from generation.session import tree
from verification.incremental import digest
from verification.contract import freeze
from verification.independent import audit, combine


def attempts(events, review, head):
    """Choose by event order. A rejected first build must stay in the denominator."""
    calls = [
        e for e in events if e["op"] in ("compile", "verify", "optimize", "repair")
    ]
    first = None
    reason = "no build requested"
    if calls:
        result = calls[0].get("result", {})
        trials = result.get("trials", [result])
        first = trials[0] if trials and trials[0].get("report") else None
        reason = (
            "first build rejected"
            if "error" in calls[0]
            else "first build produced no report"
        )
    selected = next(
        (e["result"] for e in reversed(calls) if e["op"] == "verify" and "result" in e),
        None,
    )
    if not (
        selected
        and review.get("current_verification")
        and review.get("audit_head") == head
        and selected.get("report") == review.get("report")
    ):
        selected = None
    return (
        ("first", first, reason),
        ("selected", selected, "no current verified selection"),
    )


def archived(root, entry):
    p = Path(entry["report"]).resolve()
    if not p.is_relative_to(root.resolve()) or p.name != "report.json":
        raise ValueError("Unexpected archived path")
    raw = p.read_bytes()
    if digest(raw) != entry["report_sha256"] or tree(p.parent) != entry["build_sha256"]:
        raise ValueError("Archived report or build changed")
    report = json.loads(raw)
    if Path(report["directory"]).resolve() != p.parent:
        raise ValueError("Archived directory mismatch")
    return report


def assess(job):
    case, arm, root, dest = job
    seed = root / "seed"
    targets = read(seed / "c2_contract.json")["targets"]
    columns = dict(
        case=case,
        arm=arm,
        selection="",
        joint="",
        availability="missing",
        geometry="",
        coverage="",
        nominal="",
        range="",
        assembly="",
        interfaces="",
        preservation="",
        silhouette_pct="",
        worst_view_pct="",
        solid_xor_pct="",
        fixed_lower_mm="",
        free_or_fixed_lower_mm="",
        operational_retention="",
        note="",
    )

    def missing(which, why):
        return [
            dict(columns, selection=which, joint=t["joint"], note=why) for t in targets
        ]

    if not (root / "audit.jsonl").exists():
        return missing("first", "no session") + missing("selected", "no session")
    head = audit_head(root)
    events = [
        json.loads(line) for line in (root / "audit.jsonl").read_text().splitlines()
    ]
    params = read(seed / "constraints.json")["independent_c2"]
    frozen = freeze(seed, **dict(params, seeds=[41, 73]))
    if frozen["targets"] != targets:
        raise ValueError("Frozen targets changed")
    review = (
        read(root / "review.json")
        if (root / "review.json").exists()
        else (
            read(root.parent / "result.json").get("evidence", {})
            if (root.parent / "result.json").is_file()
            and (root.parent / "result.json").stat().st_size
            else {}
        )
    )
    rows = []
    for label, entry, reason in attempts(events, review or {}, head):
        if not entry or not entry.get("report"):
            rows.extend(missing(label, reason))
            continue
        report = archived(root, entry)
        b = Path(report["directory"])
        if not (b / "plan.json").is_file() or not (b / "source.json").is_file():
            rows.extend(missing(label, "missing build metadata"))
            continue
        result = audit(seed, b, dest / case / arm / label, frozen=frozen, gallery=False)

        def stage(k):
            states = [r["status"] for r in report["checks"] if r["stage"] == k]
            return combine(states) if states else "unknown"

        for j in result["joints"]:
            r = j["motion_range"]
            a = report.get("appearance", {})
            rows.append(
                dict(
                    columns,
                    selection=label,
                    joint=j["joint"],
                    availability="assessed",
                    geometry=result["geometry"],
                    coverage=r.get("coverage"),
                    nominal=r.get("nominal_status"),
                    range=r["status"],
                    assembly=result["assembly"],
                    interfaces=stage("interface"),
                    preservation=stage("preservation"),
                    silhouette_pct=a.get("silhouette_pct"),
                    worst_view_pct=a.get("worst_view_pct"),
                    solid_xor_pct=a.get("solid_xor_pct"),
                    fixed_lower_mm=j.get("fixed_mm"),
                    free_or_fixed_lower_mm=j.get("lower_mm"),
                    operational_retention=j.get("operation"),
                    note=j.get("reason"),
                )
            )
        print(case, arm, label, result["range_status"], flush=True)
    return rows


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("study", type=Path)
    p.add_argument("version")
    p.add_argument("--offline", action="store_true")
    args = p.parse_args()
    base = args.study.resolve() / ("offline" if args.offline else "runs") / args.version
    dest = base / "held-out"
    if args.offline:
        jobs = [(k, "archived_repair", base / k, dest) for k in ["03", "05", "06"]]
    else:
        pairs = compare(base)
        jobs = [
            (x["case"], arm, base / x["case"] / arm / "session", dest)
            for x in pairs
            for arm in ("c2_only", "guided")
        ]
    with ProcessPoolExecutor(3) as pool:
        rows = [r for result in pool.map(assess, jobs) for r in result]
    dest.mkdir(exist_ok=True)
    with (dest / "scores.csv").open("w") as f:
        w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
