"""Summarize paired full builds. Reject stale, duplicated or changed contracts."""

import argparse
import csv
import json
from pathlib import Path

from .incremental import digest, revision


def read(p):
    return json.loads(p.read_text())


def stage(report, key, field="status"):
    states = {x.get(field, x["status"]) for x in report["checks"] if x["stage"] == key}
    return next((s for s in ["fail", "unknown", "pass"] if s in states), "unknown")


def metrics(report):
    rows = report["checks"]
    out = {
        k: stage(report, k) for k in ("geometry", "motion", "assembly", "preservation")
    }
    out["strict_preservation"] = stage(report, "preservation", "raw_status")
    out["three"] = all(out[k] == "pass" for k in ("geometry", "motion", "assembly"))
    out["rendered"] = len(report["renders"])
    out["complete"] = not report["missing_parts"]
    out["missing"] = " ".join(report["missing_parts"])
    out["motion_pass"] = sum(
        x["stage"] == "motion" and x["status"] == "pass" and "joint" in x for x in rows
    )
    out["preflight"] = stage(report, "source_preflight")
    out["print_ready"] = report["print_ready"]
    return out


def compare(work):
    evidence = read(work / "comparison.json")
    src = Path(evidence["original"])
    if digest(src.read_bytes()) != evidence["original_sha256"]:
        raise ValueError("Changed archived report")
    old = read(src)
    new = read(work / "report.json")
    if new["input_revision"] != revision(work) or new["cache"]["mode"] != "full":
        raise ValueError(f"Stale or incremental build {work}")
    if not any(x["stage"] == "source_preflight" for x in new["checks"]):
        raise ValueError(f"Incomplete verification {work}")
    for name in (
        "plan.json",
        "constraints.json",
        "edit_region.json",
        "design.py",
    ):
        p = work / name
        q = src.parents[2] / name
        if p.exists() != q.exists() or (
            p.exists() and p.read_bytes() != q.read_bytes()
        ):
            raise ValueError(f"Changed {p}")
    a = read(src.parent / "source.json")
    b = read(work / "source.json")
    if a["joints"] != b["joints"] or a["digest"] != b["digest"]:
        raise ValueError("Different source or articulation")
    for name in (src.parents[2] / "inputs").glob("*.stl"):
        orig = work / "source_original" / name.name
        current = work / "inputs" / name.name
        if name.read_bytes() != (orig if orig.exists() else current).read_bytes():
            raise ValueError(f"Untracked source change {name}")
        if (
            orig.exists()
            and digest(current.read_bytes())
            != read(orig.with_suffix(".json"))["output_sha256"]
        ):
            raise ValueError(f"Changed repair {name}")
    row = dict(case=work.name, original=str(src), report=str(work / "report.json"))
    for label, r in [("old", old), ("new", new)]:
        row.update({label + "_" + k: v for k, v in metrics(r).items()})
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("work", nargs="+", type=Path)
    ap.add_argument("--output", required=True, type=Path)
    args = ap.parse_args()
    rows = [compare(w.resolve()) for w in args.work]
    if len({r["case"] for r in rows}) != len(rows):
        ap.error("Duplicate case")
    with args.output.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    for key in (
        "rendered",
        "complete",
        "geometry",
        "motion",
        "assembly",
        "three",
        "preservation",
        "strict_preservation",
        "print_ready",
    ):
        counts = [
            sum(
                r[p + "_" + key] in (True, "pass")
                if key != "rendered"
                else r[p + "_" + key]
                for r in rows
            )
            for p in ["old", "new"]
        ]
        print(key, *counts)


if __name__ == "__main__":
    main()
