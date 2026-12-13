"""Host-side paired verification of archived candidate recipes, without generation."""

import argparse
import json
import shutil
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from modeling.export import save
from synthesis.preprocess import normalize, sha

from .preflight import screen
from .validation import evaluate


def read(p):
    return json.loads(p.read_text())


def stage(source, dest, *, repair):
    dest.mkdir(parents=True, exist_ok=False)
    for p in source.iterdir():
        if p.name in ("inputs", "source_original", "meshes"):
            shutil.copytree(p, dest / p.name)
        elif p.name in (
            "source_quality.json",
            "c2_contract.json",
            "plan.json",
            "design.py",
            "source.json",
            "edit_region.json",
            "original_region.json",
            "region_policy.json",
            "constraints.json",
        ):
            shutil.copyfile(p, dest / p.name)
    if repair:
        normalize(dest)
    save(dest / "preflight.json", screen(dest))
    return dest


def replay(seed, event, dest):
    """Verify the exact full-build solids, even if the session later revised the same candidate."""
    from generation.session import tree
    from .incremental import revision
    old = Path(event["report"]).resolve()
    src = old.parent
    if sha(old) != event["report_sha256"] or tree(src) != event["build_sha256"]:
        raise ValueError("Archived full build has changed")
    if read(old).get("cache", {}).get("provisional", True):
        raise ValueError("A full-resolution archived build is required")
    w = stage(Path(seed), Path(dest), repair=False)
    for name in ("plan.json", "source.json", "design.py", "constraints.json",
                 "edit_region.json", "original_region.json", "region_policy.json"):
        if (src / name).is_file():
            shutil.copyfile(src / name, w / name)
    if revision(w) != event["revision"]:
        raise ValueError("Archived recipe and frozen inputs do not match the verified revision")
    parts = read(src / "plan.json")["parts"]
    expected = {name: sha(src / (name + ".stl")) for name in parts}
    report = evaluate(w, full=True, visual=False, archived_build=src)
    out = Path(report["directory"])
    if any(sha(out / (name + ".stl")) != digest for name, digest in expected.items()):
        raise ValueError("Geometry changed during replay")
    save(w / "comparison.json", dict(original=str(old), build_sha256=event["build_sha256"],
         report_sha256=event["report_sha256"], input_revision=revision(w), stl_sha256=expected,
         report=str(out / "report.json"), replay_sha256=sha(out / "report.json")))
    return report


def run(args):
    review, dest, repair = args
    old = Path(read(review)["report"])
    src = old.parents[2]
    for p in old.parent.iterdir():
        if p.name in (
            "plan.json",
            "source.json",
            "design.py",
            "constraints.json",
            "edit_region.json",
        ):
            if p.suffix == ".json":
                if read(p) != read(src / p.name):
                    raise ValueError(f"Archived input changed: {p}")
            elif sha(p) != sha(src / p.name):
                raise ValueError(f"Archived design changed: {p}")
    w = stage(src, dest / review.parent.name, repair=repair)
    save(
        w / "comparison.json",
        dict(
            original=str(old),
            original_sha256=sha(old),
            repair=repair,
            inputs={
                str(f.relative_to(w)): dict(
                    original=sha(src / f.relative_to(w)), current=sha(f)
                )
                for f in w.rglob("*")
                if f.is_file() and (src / f.relative_to(w)).is_file()
            },
        ),
    )
    print("start", w, flush=True)
    report = evaluate(w, full=True, visual=False)
    print(
        "done",
        w,
        report.get("missing_parts"),
        report["checks"][-1].get("error", ""),
        flush=True,
    )
    if not any(x["stage"] == "source_preflight" for x in report["checks"]) or any(
        "error" in x and "/" not in x["stage"] and x["status"] == "fail"
        for x in report["checks"]
    ):
        raise RuntimeError(f"Incomplete verification, inspect {w}/report.json")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("archive", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--raw", action="store_true")
    ap.add_argument("--cases", nargs="+")
    args = ap.parse_args()
    reviews = sorted(args.archive.glob("*/review.json"))
    if args.cases:
        reviews = [p for p in reviews if p.parent.name in args.cases]
    if not reviews or (args.cases and len(reviews) != len(set(args.cases))):
        ap.error("Missing archive cases")
    args.output.mkdir(parents=True, exist_ok=False)
    with ProcessPoolExecutor(args.jobs) as pool:
        list(pool.map(run, [(p, args.output, not args.raw) for p in reviews]))


if __name__ == "__main__":
    main()
