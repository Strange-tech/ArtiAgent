"""Run just C2 geometry, travel and stop checks on archived final submissions."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from .comparison import immutable, prepare
from .motion_range import host_policies
from .contract import data, digest
from .independent import build_hashes, preflight, preflight_digest, save


def freeze_range(seed, *, rotation_deg=None, slide_mm=None):
    """Freeze only the evidence this audit needs, including on parts without landmarks."""
    import math
    src = data(seed / "source.json")
    rules = host_policies(seed, src)
    for joint in src["joints"]:
        if joint["type"] == "fixed":
            continue
        rule = rules[joint["name"]]
        slide = joint["type"] == "prismatic"
        pair = slide_mm if slide else rotation_deg
        if pair is not None and rule["mode"] == "bounded":
            if len(pair) != 2 or not all(math.isfinite(x) and x >= 0 for x in pair):
                raise ValueError("Supply finite nonnegative tolerances, lower then upper")
            rule["tolerance"] = [float(x) if slide else math.radians(x) for x in pair]
    targets = [dict(joint=j["name"], type=j["type"], required=j["limits"],
                    axis=j["axis"], origin_mm=j["origin_mm"], range=rules[j["name"]])
               for j in src["joints"] if j["type"] != "fixed"]
    c = dict(version=2, scope="range_only", source_hash=digest(src), targets=targets)
    return dict(c, sha256=digest(c))


def check(job):
    out, entry = job
    build = Path(entry["build"])
    frozen = data(out / entry["case"] / "contract.json")
    target = out / entry["directory"] / "range.json"
    token = digest([entry, preflight_digest()])
    if build_hashes(build) != entry["files"]:
        raise ValueError(f"Changed build {build}")
    if target.exists():
        prior = data(target)
        if prior.get("input_hash") == token:
            return prior
    base = preflight(build, frozen, ranges_only=True)
    if build_hashes(build) != entry["files"] or base["contract_sha256"] != entry["contract_sha256"]:
        raise ValueError(f"Changed inputs during verification of {build}")
    row = dict(**entry, input_hash=token, geometry=base["geometry"],
               ranges=list(base["ranges"].values()), motion=base["motion"],
               missing=base["missing"], missing_links=base["missing_links"],
               policy_origin=base["range_policy_origin"],
               geometry_checks=[c for c in base["checks"] if c["stage"] == "geometry"],
               sweep_checks=[c for c in base["checks"] if c["stage"] == "motion"])
    save(target, row)
    return row


def run(index, out, workers, *, seed=None, rotation_deg=None, slide_mm=None):
    from .range_report import write_report
    out, index = Path(out).resolve(), Path(index).resolve()
    options = dict(rotation_deg=rotation_deg, slide_mm=slide_mm)
    if seed is None:
        entries = prepare(index, out, freeze_fn=freeze_range, **options)
    else:
        frozen = freeze_range(Path(seed), **options)
        immutable(out / "single/contract.json", frozen)
        entries = [dict(case="single", title=index.name, method="候选模型",
                        directory="single/build", build=str(index), files=build_hashes(index),
                        contract_sha256=frozen["sha256"])]
        immutable(out / "manifest.json", entries)
    jobs = [(out, r) for r in entries]
    rows = []
    with ProcessPoolExecutor(workers) as pool:
        results = map(check, jobs) if workers == 1 or len(jobs) == 1 else pool.map(check, jobs)
        for row in results:
            rows.append(row)
            print(row["directory"], [(j["joint"], j["status"]) for j in row["ranges"]], flush=True)
    save(out / "ranges.json", rows)
    write_report(out, rows)
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("index", type=Path, help="Comparison directory, or one compiled build with --seed")
    parser.add_argument("--seed", type=Path, help="Original source directory for a single build")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=3)
    parser.add_argument("--rotation-deg", nargs=2, type=float, metavar=("LOWER", "UPPER"),
                        help="Override endpoint allowances in degrees for this audit only")
    parser.add_argument("--slide-mm", nargs=2, type=float, metavar=("LOWER", "UPPER"),
                        help="Override slider allowances in mm for this audit only")
    args = parser.parse_args()
    run(args.index, args.output, args.workers, seed=args.seed,
        rotation_deg=args.rotation_deg, slide_mm=args.slide_mm)
