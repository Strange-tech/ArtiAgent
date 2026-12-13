"""Replay C2 on frozen assembly STLs. Never execute a design, slice or drive it.

Run python -m verification.replay_motion manifest.json reports --jobs 4
with an optional --cases followed by case labels or individual IDs.

Each JSON list entry provides id, case, method, seed, build, source_digest,
seed_sha256 (generation.session.tree), plan_sha256 and stl_sha256 (part to
file SHA-256, or null for a known missing export). Paths are relative to
the manifest or absolute. Optional fixed_plan supplies omitted host settings.
Each case must share one frozen seed across methods.
"""

import argparse
import json
import re
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from generation.session import PROCESS, code, tree
from synthesis.preprocess import sha

from .checks import inspect
from .manufacturing.route import clearance_rows
from .motion_range import host_policies
from .solids import load_volume, solid


def read_manifest(path, cases=None):
    path = Path(path).resolve()
    entries = json.loads(path.read_text())
    seen, seeds, selected = set(), {}, []
    requested = set(cases or ())
    matched = set()
    for row in entries:
        uid, case = row["id"], row["case"]
        if not re.fullmatch(r"[A-Za-z0-9_-]+", uid) or uid.casefold() in seen:
            raise ValueError(f"Invalid or duplicate replay id: {uid}")
        seen.add(uid.casefold())
        signature = row["source_digest"], row["seed_sha256"]
        if seeds.setdefault(case, signature) != signature:
            raise ValueError(f"Mismatched frozen inputs for case {case}")
        if requested and not requested.intersection((case, uid)):
            continue
        matched.update((case, uid))
        for field in ("seed", "build"):
            row[field] = str((path.parent / row[field]).resolve())
        selected.append(row)
    if requested - matched or not selected:
        raise ValueError(f"No inputs for {sorted(requested - matched) or 'this manifest'}")
    return selected


def frozen_inputs(row):
    seed, build = Path(row["seed"]), Path(row["build"])
    if tree(seed) != row["seed_sha256"]:
        raise ValueError(f"Changed seed: {seed}")
    source = json.loads((seed / "source.json").read_text())
    if source["digest"] != row["source_digest"]:
        raise ValueError(f"Source digest mismatch: {seed}")
    plan_file = build / "plan.json"
    if plan_file.is_symlink() or sha(plan_file) != row["plan_sha256"]:
        raise ValueError(f"Changed plan: {plan_file}")
    plan = json.loads(plan_file.read_text())
    defaults = row.get("fixed_plan", {})
    if defaults.keys() - PROCESS or defaults.keys() & plan.keys():
        raise ValueError("fixed_plan may only supply missing host settings")
    plan.update(defaults)
    parts = plan["parts"]
    if not parts or set(parts) != set(row["stl_sha256"]):
        raise ValueError("Manifest must list every declared part")
    if set(parts.values()) != set(source["links"]):
        raise ValueError("Plan and frozen links do not match")
    for name, expected in row["stl_sha256"].items():
        if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name):
            raise ValueError(f"Invalid part name: {name}")
        mesh = build / (name + ".stl")
        if mesh.is_symlink() or (sha(mesh) if mesh.exists() else None) != expected:
            raise ValueError(f"Changed STL: {mesh}")
    return source, plan


def replay(row):
    """Check only readable solids. Never repair or replace a missing part."""
    source, plan = frozen_inputs(row)
    meshes, errors = {}, {}
    for part in plan["parts"]:
        if row["stl_sha256"][part] is None:
            errors[part] = "Missing archived STL"
            continue
        try:
            mesh, _ = load_volume(Path(row["build"]) / (part + ".stl"))
            solid(mesh)
        except (ValueError, RuntimeError, IndexError) as exc:
            errors[part] = str(exc)
        else:
            meshes[part] = mesh
    checks = clearance_rows(meshes, plan)
    checks.extend(
        inspect(
            meshes,
            plan,
            source,
            partial=bool(errors),
            range_rules=host_policies(row["seed"], source),
            full=True,
        )
    )
    frozen_inputs(row)
    return dict(row, checks=checks, missing_parts=sorted(errors), errors=errors)


def _run(args):
    row, target, sdk = args
    start = time.monotonic()
    print("start", row["id"], flush=True)
    report = replay(row)
    report.update(sdk_sha256=sdk, seconds=round(time.monotonic() - start, 3))
    payload = json.dumps(report, indent=2, allow_nan=False)
    with target.open("x", encoding="utf-8") as stream:
        stream.write(payload + "\n")
    print("done", row["id"], report["seconds"], flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--cases", nargs="+")
    parser.add_argument("--jobs", type=int, default=1)
    args = parser.parse_args(argv)
    selected = read_manifest(args.manifest, args.cases)
    out = args.output.resolve()
    sdk = code()
    jobs = []
    for row in selected:
        target = out / (row["id"] + ".json")
        if any(out.is_relative_to(row[name]) for name in ("build", "seed")):
            parser.error("Reports must be outside frozen inputs and builds")
        if target.exists():
            parser.error(f"Refusing to overwrite {target}")
        jobs.append((row, target, sdk))
    out.mkdir(parents=True, exist_ok=True)
    if args.jobs == 1:
        for job in jobs:
            _run(job)
    else:
        with ProcessPoolExecutor(args.jobs) as pool:
            list(pool.map(_run, jobs))


if __name__ == "__main__":
    main()
