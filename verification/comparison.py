"""Host-side paired evaluation of archived ArtiAgent candidates."""

from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path
from .independent import data, save, preflight, freeze, build_hashes


def immutable(path, value):
    if path.exists():
        if data(path) != value:
            raise ValueError(f"Frozen input changed, use a fresh directory: {path}")
    else:
        save(path, value)


def prepare(index, out, *, freeze_fn=freeze, **options):
    rows = []
    for path in sorted(Path(index).glob("*/evaluation.json")):
        record = data(path)
        k = record["case"]
        contract = freeze_fn(path.parent / "session/seed", **options)
        immutable(out / k / "contract.json", contract)
        for i, m in enumerate(record["methods"]):
            b = (Path(index) / m["attempts"][-1]["build"]).resolve()
            rows.append(
                dict(
                    case=k,
                    title=record["title"],
                    method=m["method"],
                    directory=f"{k}/m{i}",
                    build=str(b),
                    files=build_hashes(b),
                    contract_sha256=contract["sha256"],
                )
            )
    if not rows:
        raise ValueError("No archived case/evaluation.json entries")
    immutable(out / "manifest.json", rows)
    return rows


def screen(job):
    out, row = job
    p = out / row["directory"] / "preflight.json"
    from .independent import preflight_digest

    if not p.exists() or data(p).get("preflight_engine") != preflight_digest():
        result = preflight(
            Path(row["build"]), data(out / row["case"] / "contract.json")
        )
        save(p, result)
    info = data(p)
    if any(info[k] != row[k] for k in ("files", "contract_sha256", "build")):
        raise ValueError(f"Stale preflight {p}")
    return row["directory"], info["geometry"], info["motion"], info["assembly"]


def parallel(fn, jobs, workers):
    with ProcessPoolExecutor(workers) as pool:
        futures = [pool.submit(fn, job) for job in jobs]
        for f in as_completed(futures):
            print(f.result(), flush=True)


def configure(job):
    from .independent import setup

    out, row = job
    d = out / row["directory"]
    base = data(d / "preflight.json")
    setup(d, Path(row["build"]), data(out / row["case"] / "contract.json"), base)
    return row["directory"], "configured"


def compare(index, out, workers=3, **options):
    from .independent import run_seed, summarize
    from .witness_view import gallery

    rows = prepare(index, out, **options)
    jobs = [(out, r) for r in rows]
    parallel(screen, jobs, workers)
    parallel(configure, jobs, workers)
    tasks = []
    for row in rows:
        d = out / row["directory"]
        for r in data(d / "contexts.json"):
            if r["state"] == "ready":
                tasks.extend(
                    (d, r["index"], s) for s in data(d / "contract.json")["seeds"]
                )
    parallel(run_seed, sorted(tasks, key=lambda t: t[2]), workers)
    result = []
    for row in rows:
        if build_hashes(Path(row["build"])) != row["files"]:
            raise ValueError("Frozen build changed during evaluation")
        result.append(dict(**row, **summarize(out / row["directory"])))
    save(out / "comparison.json", result)
    from .range_report import write_report
    range_rows = []
    for row in result:
        part = dict(case=row["case"], title=row["title"], method=row["method"],
                    directory=row["directory"], geometry=row["geometry"],
                    ranges=[j["motion_range"] for j in row["joints"]])
        save(out / "ranges" / part["directory"] / "range.json", part)
        range_rows.append(part)
    write_report(out / "ranges", range_rows)
    controls = [
        (out / r["directory"], j)
        for r in result
        for j in r["joints"]
        if j["fixed_mm"] is not None
        and j["lower_mm"] is not None
        and j["lower_mm"] > j["fixed_mm"] + 1e-6
    ]
    with ProcessPoolExecutor(workers) as pool:
        save(out / "lock_control.json", list(pool.map(lock_control, controls)))
    gallery(out)
    from .c2_report import report

    report(out)
    return dict(
        candidates=len(rows), searches=len(tasks), report=str(out / "README.md")
    )


def lock_control(job):
    """Repeat the same child trajectory with the connector in its original group."""
    from .finite_motion.benchmark import load_build
    from .finite_motion.multi_paths import MultiScene
    from .finite_motion.objective import metric

    d, joint = job
    result = data(d / joint["play_path"])
    witness, c = result["witness"], result["contract"]
    meshes, _, _ = load_build(Path(result["build"]))
    scene = MultiScene(meshes, c["moving"], c["origin_mm"], 1)
    path = [dict(child=v["child"]) for v in witness["path"] if "child" in v]
    replay = scene.recheck(path)
    if replay["status"] == "clear":
        replay["error"] = metric(c, replay["pose"]["child"])
    return dict(
        case=d.parent.name,
        method=d.name,
        joint=joint["joint"],
        connector=witness["connector"],
        pooled_mm=joint["lower_mm"],
        fixed_mm=joint["fixed_mm"],
        source=joint["play_path"],
        path=path,
        replay=replay,
    )
