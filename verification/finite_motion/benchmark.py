"""Development benchmark on existing geometry, with separate kinematic and solid tests."""

import csv
import json
import time
from collections import Counter

import numpy as np
import trimesh

from modeling.export import save

from ..explore import play
from ..solids import load_volume, solid
from .dataset import import_asset, link_meshes
from .paths import edge, recheck, rest_issues, transform
from .pose_error import landmarks, pose_error
from .search import metric, search


def read(p):
    return json.loads(p.read_text())


def source_points(work, source, child, boxes=()):
    vertices = np.vstack(
        [
            trimesh.load(
                work / "inputs" / (v["module"] + ".stl"), force="mesh"
            ).vertices
            for v in source["links"][child]["visuals"]
        ]
    )
    return landmarks(vertices, boxes)


def controls(j, pts, tol):
    """Synthetic poses test the metric only. No assertion of reachability."""
    p, z = np.asarray(j["origin_mm"]), np.asarray(j["axis"])
    angle = float(np.mean(j["limits"]) + 0.2 * np.ptp(j["limits"]))
    normal = transform(np.eye(4), p, edge(z * angle, np.zeros(3)))
    axial_mm = 1.5 if tol is None else 1.5 * tol
    drift = transform(normal, p, edge(np.zeros(3), z * axial_mm))

    def error(t, allowed):
        return pose_error(pts, p, z, t, allowed)

    tests = dict(normal=error(normal, j["limits"]), axial=error(drift, j["limits"]))
    ok = (
        tests["normal"]["upper_mm"] < 2e-6
        and abs(tests["axial"]["upper_mm"] - axial_mm) < 2e-6
    )
    if np.ptp(j["limits"]) < 2 * np.pi - 0.1:
        beyond = transform(np.eye(4), p, edge(z * (j["limits"][1] + 0.05), np.zeros(3)))
        tests.update(
            hard_stop=error(beyond, j["limits"]),
            free_spin=error(beyond, [-np.pi, np.pi]),
        )
        ok = (
            ok
            and tests["hard_stop"]["lower_mm"] > 0
            and tests["free_spin"]["upper_mm"] < 2e-6
        )
    return dict(status="pass" if ok else "fail", synthetic_only=True, tests=tests)


def nominal_samples(meshes, moving, joint):
    """Examples of interference on the prescribed path, never a coverage pass."""
    bodies = {n: solid(m) for n, m in meshes.items()}
    lo, hi = joint["limits"]
    angles = sorted(set([lo, hi, *[a for a in (-0.05, 0.05) if lo <= a <= hi]]))
    rows = []
    for angle in angles:
        rot = np.asarray(joint["axis"]) * angle
        pose = transform(
            np.eye(4), np.asarray(joint["origin_mm"]), edge(rot, np.zeros(3))
        )
        overlaps = []
        for a in moving:
            for b in sorted(set(bodies) - set(moving)):
                cut = bodies[a].transform(pose[:3]) ^ bodies[b]
                if cut.status().name != "NoError" or not np.isfinite(cut.volume()):
                    raise ValueError("Failed nominal intersection query")
                if cut.volume() > 1e-8:
                    overlaps.append(dict(parts=[a, b], volume_mm3=cut.volume()))
        rows.append(dict(angle_rad=angle, intersections=overlaps))
    return rows


def evaluate(meshes, plan, source, args, baseline=False):
    start = time.monotonic()
    result = search(meshes, plan, source, **args)
    result["seconds"] = time.monotonic() - start
    c = result["contract"]
    witness = result["witness"]
    if witness:
        check = recheck(meshes, c["moving"], c["origin_mm"], witness["path"])
        if check["status"] == "clear":
            check["error"] = metric(c, check["pose"])
            if abs(check["error"]["lower_mm"] - result["lower_bound_mm"]) > 2e-6:
                raise ValueError("Replay endpoint differs")
        result["replay"] = check
        if check["status"] != "clear":
            result.update(status="unknown", reason="replay_unresolved")
    if baseline and result.get("rest_nearest", {}).get("gap_mm", 1.0) <= 1e-6:
        result["legacy_54"] = dict(
            status="skipped",
            reason="Legacy positive-gap probes cannot certify sliding from contact",
        )
    elif baseline:
        result["legacy_54"] = play(
            meshes,
            plan,
            source,
            c["joint"],
            c["tolerance_mm"],
            moving=c["moving"],
            landmarks=c["landmarks_mm"],
        )
    return result


def summary_row(name, j, scope, control, r):
    w = r.get("witness") or {}
    return dict(
        asset=name,
        joint=j["name"],
        kind=j["type"],
        scope=scope,
        metric=control,
        status=r["status"],
        reason=r.get("reason"),
        lower_mm=r.get("lower_bound_mm"),
        queries=r.get("distance_queries"),
        segments=len(w.get("path", [])),
        replay=r.get("replay", {}).get("status"),
        legacy_mm=r.get("legacy_54", {}).get("lower_bound_mm"),
    )


def batch(dataset, work, tolerance_mm=None, budget=16000, seed=0, baseline=False):
    archives = sorted(dataset.resolve().glob("*.tar.gz"))
    if not archives:
        raise ValueError("No local .tar.gz assets")
    work = work.resolve()
    work.mkdir(parents=True, exist_ok=True)
    rows, errors, issues = [], {}, {}
    for archive in archives:
        name = archive.name[:-7]
        folder = work / "assets" / name
        try:
            src = import_asset(archive, folder)
            meshes, bad = link_meshes(folder / "prepared", src)
            clashes = rest_issues({n: solid(m) for n, m in meshes.items()})
            issues[name] = dict(invalid_links=bad, intersections=clashes)
            save(folder / "preflight.json", issues[name])
            owners = {n: n for n in src["links"]}
            for i, j in enumerate(src["joints"]):
                if j["type"] == "fixed":
                    continue
                if j["type"] == "prismatic":
                    rows.append(
                        summary_row(
                            name,
                            j,
                            "assembly",
                            None,
                            dict(status="skipped", reason="prismatic"),
                        )
                    )
                    continue
                record = dict(joint=j)
                try:
                    pts = source_points(folder / "prepared", src, j["child"])
                    record["landmarks_mm"] = pts
                    record["controls"] = controls(j, pts, tolerance_mm)
                    args = dict(
                        joint=j["name"],
                        tolerance_mm=tolerance_mm,
                        landmarks_mm=pts,
                        budget=budget,
                        seed=seed,
                    )
                    if bad or clashes:
                        r = dict(
                            status="blocked",
                            reason="invalid_link" if bad else "rest_intersection",
                        )
                    else:
                        r = evaluate(meshes, dict(parts=owners), src, args, baseline)
                        record["nominal_samples"] = nominal_samples(
                            meshes, r["contract"]["moving"], j
                        )
                    record["assembly"] = r
                    rows.append(
                        summary_row(
                            name, j, "assembly", record["controls"]["status"], r
                        )
                    )
                    pair = {j["parent"], j["child"]}
                    if (
                        (bad or clashes)
                        and pair <= meshes.keys()
                        and not any(set(x["parts"]) == pair for x in clashes)
                    ):
                        sub = {n: meshes[n] for n in sorted(pair)}
                        diagnostic = evaluate(
                            sub,
                            dict(parts={n: n for n in sub}),
                            dict(joints=[j]),
                            args,
                            baseline,
                        )
                        record["pair_only"] = diagnostic
                        rows.append(summary_row(name, j, "pair_only", None, diagnostic))
                except (ValueError, RuntimeError, KeyError, OSError, TypeError) as exc:
                    record["error"] = str(exc)
                    scope = "pair_only" if "assembly" in record else "assembly"
                    rows.append(
                        summary_row(
                            name,
                            j,
                            scope,
                            record.get("controls", {}).get("status"),
                            dict(status="error", reason=str(exc)),
                        )
                    )
                save(folder / f"joint-{i:02}.json", record)
        except (ValueError, RuntimeError, KeyError, OSError, TypeError) as exc:
            errors[name] = str(exc)
    if rows:
        with (work / "joints.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
    main = [r for r in rows if r["scope"] == "assembly"]
    summary = dict(
        archives=len(archives),
        errors=errors,
        preflight=issues,
        settings=dict(
            tolerance_mm=tolerance_mm, budget=budget, seed=seed, baseline=baseline
        ),
        counts=dict(Counter(r["status"] for r in main)),
        metric=dict(Counter(r["metric"] for r in main if r["metric"])),
        kinds=dict(Counter(r["kind"] for r in main)),
        rows=rows,
        scope="URDF visual meshes in original scale. One moving subtree. Full-turn allowed. Synthetic metric controls do not imply reachability. Pair-only excludes other geometry. No global pass.",
    )
    save(work / "summary.json", summary)
    return dict(
        report=str(work / "summary.json"),
        **{k: summary[k] for k in ("archives", "errors", "counts", "metric", "kinds")},
    )


def load_build(d):
    plan, src = read(d / "plan.json"), read(d / "source.json")
    return {n: load_volume(d / (n + ".stl"))[0] for n in plan["parts"]}, plan, src


def benchmark_build(build, output, args, baseline=False):
    meshes, plan, src = load_build(build)
    r = evaluate(meshes, plan, src, args, baseline)
    r["build"] = str(build.resolve())
    output.parent.mkdir(parents=True, exist_ok=True)
    save(output, r)
    return dict(
        report=str(output),
        status=r["status"],
        lower_mm=r["lower_bound_mm"],
        replay=r.get("replay", {}).get("status"),
    )


def travel(build, joint, moving, angles):
    """Compare free and stopped interpretations of the same reachable endpoints."""
    meshes, plan, src = load_build(build)
    j = next(j for j in src["joints"] if j["name"] == joint)
    pts = np.vstack(
        [meshes[n].vertices for n in moving if plan["parts"][n] == j["child"]]
    )
    rows = []
    for angle in angles:
        path = [edge(np.asarray(j["axis"]) * angle, np.zeros(3))]
        check = recheck(meshes, moving, j["origin_mm"], path)
        row = dict(
            build=str(build.resolve()),
            joint=joint,
            moving=moving,
            angle=angle,
            replay=check,
        )
        if check["status"] == "clear":
            args = (pts, j["origin_mm"], j["axis"], check["pose"])
            row.update(
                free=pose_error(*args),
                hard=pose_error(*args, j["limits"]),
                limits=j["limits"],
            )
        rows.append(row)
    return rows
