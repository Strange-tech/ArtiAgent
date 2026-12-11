"""Collect completed independent checks and a compact record of every draft."""

from pathlib import Path
import csv, sys, hashlib, json
from examples.loop.study_results import (
    ARMS,
    NAMES,
    compare,
    choices,
    events,
    log,
    stage,
    save,
    read,
    archived,
)
from verification.independent import summarize


def builds(d):
    number = 0
    seen = {}
    for e in events(d):
        if e["op"] not in ("compile", "verify", "repair", "optimize"):
            continue
        result = e.get("result", {})
        for entry in result.get("trials", [result]) or [{}]:
            number += 1
            r = archived(d / "session", entry) if "report" in entry else {}
            motion = next(
                (x for x in r.get("checks", []) if x["stage"] == "motion_range"), {}
            )
            tasks = r.get("refinement", {}).get("tasks", [])
            checks = r.get("checks", [])
            meshes = {}
            if r:
                meshes = {
                    p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                    for p in Path(r["directory"]).glob("*.stl")
                }
            fingerprint = (
                hashlib.sha256(json.dumps(meshes, sort_keys=True).encode()).hexdigest()
                if meshes
                else ""
            )
            match = seen.get(fingerprint, "")
            if fingerprint:
                seen[fingerprint] = number
            yield dict(
                case=d.parent.name,
                arm=d.name,
                sequence=number,
                action=e["op"],
                reported=bool(r),
                report_sha256=entry.get("report_sha256", ""),
                exported_meshes_sha256=fingerprint,
                same_meshes_as_step=match,
                failed_render_parts=" ".join(
                    x["stage"].split("/", 1)[1]
                    for x in checks
                    if x["stage"].startswith("render/") and x["status"] == "fail"
                ),
                geometry=stage(r, "geometry"),
                coverage=motion.get("coverage", ""),
                nominal=motion.get("nominal_status", ""),
                range_in_session=motion.get("status", ""),
                assembly=stage(r, "assembly"),
                interfaces=stage(r, "interface"),
                preservation=stage(r, "preservation"),
                wall=stage(r, "wall_samples"),
                silhouette_pct=r.get("appearance", {}).get("silhouette_pct", ""),
                suggested_actions=" ".join(str(x.get("action", "")) for x in tasks),
                failed_installations=" ".join(
                    str(x.get("part", "?"))
                    for x in checks
                    if x["stage"] == "assembly" and x["status"] == "fail"
                ),
            )


def collect(root, partial=False):
    base = root.resolve() / "runs/study1"
    out = base / "held-out"
    compare(base)
    rows = []
    runs = []
    drafts = []
    for k in NAMES:
        for arm in ARMS:
            d = base / k / arm
            file = out / (k + "-" + arm + ".csv")
            if not file.exists():
                if partial:
                    continue
                raise ValueError("Missing replay " + str(d))
            evidence = choices(d)
            with file.open() as f:
                pair = list(csv.DictReader(f))
            assert [x["selection"] for x in pair] == ["first", "selected"]
            for x in pair:
                label = x["selection"]
                assert (x["case"], x["arm"]) == (k, arm)
                x.update(
                    session_range="",
                    fixed_excess_lower="",
                    fixed_excess_upper="",
                    free_hardware_excess_lower="",
                    free_hardware_excess_upper="",
                )
                if x["availability"] == "assessed":
                    target = out / k / arm / label
                    assert Path(read(target / "preflight.json")["build"]) == Path(
                        evidence[label]["directory"]
                    )
                    # Recheck file and engine hashes before trusting cached search evidence.
                    s = summarize(target)
                    motion = s["joints"][0]["motion_range"]
                    x["session_range"] = stage(evidence[label], "motion_range")
                    scale = 180 / 3.141592653589793 if x["unit"] == "deg" else 1
                    for side in ("lower", "upper"):
                        found = []
                        for key in ("escape", "tree_overtravel"):
                            hit = (motion.get(key) or {}).get(side) or {}
                            if hit.get("extra") is not None:
                                found.append(hit["extra"] * scale)
                        if found:
                            x["fixed_excess_" + side] = max(found)
                        hit = (motion.get("free_connector_overtravel") or {}).get(
                            side
                        ) or {}
                        if hit.get("extra") is not None:
                            x["free_hardware_excess_" + side] = hit["extra"] * scale
                    assert (s["geometry"], s["assembly"], s["range_status"]) == (
                        x["geometry"],
                        x["assembly"],
                        x["range"],
                    )
            rows.extend(pair)
            runs.append(log(d))
            drafts.extend(builds(d))
    if not rows:
        raise ValueError("No completed pairs")
    for name, data in [
        ("comparison", rows),
        ("sessions", runs),
        ("iterations", drafts),
    ]:
        save(out / (name + ".csv"), data)
    print(len(runs), "sessions", len(drafts), "build requests")


if __name__ == "__main__":
    collect(Path(sys.argv[1]), "--partial" in sys.argv)
