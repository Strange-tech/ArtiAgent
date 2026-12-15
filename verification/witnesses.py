"""Session-local, content-addressed evidence for replayed motion paths."""
import json
import re
from pathlib import Path

from verification.incremental import digest, key
from verification.finite_motion.search import group, replay_path


def record(root, build, source, finding):
    joint = next(j for j in source["joints"] if j["name"] == finding["joint"])
    data = dict(finding, origin_mm=joint["origin_mm"], parent=joint["parent"],
                child=joint["child"], revision=build["input_revision"],
                build=str(Path(build["directory"]).resolve().relative_to(root.resolve())),
                session=key(json.loads((root/"manifest.json").read_text())))
    token = key(data)
    directory = root/"witnesses"
    directory.mkdir(exist_ok=True)
    (directory/(token+".json")).write_text(json.dumps(data, allow_nan=False))
    result = dict(witness_id=token, joint=joint["name"], kind=data["kind"],
                  parent=joint["parent"], child=joint["child"])
    if data["kind"] == "mechanism_tracking":
        result.update({k: data[k] for k in (
            "mechanism", "driver", "direction", "frame", "signal", "measurement_only", "error"
        )})
    elif data.get("measurement_only"):
        result.update(measurement_only=True, lower_mm=data["error"]["lower_mm"])
    return result


def collect(root, report, source):
    from .range_witnesses import witnesses
    findings = list(witnesses(report, source))
    for joint, detour in report.get("draft_detours", {}).items():
        for side in ("lower", "upper"):
            hit = detour.get(side) or {}
            if hit.get("status") == "fail" and (hit.get("replay") or {}).get("status") == "clear":
                findings.append(dict(joint=joint, side=side, kind="detour", path=hit["path"]))
    if report.get("independent_c2"):
        findings.extend(independent_findings(report))
    findings.extend(tracking_findings(root, report, source))
    for row in report["checks"]:
        check = row.get("search", {}) if row["stage"] == "physical" else row
        if row["stage"] not in ("search","physical") or check.get("status") != "fail":
            continue
        witness = check.get("witness") or {}
        if witness.get("path"):
            findings.append(dict(joint=check["joint"], kind="off_axis", path=witness["path"],
                                 contract=check["contract"], error=witness.get("error")))
    return [record(root, report, source, finding) for finding in findings]


def _tracking_archive(root, directory, expected=None):
    """Bind each pose to the original input path, body mapping and raw trials."""
    from synthesis.mechanisms import resolve_mechanisms

    directory = directory.resolve()
    directory.relative_to(root.resolve())
    files = ("source.json", "constraints.json", "dynamics/inputs.json", "dynamics/trials.json")
    payload, hashes = [], {}
    for name in files:
        path = (directory / name).resolve()
        path.relative_to(directory)
        raw = path.read_bytes()
        hashes[name] = digest(raw)
        if expected is not None and hashes[name] != expected.get(name):
            raise ValueError("Tracking evidence provenance mismatch for " + name)
        payload.append(json.loads(raw))
    source, host, spec, result = payload
    groups = {g["name"]: g for g in resolve_mechanisms(source, host)}
    return hashes, source, groups, spec, result["trials"]


def tracking_findings(root, report, source):
    """Register only samples reproduced from the archived free-body poses."""
    tracking = (report.get("physical_simulation") or {}).get("mechanism_tracking", {})
    if not any(row.get("witnesses") for row in tracking.values()):
        return
    from .mechanism_trace import compare_trajectories

    hashes, original, groups, spec, trials = _tracking_archive(root, Path(report["directory"]))
    if original != source:
        raise ValueError("Tracking source differs from session source")
    for name, row in tracking.items():
        if not row.get("witnesses"):
            continue
        reproduced = compare_trajectories(original, groups[name], spec, trials)["witnesses"]
        for sample in row["witnesses"]:
            if sample not in reproduced:
                raise ValueError("Tracking witness differs from archived measurement")
            yield dict(sample, archive_sha256=hashes)


def independent_findings(report):
    """Preserve replayable measurements separately from explicit violations."""
    from verification.independent import verified

    directory = Path(report["directory"]) / "independent"
    for row in report["independent_c2"]["joints"]:
        for run in row["runs"]:
            result = json.loads((directory / run["path"]).read_text())
            contract = result["contract"]
            for scope in result["scopes"]:
                lower = verified(scope)
                if lower is None:
                    continue
                witness = scope["witness"]
                connector = scope.get("connector")
                context = dict(joint=row["joint"], seed=run["seed"], connector=connector,
                               scope="free_hardware" if connector else "fixed_group", contract=contract)
                limit = contract["tolerance_mm"]
                if (limit is None and lower > 0) or (limit is not None and lower > limit):
                    yield dict(context, kind="independent_play", path=witness["path"],
                               measurement_only=limit is None,
                               error=witness["error"], crossing=witness.get("crossing"))
                key = "free_connector_overtravel" if connector else "tree_overtravel"
                for side, hit in row.get("motion_range", {}).get(key, {}).items():
                    if hit["file"] == run["path"] and hit["connector"] == connector:
                        yield dict(context, kind="independent_range", side=side, travel=hit["travel"],
                                   path=witness["path"][:hit["vertex"]])


def locate(root, witness_id):
    if not isinstance(witness_id, str) or not re.fullmatch("[0-9a-f]{64}", witness_id):
        raise ValueError("Expected a witness_id from this session")
    f = root/"witnesses"/(witness_id+".json")
    if not f.is_file():
        raise ValueError("Unknown witness_id in this session")
    data = json.loads(f.read_text())
    if key(data) != witness_id or data["session"] != key(json.loads((root/"manifest.json").read_text())):
        raise ValueError("Witness provenance mismatch")
    return data


def replay(w, data):
    if data["kind"] == "mechanism_tracking":
        from .mechanism_trace import replay_witness

        # A measured frame belongs to its original trial even after a revision.
        root = w.parent
        try:
            data = locate(root, key(data))
            _, source, groups, spec, trials = _tracking_archive(
                root, root / data["build"], data["archive_sha256"]
            )
            result = replay_witness(source, groups[data["mechanism"]], spec, trials, data)
            return dict(result, revision=data["revision"])
        except (OSError, ValueError, KeyError, TypeError) as exc:
            return dict(status="unknown", reason=str(exc))
    from verification.analysis import current
    meshes, plan, source = current(w)
    if data["kind"] in ("independent_play", "independent_range"):
        from verification.finite_motion.multi_paths import MultiScene
        from verification.finite_motion.new_search import replay as replay_independent
        from verification.range_escape import path_travel

        contract = data["contract"]
        joint = next(j for j in source["joints"] if j["name"] == data["joint"])
        moving = group(plan, source, joint, None)
        connector = data["connector"]
        if connector:
            old = json.loads((w.parent/data["build"]/"plan.json").read_text())["parts"]
            if connector not in meshes or plan["parts"][connector] != old[connector]:
                return dict(status="unknown", reason="Independent connector correspondence unavailable")
        scene = MultiScene(meshes, moving, joint["origin_mm"], 0, connector)
        checked = replay_independent(contract, scene, data["path"])
        if checked["status"] == "clear" and data["kind"] == "independent_range":
            checked["travel"] = path_travel(joint, data["path"])[-1]
        return checked
    if data["kind"] != "off_axis":
        from .range_witnesses import replay as replay_range
        return replay_range(meshes, plan, source, [data])[0]
    c = data["contract"]
    spec = next(j for j in source["joints"] if j["name"] == data["joint"])
    old_plan = json.loads((w.parent/data["build"]/"plan.json").read_text())
    if set(c["moving"]) != group(old_plan,source,spec,None):
        raise ValueError("Custom group: cannot infer connector correspondence across revisions")
    return replay_path(meshes,plan,source,data["joint"],data["path"],c["landmarks_mm"],
                       c["tolerance_mm"],allowed_rad=c["allowed_rad"])


def repair_arguments(w, data):
    from verification.analysis import current, read
    import numpy as np
    import trimesh
    report = read(w/"report.json")
    if report["input_revision"] != data["revision"]:
        raise ValueError("Recompile and use the new finding for repair. Old IDs remain valid for replay.")
    meshes, plan, _ = current(w)
    targets = [n for n in meshes if plan["parts"][n] == data["parent"]]
    if not targets:
        raise ValueError("No print represents the source parent. Inspect the witness and edit locally.")
    center = np.asarray([data["origin_mm"]])
    target = min(targets,key=lambda n: (trimesh.proximity.closest_point_naive(meshes[n],center)[1][0],n))
    return dict(joint=data["joint"],target=target)
