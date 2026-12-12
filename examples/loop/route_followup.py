"""Separate post-study diagnostic. Keep every scored mesh, seat, order and thread fixed."""

import copy, hashlib, json, sys
from pathlib import Path
from examples.loop.study_results import choices, read, ARMS, NAMES
from verification.assemblability import check_assembly
from verification.solids import load_volume, solid, SurfaceDistances


def hashes(b):
    return {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in b.glob("*.stl")}


def follow(d, out):
    out.mkdir(parents=True, exist_ok=True)
    r = choices(d)["selected"]
    if not r:
        return
    before = [x for x in r["checks"] if x["stage"] == "assembly"]
    failed = {x["part"] for x in before if x["status"] == "fail" and x.get("part")}
    if not failed:
        return
    b = Path(r["directory"])
    h = hashes(b)
    plan = read(b / "plan.json")
    meshes = {n: load_volume(b / (n + ".stl"))[0] for n in plan["parts"]}
    bodies = {n: solid(m) for n, m in meshes.items()}

    def check(p):
        return [
            x
            for x in check_assembly(meshes, p, bodies, SurfaceDistances())
            if x["stage"] == "assembly"
        ]

    trial = copy.deepcopy(plan)
    for s in trial["assembly"]:
        if s["part"] in failed:
            s["auto_route"] = True
    search = check(trial)
    explicit = copy.deepcopy(plan)
    for s in explicit["assembly"]:
        if s["part"] not in failed:
            continue
        row = next(x for x in search if x["part"] == s["part"])
        route = row.get("approach", row).get("route")
        if row["status"] == "pass" and route:
            s.pop("auto_route", None)
            s["route"] = route
    replay = check(explicit)
    assert hashes(b) == h
    key = d.parent.name + "-" + d.name
    record = dict(
        scope="Post-study access search with unchanged parts and order. No new model generation. Excluded from paired scores. No force, tool access, support, strength or print verdict.",
        meshes=h,
        before=before,
        search=search,
        replay=replay,
        assembly=explicit["assembly"],
    )
    (out / (key + ".json")).write_text(json.dumps(record, indent=2) + "\n")
    print(key, [(x.get("part"), x["status"]) for x in replay], flush=True)


if __name__ == "__main__":
    root = Path(sys.argv[1]).resolve()
    for k in sys.argv[2:] or NAMES:
        for arm in ARMS:
            follow(root / "runs/study1" / k / arm, root / "route-followup")


def check_development(root):
    """Compare refinement suggestions to the paths replayed in the separate diagnostic."""
    from verification.refinement.assembly_feedback import diagnose

    d = root / "runs/study1/12/guided"
    r = choices(d)["selected"]
    b = Path(r["directory"])
    plan = read(b / "plan.json")
    meshes = {n: load_volume(b / (n + ".stl"))[0] for n in plan["parts"]}
    advice = diagnose(r, meshes, plan)
    changes = {
        x["part"]: x["proposed_step"]
        for x in advice["access"]
        if x["state"] == "candidate"
    }
    steps = [changes.get(s["part"], s) for s in plan["assembly"]]
    out = root / "route-followup"
    reviewed = read(out / "12-guided.json")
    assert hashes(b) == reviewed["meshes"] and steps == reviewed["assembly"]
    assert all(x["status"] == "pass" for x in reviewed["replay"])
    (out / "12-development-advice.json").write_text(json.dumps(advice, indent=2) + "\n")
    (out / "12-plan-candidate.json").write_text(
        json.dumps(dict(plan, assembly=steps), indent=2) + "\n"
    )
    print("refinement reproduced both independently replayed assembly routes")
