"""Replay declared installation paths, then screen pin withdrawal."""

import manifold3d as md
from .manufacturing.route import groups
from .connector_retention import axial_checks
from .routes import approach
from .solids import unit
from .thread_motion import check_thread


def check_assembly(meshes, plan, solids, distances, *, progress=None):
    checks = []

    def add(stage, status, **details):
        checks.append(dict(stage=stage, status=status, **details))

    owners = plan["parts"]
    steps = plan.get("assembly", [])
    co = groups(plan)
    if not steps:
        add("assembly", "unknown", reason="No insertion sequence supplied")
    else:
        if sorted(n for s in steps for n in co.get(s["part"], [s["part"]])) != sorted(solids):
            raise ValueError("Assembly must contain every output exactly once")
        if len(steps) == 1:
            add("assembly", "pass", scope="One build unit, no post-print insertion required", parts=co.get(steps[0]["part"], [steps[0]["part"]]))
        installed = []
        for i, step in enumerate(steps, 1):
            name = step["part"]
            if progress:
                progress(f"assembly/{i}-of-{len(steps)}/{name}")
            members = co.get(name, [name])
            if len(members) > 1 and "thread" in step:
                add("assembly", "unknown", part=name, reason="Threaded installation of a co-printed unit is unsupported")
            elif "thread" in step:
                if not installed:
                    raise ValueError(
                        "The first assembly step cannot be a screw operation"
                    )
                checks.extend(
                    check_thread(step, installed, owners, meshes, solids, distances)
                )
            elif installed:
                obstacles = solids
                if len(members) > 1:
                    moving = md.Manifold.batch_boolean([solids[n] for n in members], md.OpType.Add)
                    obstacles = {**solids, name: moving}
                result = approach(
                    step, -unit(step["insert"]), installed, obstacles, distances
                )
                add(
                    "assembly",
                    {"clear": "pass", "blocked": "fail", "unknown": "unknown"}[
                        result["state"]
                    ],
                    part=name,
                    insertion=step["insert"],
                    **result,
                )
            installed.extend(members)

    return checks + axial_checks(plan, solids, distances)
