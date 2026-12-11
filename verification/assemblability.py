"""Replay declared installation paths, then screen pin withdrawal."""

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
    if not steps:
        add("assembly", "unknown", reason="No insertion sequence supplied")
    else:
        if sorted(s["part"] for s in steps) != sorted(solids):
            raise ValueError("Assembly must contain every output exactly once")
        if len(steps) == 1:
            add("assembly", "pass", scope="One physical part, no insertion required")
        installed = []
        for i, step in enumerate(steps, 1):
            name = step["part"]
            if progress:
                progress(f"assembly/{i}-of-{len(steps)}/{name}")
            if "thread" in step:
                if not installed:
                    raise ValueError(
                        "The first assembly step cannot be a screw operation"
                    )
                checks.extend(
                    check_thread(step, installed, owners, meshes, solids, distances)
                )
            elif installed:
                result = approach(
                    step, -unit(step["insert"]), installed, solids, distances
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
            installed.append(name)

    return checks + axial_checks(plan, solids, distances)
