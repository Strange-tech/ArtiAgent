"""Combine independent checks and mark unavailable assembly evidence explicitly."""

from .assemblability import check_assembly
from .geometry import check_geometry
from .manufacturability import print_checks
from .motion_coverage import check_motion
from .motion_range import evaluate_ranges, policies, unavailable
from .solids import SurfaceDistances, solid


def inspect(meshes, plan, source, *, partial=False, cache=None, progress=None,
            range_rules=None, full=False, mechanisms=()):
    solids = {n: solid(m) for n, m in meshes.items()}
    distances = SurfaceDistances(cache)
    owners = plan["parts"]
    checks = check_geometry(solids, distances, plan, partial, progress)

    def add(stage, status, **details):
        checks.append(dict(stage=stage, status=status, **details))

    rules = policies(source) if range_rules is None else range_rules
    if partial:
        checks.extend(unavailable(source, rules, "Incomplete assembly"))
        for stage in ("assembly", "motion", "retention", "preservation"):
            add(
                stage,
                "unknown",
                reason="Incomplete assembly. Missing one or more rendered parts.",
            )
        if progress:
            progress("print_screening")
        return checks + print_checks(meshes, plan)

    if mechanisms:
        from .mechanism import interface_evidence
        checks.extend(interface_evidence(checks, plan, source, mechanisms, meshes))
    motions = check_motion(meshes, owners, source, solids, distances, progress=progress,
                           joint_stages=plan.get("joint_stages"), mechanisms=mechanisms)
    checks.extend(motions)
    geometry = next(c["status"] for c in checks if c["stage"] == "geometry")
    checks.extend(evaluate_ranges(meshes, owners, source, solids, distances, motions,
                                 rules, geometry=geometry, full=full, progress=progress))
    checks.extend(check_assembly(meshes, plan, solids, distances, progress=progress))
    if progress:
        progress("print_screening")
    return checks + print_checks(meshes, plan)
