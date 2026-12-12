"""Read-only installation experiments on the current build, before editing a recipe."""

import math

from verification.analysis import current, read
from verification.connector_retention import withdraw
from verification.fixed import groups as link_groups
from verification.manufacturing.route import groups as print_groups
from verification.material import material_components
from verification.preflight import link_region
from verification.routes import replay, vec
from verification.solids import SurfaceDistances, solid, unit


def _split(body, point_mm, normal, gap_mm, allowed):
    """Remove a centred slab. The positive half is the proposed loose cover."""
    if type(gap_mm) not in (int, float) or not 0 < gap_mm < math.inf:
        raise ValueError("Supply a finite positive trial seam gap_mm")
    origin, axis = vec(point_mm), unit(normal)
    offset = float(origin @ axis)
    cap, rest = body.split_by_plane(axis, offset + gap_mm / 2)
    seam, base = rest.split_by_plane(axis, offset - gap_mm / 2)
    outside = seam - allowed
    for piece in (base, cap, seam, outside):
        if piece.status().name != "NoError" or not math.isfinite(piece.volume()):
            raise ValueError("Invalid trial split geometry")
    if any(piece.is_empty() or piece.volume() <= 0 for piece in (base, cap, seam)):
        raise ValueError("The trial seam must cut solid material and leave two sides")
    return base, cap, dict(
        point_mm=origin.tolist(),
        normal=axis.tolist(),
        gap_mm=gap_mm,
        base_components=len(material_components(base)),
        cover_components=len(material_components(cap)),
        cover_bounds_mm=list(cap.bounding_box()),
        removed_mm3=seam.volume(),
        outside_edit_region_mm3=max(0.0, outside.volume()),
        outside_bounds_mm=None if outside.is_empty() else list(outside.bounding_box()),
    )


def probe(meshes, plan, source, region, *, part, obstacle, insert=None,
          close_insert=None, point_mm=None, normal=None, gap_mm=None):
    """Test insertion with the obstacle present, absent and optionally split.

    Only the selected step and a subsequent closure are probed. The remaining
    prefix stays at rest. Neither a path result nor a seam is a design grant.
    """
    steps = plan["assembly"]
    co = print_groups(plan)
    by_name = {s["part"]: s for s in steps}
    for name in (part, obstacle):
        if not isinstance(name, str) or name not in by_name or name in co:
            raise ValueError("Select two individual loose prints, outside print_with units")
        if "thread" in by_name[name]:
            raise ValueError("Use the helical assembly check for threaded steps")
    step = by_name[part]
    installed = [
        name for s in steps[:steps.index(step)] for name in co.get(s["part"], [s["part"]])
    ]
    if obstacle not in installed:
        raise ValueError("The obstacle must be installed before the selected part")
    others = [name for name in installed if name != obstacle]
    bodies = {name: solid(meshes[name]) for name in [*installed, part]}
    distances = SurfaceDistances()
    route = step.get("route") if insert is None else None
    if route is None:
        direction = unit(step["insert"] if insert is None else insert)
        route = dict(segments=[], exit=(-direction).tolist())

    def access(names):
        return replay(part, route, names, bodies, distances)

    owner = plan["parts"][obstacle]
    out = dict(
        part=part, obstacle=obstacle, obstacle_link=owner, installed=installed,
        intact=access(installed), without_obstacle=access(others),
        scope=(
            "Conditional rigid sweeps with the other earlier parts seated. "
            "Closure assumes the target has seated. No automatic detours, edits, "
            "or permissions. Rebuild and verify the whole sequence, attachment, "
            "motion, appearance, preservation and fabrication independently."
        ),
    )
    split = (point_mm, normal, gap_mm)
    if any(v is not None for v in split):
        if any(v is None for v in split):
            raise ValueError("Supply point_mm, normal and gap_mm together")
        allowed = link_region(region, link_groups(source, plan)[owner])
        base, cap, cut = _split(bodies[obstacle], point_mm, normal, gap_mm, allowed)
        out["seam"] = cut
        bodies[obstacle] = base
        out["with_base"] = access(installed)
        # Use a private lookup key so no real print name can shadow the closure.
        closure = object()
        bodies[closure] = cap
        neighbours = [*installed, part]
        if close_insert is None:
            close_insert = -unit(normal)
    else:
        closure = obstacle
        neighbours = [*others, part]
        if close_insert is None:
            close_insert = by_name[obstacle].get("insert")
    if close_insert is None:
        out["closure"] = dict(state="unknown", reason="Specify an inward close_insert")
    else:
        direction = unit(close_insert)
        out["closure"] = dict(
            withdraw(closure, -direction, neighbours, bodies, distances),
            insert=direction.tolist(),
        )
    return out


def inspect(work, **args):
    """Require a current complete build. Never update the report or active recipe."""
    from ..range_witnesses import passed

    meshes, plan, source = current(work)
    report = read(work / "report.json")
    if not passed(report, "geometry"):
        raise ValueError("Resolve incomplete or intersecting geometry before probing access")
    result = probe(meshes, plan, source, read(work / "edit_region.json"), **args)
    return dict(result, revision=report["input_revision"])
