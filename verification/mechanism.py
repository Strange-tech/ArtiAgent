"""Host-declared operating groups. A collision-free path is a kinematic claim only."""
from collections import defaultdict, deque

from .explore import coupled


def members(group):
    return [group["driver"], *group["followers"]]


def joint_index(groups):
    return {j: group for group in groups for j in members(group)}


def operating_paths(meshes, plan, source, groups, progress=None):
    """One simultaneous sweep per independent input, including stationary obstacles."""
    out = []
    for group in groups:
        if progress:
            progress("coupled/" + group["name"])
        try:
            result = coupled(meshes, plan, source, group["waypoints"])
        except (KeyError, ValueError, ArithmeticError, RuntimeError, TypeError) as e:
            result = dict(stage="coupled", status="unknown", reason=str(e), findings=[])
        result.update(mechanism=group["name"], driver=group["driver"],
                      followers=group["followers"], outputs=group["outputs"],
                      coupled_test=group["coupled_test"], segments=len(group["waypoints"])-1)
        out.append(result)
    return out


def interface_evidence(checks, plan, source, groups, meshes=None):
    """Require a path of measured fits for each indirect output coordinate.

    This tests connectivity of the interface *graph*. Only a driven contact
    experiment can show whether these interfaces transmit the intended motion.
    """
    owners = plan["parts"]
    if not any(g.get("virtual_outputs") for g in groups):
        return []
    # Ownership is an FK association, not a weld between separate printed parts.
    explicit = {step["part"] for step in plan.get("assembly", []) if "thread" in step}
    explicit.update(p["part"] for p in plan.get("pins", []))
    issues = []
    if meshes is not None:
        from .inventory import _body_parts
        main = _body_parts(meshes, plan, source, explicit, issues)
    else:
        candidates = defaultdict(list)
        for part, owner in owners.items():
            if part not in explicit:
                candidates[owner].append(part)
        main = {owner: parts[0] for owner, parts in candidates.items() if len(parts) == 1}
    graph = defaultdict(set)
    for row in checks:
        if row["stage"] == "interface" and row["status"] == "pass" and "parts" in row:
            a, b = row["parts"]
            graph[a].add(b)
            graph[b].add(a)
    joints = {j["name"]: j for j in source["joints"]}
    rows = []
    for group in groups:
        for name in group.get("virtual_outputs", []):
            j = joints[name]
            start, end = (plan.get("fused", {}).get(j[k], main.get(j[k])) for k in ("parent", "child"))
            todo = deque([[start]] if start and end and not issues else [])
            seen = {start}
            path = []
            while todo:
                chain = todo.popleft()
                if chain[-1] == end:
                    path = chain
                    break
                for n in sorted(graph[chain[-1]] - seen):
                    seen.add(n)
                    todo.append(chain + [n])
            rows.append(dict(stage="output_linkage", joint=name, mechanism=group["name"],
                             status="pass" if len(path) >= 2 else "unknown",
                             path=[owners[n] for n in path], part_path=path,
                             reason="Measured interface chain" if path else
                             "; ".join(issues) or "No measured interface chain between reference and output",
                             scope="Rest fit graph, not proof of transmission"))
    return rows


def summary(groups):
    return [{k:v for k,v in g.items() if k != "waypoints"} for g in groups]


def drive_settings(groups, source, *, bidirectional, timeout_s):
    """Only select actuators. All roles still have physical bodies and pose monitors."""
    passive = {j for group in groups for j in group["followers"]}
    drivers = [j["name"] for j in source["joints"]
               if j["type"] != "fixed" and j["name"] not in passive]
    limits = {g["driver"]: g["drive_limits"] for g in groups if g.get("drive_limits")}
    # Keep worker time for mesh setup, evidence writes and trial shutdown.
    count = len(drivers) * (2 if bidirectional else 1)
    return dict(drive_targets=drivers, drive_limits=limits,
                trial_timeout_s=.90 * timeout_s / max(1, count))


def tracking(groups, result):
    """Always account for every declared group, even when the engine is unavailable."""
    results = result.get("mechanism_tracking", {})
    rows = []
    for g in groups:
        name = g["name"]
        item = results.get(name, {})
        if item.get("status") == "pass" and (
            result.get("status") != "simulated" or result.get("bidirectional") is not True
            or g["driver"] not in result.get("drive_targets", [])
            or result.get("summary", {}).get(g["driver"]) != "traversed"
            or item.get("driver") != g["driver"]
        ):
            item = dict(item, status="unknown", reason="Bidirectional drive not demonstrated")
        rows.append(dict(stage="mechanism_tracking", mechanism=name, driver=g["driver"],
                         status=item.get("status", "unknown"),
                         reason=item.get("reason") or result.get("reason") or "See trial evidence",
                         findings=item.get("findings", [])))
    return rows
