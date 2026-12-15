"""C2 rigid sweep of a bounded product of translation and rotation intervals."""

from collections import deque
from itertools import product
from pathlib import Path

import numpy as np
from trimesh.transformations import rotation_matrix

from synthesis.dof import MULTI, validate_chart

from .contract import data
from .sweep_envelopes import adaptive_clearance
from .finite_motion.search import group
from .solids import SurfaceDistances, load_volume, solid

_SCOPE = (
    "One moving subtree, all other joints seated. Clear requires a gap bound over the "
    "full coordinate box. A collision is an obstructed target pose. No claims about "
    "passive guidance, overtravel, loads, flexures, retention or assembly."
)


def transform(joint, coordinates):
    """Apply ordered intrinsic rotations at the pivot, then world translations."""
    pivot = np.asarray(joint["origin_mm"])
    R = np.eye(3)
    shift = np.zeros(3)
    for value, axis, unit in zip(
        coordinates, joint["axes"], joint["coordinate_units"], strict=True
    ):
        if unit == "rad":
            R = R @ rotation_matrix(value, axis)[:3, :3]
        else:
            shift += value * np.asarray(axis)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = pivot - R @ pivot + shift
    return T


def scalar_factors(joint):
    """Equivalent ordered controls for playback and simultaneous path checking."""
    if joint["type"] not in MULTI:
        return [joint]
    axes, limits = validate_chart(joint)
    return [
        dict(
            name=(joint["name"], i),
            type="prismatic" if unit_name == "mm" else "revolute",
            axis=axes[i].tolist(),
            origin_mm=joint["origin_mm"],
            limits=limits[i].tolist(),
        )
        for i, unit_name in enumerate(joint["coordinate_units"])
    ]


def samples(joint, samples_per_axis=3):
    """Include mixed corners, rest and all single-coordinate sweeps without a dense grid."""
    _, limits = validate_chart(joint)
    points = dict.fromkeys(product(*[(0.0, lo, hi) for lo, hi in limits]))
    for i, (lo, hi) in enumerate(limits):
        for value in np.linspace(lo, hi, samples_per_axis):
            q = np.zeros(len(limits))
            q[i] = value
            points[tuple(q)] = None
    return [list(map(float, q)) for q in points]


def validate_stages(plan, source):
    """Intermediate carriers may only follow a strict coordinate prefix."""
    table = plan.get("joint_stages", {})
    charts = {j["name"]: j for j in source["joints"] if j["type"] in MULTI}
    if not isinstance(table, dict) or set(table) - charts.keys():
        raise ValueError("joint_stages must be keyed by a multi-coordinate joint name")
    for name, stages in table.items():
        j = charts[name]
        parts = {n for n, owner in plan["parts"].items() if owner == j["child"]}
        if (
            not isinstance(stages, dict)
            or set(stages) - parts
            or not parts - stages.keys()
            or any(type(k) is not int or not 0 < k < len(MULTI[j["type"]]) for k in stages.values())
        ):
            raise ValueError(f"{name} needs child-owned intermediate parts and a full-motion child")


def _envelope(joint, moving, fixed, limits):
    """Sufficient separation of all boundary triangles over a coordinate box.

    A rotation preserves distance from the pivot. For an axial or planar pair
    it also preserves axial projection and distance to the axis. This can
    certify a concentric fit without tessellating the entire parameter box.
    """
    axis = np.array(joint["axes"][-1], float)
    axis /= np.linalg.norm(axis)

    def points(body):
        mesh = body.to_mesh64()
        return mesh.vert_properties[mesh.tri_verts, :3] - joint["origin_mm"]

    def tilted(triangles, tilt):
        r = np.linalg.norm(triangles, axis=2).max(axis=1)
        if tilt >= np.pi / 2:
            return -r, r, r
        z = triangles @ axis
        dz = np.linalg.norm(triangles - z[..., None] * axis, axis=2) * np.sin(tilt)
        lo = (np.minimum(z, z * np.cos(tilt)) - dz).min(axis=1)
        hi = (np.maximum(z, z * np.cos(tilt)) + dz).max(axis=1)
        return lo, hi, r

    a, b = points(moving), points(fixed)
    zb = b @ axis
    axial = joint["type"] in {"cylindrical", "planar"}
    if axial:
        za = a @ axis
        radial = a - za[..., None] * axis
        # T @ R. An affine coordinate box has its largest translation
        # projection and transverse norm at (possibly different) corners.
        steps = np.array([q[:-1] for q in product(*limits)]) @ np.array(joint["axes"][:-1])
        z = steps @ axis
        dr = np.linalg.norm(steps - z[:, None] * axis, axis=1).max()
        low, high = za.min(axis=1) + z.min(), za.max(axis=1) + z.max()
        bound = np.linalg.norm(radial, axis=2).max(axis=1) + dr
        b = b - zb[..., None] * axis
    else:
        # Rotation about the rightmost intrinsic axis cannot change z or
        # transverse radius. Other rotations tilt it by at most their sum.
        tilt = np.abs(limits[:-1]).max(axis=1).sum()
        low, high, bound = tilted(a, tilt)

    # Any unit projection lower-bounds radius. A different normal per
    # triangle also bounds the interior, unlike its minimum vertex radius.
    def support(normal):
        normal /= np.maximum(1e-12, np.linalg.norm(normal, axis=1, keepdims=True))
        return np.einsum("ijk,ik->ij", b, normal).min(axis=1)

    inner = support(b.mean(axis=1)).clip(min=0)
    if not axial:
        normal = np.cross(b[:, 1] - b[:, 0], b[:, 2] - b[:, 0])
        normal *= np.sign((b[:, 0] * normal).sum(axis=1, keepdims=True))
        inner = np.maximum(inner, support(normal))
    # A triangulated annulus or a cut socket can have asymmetric triangles.
    # The nearest point of each projected edge suggests a tighter ray.
    for k in range(3):
        x = b[:, k]
        d = b[:, k - 1] - x
        u = -(x * d).sum(axis=1) / np.maximum(1e-20, (d * d).sum(axis=1))
        inner = np.maximum(inner, support(x + d * u.clip(0, 1)[:, None]))
    floor, roof = zb.min(axis=1), zb.max(axis=1)
    # A through-bore can span the entire ball and stem in one long triangle.
    # Split only ambiguous rotating triangles, retaining every certified child.
    proved = np.inf
    for level in range(5):
        margins = np.maximum.reduce((inner.min() - bound, floor.min() - high, low - roof.max()))
        ambiguous = margins <= 1e-6
        if not ambiguous.any():
            return float(min(proved, margins.min())) - 1e-6
        if axial or level == 4 or ambiguous.sum() > 2048:
            break
        if not ambiguous.all():
            proved = min(proved, margins[~ambiguous].min())
        corners = a[ambiguous]
        edges = (corners + np.roll(corners, -1, axis=1)) * 0.5
        sides = np.stack((corners, edges, np.roll(edges, 1, axis=1)), axis=2)
        a = np.concatenate([sides.reshape(-1, 3, 3), edges])
        low, high, bound = tilted(a, tilt)
    if len(a) * len(b) > 4_000_000:
        return 0.0
    # A planar guide can have a rim and two closed faces. Test their
    # distinct radial/axial envelopes in bounded batches.
    gap = proved
    step = max(1, 262144 // len(b))
    for i in range(0, len(a), step):
        s = slice(i, i + step)
        margins = np.maximum.reduce(
            (inner - bound[s, None], floor - high[s, None], low[s, None] - roof)
        )
        gap = min(gap, margins.min())
        if gap <= 1e-6:
            break
    return float(gap) - 1e-6


def _pair(joint, moving, fixed, distances, radius, budget, first, last):
    # For any point on the moving body a change in angle d rotates its position
    # along an arc of length <= radius*|d|. A telescoping sum works for ordered
    # rotations around one pivot, even when the instantaneous axes change.
    scale = np.array([radius if u == "rad" else 1.0 for u in joint["coordinate_units"]])
    limits = np.asarray(joint["limits"], float).copy()
    # T_first^-1 T_last is exactly the suffix of a product of joint transforms.
    # Taking the common prefix at zero gives a replayable world-frame witness.
    limits[:first] = 0
    limits[last:] = 0
    low, high = limits.T
    trace = dict(
        queries=0,
        combined_queries=0,
        certified_cells=0,
        query_budget=budget,
        smallest_sampled_surface_gap_mm=None,
        certified_gap_lower_mm=None,
    )
    memo = {}

    def probe(q, *, witness=False):
        key = tuple(q)
        if key in memo:
            return memo[key]
        pose = transform(joint, q)
        gap = distances.gap(moving, fixed, pose)
        trace["queries"] += 1
        trace["combined_queries"] += int(np.count_nonzero(q) > 1)
        current = trace["smallest_sampled_surface_gap_mm"]
        trace["smallest_sampled_surface_gap_mm"] = gap if current is None else min(current, gap)
        # Triangle distance alone misses one solid completely inside another.
        # In particular we must check containment at rest before certifying any
        # connected domain by continuous separation of its boundary surfaces.
        if witness or gap <= 1e-6:
            cut = moving.transform(pose[:3]) ^ fixed
            volume = float(cut.volume())
            if cut.status().name != "NoError" or not np.isfinite(volume):
                raise ValueError("Invalid solid intersection in coordinate sweep")
            if volume > 1e-7:
                position = list(map(float, q))
                trace.update(
                    state="blocked",
                    position=position,
                    pose=pose.tolist(),
                    overlap_mm3=volume,
                    bounds_mm=list(cut.bounding_box()),
                    requested_path=[[0.0] * len(q), position],
                )
        memo[key] = gap
        return gap

    for q in samples(joint):
        q[:first] = [0.0] * first
        q[last:] = [0.0] * (len(q) - last)
        probe(q, witness=True)
        if trace.get("state") == "blocked":
            return trace

    margin = _envelope(joint, moving, fixed, limits)
    method = "radial_and_axial_triangle_envelopes"
    if margin <= 0 and trace["smallest_sampled_surface_gap_mm"] > 1e-6:
        margin, trace["surface_refinement"] = adaptive_clearance(
            joint, moving, fixed, limits, budget
        )
        method = "adaptive_swept_triangle_intervals"
    if margin > trace["smallest_sampled_surface_gap_mm"] + 1e-6:
        return dict(trace, state="unknown", reason="envelope_and_mesh_distance_disagree")
    if margin > 0:
        return dict(
            trace,
            state="clear",
            certified_gap_lower_mm=margin,
            certified_cells=1,
            bound_method=method,
        )
    trace["bound_method"] = "subdivided_displacement_bound"
    queue = deque([(low, high)])
    certified = []
    while queue and trace["queries"] < budget:
        lo, hi = queue.popleft()
        mid = (lo + hi) * 0.5
        gap = probe(mid)
        if trace.get("state") == "blocked":
            return trace
        effects = (hi - lo) * 0.5 * scale
        margin = float(gap - effects.sum() - 1e-6)
        if margin > 0:
            trace["certified_cells"] += 1
            certified.append(margin)
            continue
        k = int(np.argmax(effects))
        if mid[k] <= lo[k] or mid[k] >= hi[k] or effects.sum() <= 1e-6:
            return dict(
                trace,
                state="unknown",
                reason="contact_or_resolution_limit",
                unresolved_cell=[lo.tolist(), hi.tolist()],
            )
        left, right = hi.copy(), lo.copy()
        left[k] = right[k] = mid[k]
        queue.extend([(lo, left), (right, hi)])
    if queue:
        return dict(
            trace,
            state="unknown",
            reason="cell_query_budget",
            unresolved_cells=len(queue),
            unresolved_cell=[v.tolist() for v in queue[-1]],
        )
    trace["certified_gap_lower_mm"] = min(certified)
    return dict(trace, state="clear")


def check_joint(meshes, owners, source, solids, distances, joint, *, subdivisions=2, stages=None):
    if type(subdivisions) is not int or not 1 <= subdivisions <= 6:
        raise ValueError("Use an integer subdivision budget from 1 to 6")
    validate_chart(joint)
    stages = {} if stages is None else stages
    validate_stages(dict(parts=owners, joint_stages={joint["name"]: stages}), source)
    row = dict(
        stage="motion",
        joint=joint["name"],
        type=joint["type"],
        scope=_SCOPE,
        limits=joint["limits"],
        axes=joint["axes"],
        coordinate_units=joint["coordinate_units"],
        findings=[],
        sweeps=[],
    )
    if set(owners) != set(meshes) or set(meshes) != set(solids):
        return dict(row, status="unknown", reason="Incomplete moving or stationary geometry")
    moving = group({"parts": owners}, source, joint, None)
    fixed = set(solids) - moving
    if not moving or not fixed or joint["parent"] not in {owners[n] for n in fixed}:
        return dict(row, status="unknown", reason="Missing geometric carriers")
    budget = 256 * (2**subdivisions)
    depth = {n: stages.get(n, len(joint["axes"])) if n in moving else 0 for n in solids}
    row["carrier_stages"] = depth
    for a in sorted(moving):
        radius = float(np.linalg.norm(meshes[a].vertices - joint["origin_mm"], axis=1).max())
        for b in sorted(n for n in solids if depth[n] < depth[a]):
            first, last = depth[b], depth[a]
            try:
                sweep = distances.reuse(
                    "coordinate_cell_v2",
                    solids[a],
                    solids[b],
                    [joint, radius, budget, first, last],
                    lambda: _pair(
                        joint, solids[a], solids[b], distances, radius, budget, first, last
                    ),
                )
            except (ValueError, ArithmeticError, RuntimeError) as exc:
                sweep = dict(state="unknown", reason=str(exc))
            pair = dict(parts=[a, b], relative_coordinates=list(range(first, last)), **sweep)
            row["sweeps"].append(pair)
            if pair["state"] != "clear":
                row["findings"].append(pair)
    states = {r["state"] for r in row["sweeps"]}
    status = "fail" if "blocked" in states else "unknown" if "unknown" in states else "pass"
    return dict(row, status=status)


def inspect_build(directory, *, subdivisions=2):
    """Read-only check of the host's source, part ownership and assembled STL set."""
    from .geometry import check_geometry
    from .motion_coverage import check_motion

    root = Path(directory)
    source, plan = data(root / "source.json"), data(root / "plan.json")
    owners = plan["parts"]
    meshes = {n: load_volume(root / (n + ".stl"))[0] for n in owners}
    solids = {n: solid(m) for n, m in meshes.items()}
    distances = SurfaceDistances()
    missing = (
        set(source["links"])
        - set(owners.values())
        - {k for k, n in plan.get("fused", {}).items() if n in owners}
    )
    checks = [
        r
        for r in check_geometry(solids, distances, plan, partial=bool(missing))
        if r["stage"] == "geometry"
    ]
    if missing:
        checks.append(dict(stage="motion", status="unknown", missing_links=sorted(missing)))
    else:
        checks.extend(
            check_motion(
                meshes,
                owners,
                source,
                solids,
                distances,
                subdivisions=subdivisions,
                joint_stages=plan.get("joint_stages"),
            )
        )
    statuses = {r["status"] for r in checks}
    status = "fail" if "fail" in statuses else "pass" if statuses == {"pass"} else "unknown"
    return dict(status=status, checks=checks, scope=_SCOPE, print_ready=False)
