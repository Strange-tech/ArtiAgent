"""Static loads on the nominal kinematic tree, independent of the contact solver.

A signed generalized force is positive in the declared joint direction. The
peak is sampled over the target ranges, not a certified bound on real loads.
All origins, axes and mesh centroids share the source rest frame in millimetres.
"""

from itertools import product

import numpy as np
from scipy.spatial.transform import Rotation

from synthesis.dof import MULTI, validate_chart
from ..fixed import groups
from ..solids import unit
from .material_profile import DEFAULT_DENSITY_KG_M3


DENSITY = DEFAULT_DENSITY_KG_M3
GRAVITY = np.array([0., 0., -9.81])


def _tree(source):
    links = set(source["links"])
    joints = source["joints"]
    children = {j["child"] for j in joints}
    roots = links - children
    if (len(roots) != 1 or len(children) != len(joints) or not children <= links
            or len(set(j["name"] for j in joints)) != len(joints)):
        raise ValueError("Expected one rooted tree with distinct joints")
    queue = [roots.pop()]
    order = []
    for link in queue:
        for j in joints:
            if j["parent"] == link:
                order.append(j)
                queue.append(j["child"])
    if len(order) != len(joints):
        raise ValueError("Disconnected or cyclic source")
    return queue[0], order


def _samples(active):
    bounds = []
    for j in active:
        if j["type"] not in ("revolute", "continuous", "prismatic"):
            raise ValueError(f"Unsupported joint {j['name']}")
        lo, hi = (0., 2 * np.pi) if j["type"] == "continuous" else j["limits"]
        if not (np.isfinite([lo, hi]).all() and lo <= 0 <= hi and lo < hi):
            raise ValueError(f"Invalid range or rest outside limits for {j['name']}")
        bounds.append((lo, hi))
    # Include independent end stops and zero; avoid exponential growth for
    # multi-link assemblies. Use one shared pose set for the entire tree.
    n = len(active)
    if n <= 3:
        count = {1: 361, 2: 65, 3: 15}[n]
        axes = [np.unique(np.r_[0., np.linspace(lo, hi, count)]) for lo, hi in bounds]
        poses = np.array(list(product(*axes)))
    else:
        lo, hi = np.array(bounds).T
        random = np.random.default_rng(317)
        poses = np.vstack([lo, hi, np.diag(lo), np.diag(hi),
                           random.uniform(lo, hi, size=(2048, n))])
    return np.unique(np.vstack((np.zeros(n), poses)), axis=0)


def _factor_charts(source, plan):
    """Virtual *measurement* frames for static moments, never solver joints.

    Ordered intrinsic rotations share one pivot. Earlier factors carry the
    intermediate stages and all downstream hardware. A missing intermediate
    solid is a massless frame, not a fabricated component.
    """
    links = dict.fromkeys(source["links"])
    owners, order, charts = dict(plan["parts"]), [], {}
    for j in source["joints"]:
        if j["type"] not in MULTI:
            order.append(j)
            continue
        axes, ranges = validate_chart(j)
        name, parent = j["name"], j["parent"]
        factors = []
        for i, (axis, limits, unit_name) in enumerate(zip(axes, ranges, j["coordinate_units"])):
            child = j["child"] if i+1 == len(axes) else (name, i)
            links[child] = None
            key = (name, i)
            order.append(dict(name=key, axis=axis, origin_mm=j["origin_mm"],
                              type="prismatic" if unit_name == "mm" else "revolute",
                              limits=limits, parent=parent, child=child))
            factors.append(key)
            parent = child
        charts[name] = factors
        for part, stage in plan.get("joint_stages", {}).get(name, {}).items():
            if (not isinstance(stage, int) or not 1 <= stage < len(axes)
                    or owners[part] != j["child"]):
                raise ValueError(f"Bad stage assignment for {part}")
            owners[part] = (name, stage - 1)
    return links, order, owners, charts


def _combine_loads(results, charts, loads, coordinates, rest):
    """Report each coordinate and the norm of simultaneous like-unit efforts."""
    def pose(index):
        data = {k:float(v[index]) for k,v in coordinates.items() if not isinstance(k, tuple)}
        data.update({k: [float(coordinates[n][index]) for n in ns] for k, ns in charts.items()})
        return data

    for item in results.values():
        item["pose"] = pose(item.pop("_peak"))
    for name, keys in charts.items():
        items = [results.pop(key) for key in keys]
        out = dict(items[0], axes=items)
        for unit_name in ("nm","n"):
            peak = "peak_abs_" + unit_name
            start = "rest_" + unit_name
            values = [loads[k] for k, item in zip(keys, items) if item[peak] is not None]
            if not values:
                out[peak] = out[start] = None
                continue
            magnitude = np.linalg.norm(values, axis=0)
            # Intrinsic XYZ torque coordinates are projections onto a skew
            # basis. Solve the Gram system for a single spherical carrier.
            if len(values) == 3 and all(x["carried_parts"] == items[0]["carried_parts"] for x in items):
                y = coordinates[keys[1]]
                if np.any(abs(np.cos(y)) < 1e-7):
                    raise ValueError("Singular intrinsic rotation chart in gravity sweep")
                a, b, c = values
                magnitude = np.sqrt(b*b + a*a + ((c-a*np.sin(y))/np.cos(y))**2)
            i = int(magnitude.argmax())
            out[peak], out[start] = float(magnitude[i]), float(magnitude[rest])
            out["pose_"+unit_name] = pose(i)
        out["pose"] = out.get("pose_nm",out.get("pose_n"))
        out["scope"] += " Chart entries give per-axis and sampled simultaneous norms. "                         "Staged carriers have distinct generalized loads, not one clamp torque."
        results[name] = out
    return results


def _measure(meshes, plan, source):
    root, _ = _tree(source)
    links, order, owners, charts = _factor_charts(source, plan)
    _, order = _tree(dict(links=links, joints=order))
    active = [j for j in order if j["type"] != "fixed"]
    if not active:
        return {}
    if set(owners) != set(meshes):
        raise ValueError("All printed parts require geometry and a nominal owner")
    groups(source, plan)  # verify fixed-link fusions and complete link coverage
    for step in plan.get("assembly", []):
        if "thread" in step:
            a, b = step["part"], step["thread"]["receiver"]
            if a == b or owners[a] != owners[b]:
                raise ValueError(f"Uncertain owner for threaded part {a} and receiver {b}")

    poses = _samples(active)
    rest = int(np.flatnonzero(np.all(poses == 0, axis=1))[0])
    coordinates = {j["name"]: q for j, q in zip(active, poses.T)}
    # Express the world gravity vector in each moving link frame. Translations
    # do not affect a vector. Fixed links share their parent's frame.
    g = {root: np.broadcast_to(GRAVITY, (len(poses), 3))}
    kinematics = {}
    for j in order:
        a, b = j["parent"], j["child"]
        g[b] = g[a]
        if j["type"] == "fixed":
            continue
        name = j["name"]
        axis = unit(j["axis"])
        origin = np.asarray(j["origin_mm"], dtype=float)
        if origin.shape != (3,) or not np.isfinite(origin).all():
            raise ValueError(f"Invalid pivot {name}")
        q = coordinates[name][:, None]
        rotation = None
        if j["type"] != "prismatic":
            rotation = Rotation.from_rotvec(q * axis)
            g[b] = rotation.inv().apply(g[a])
        kinematics[name] = axis, origin, rotation

    # Accumulate the first mass moments of descendants into each parent,
    # including hardware on its declared side of each joint exactly once.
    mass = dict.fromkeys(links, 0.)
    density = plan.get("_snap_material", {}).get("density_kg_m3", DENSITY)
    moments = {link: np.zeros_like(g[root]) for link in mass}
    carried = {link: [] for link in mass}
    for part, link in owners.items():
        mesh = meshes[part]
        if not mesh.is_volume or not np.isfinite(mesh.center_mass).all():
            raise ValueError(f"Invalid solid {part}")
        m = float(mesh.volume) * density * 1e-9
        mass[link] += m
        moments[link] += m * np.asarray(mesh.center_mass)
        carried[link].append(part)

    results, loads = {}, {}
    for j in reversed(order):
        a, b = j["parent"], j["child"]
        name = j["name"]
        moment = moments.pop(b)
        if j["type"] != "fixed":
            axis, origin, rotation = kinematics[name]
            linear = rotation is None
            if linear:
                moment += mass[b] * coordinates[name][:, None] * axis
                load = mass[b] * (g[a] @ axis)
            else:
                pivot = mass[b] * origin
                relative = rotation.apply(moment - pivot)
                moment = relative + pivot
                load = (np.cross(relative, g[a]) @ axis) * 1e-3
            if not np.isfinite(load).all():
                raise ValueError(f"Non-finite load for {name}")
            i = int(np.argmax(np.abs(load)))
            loads[name] = load
            results[name] = dict(
                status="measured", samples=len(poses),
                peak_abs_nm=None if linear else float(abs(load[i])),
                rest_nm=None if linear else float(load[rest]),
                peak_abs_n=float(abs(load[i])) if linear else None,
                rest_n=float(load[rest]) if linear else None,
                _peak=i,
                carried_parts=sorted(carried[b]), mass_kg=mass[b],
                density_kg_m3=density, gravity_m_s2=GRAVITY.tolist(),
                scope="Nominal gravity only, fixed base, solid PLA, declared ownership "
                      "and fixed attachments assumed. Pose in rad or mm. Sampled lower "
                      "bound on nominal peak, no collision, retention or holding proof.",
            )
        mass[a] += mass[b]
        moments[a] += moment
        carried[a].extend(carried[b])
    return _combine_loads(results, charts, loads, coordinates, rest)


def gravity_loads(meshes, plan, source):
    """Return a load per movable joint. Missing evidence is never zero load."""
    try:
        return _measure(meshes, plan, source)
    except (KeyError, ValueError, ArithmeticError, TypeError, AttributeError) as exc:
        return {j["name"]: dict(status="unknown", reason=f"Gravity load unknown: {exc}",
                               peak_abs_nm=None, rest_nm=None, pose=None)
                for j in source["joints"] if j["type"] != "fixed"}
