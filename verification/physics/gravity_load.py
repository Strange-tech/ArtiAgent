"""Static loads on the nominal kinematic tree, independent of the contact solver.

A signed generalized force is positive in the declared joint direction. The
peak is sampled over the target ranges, not a certified bound on real loads.
All origins, axes and mesh centroids share the source rest frame in millimetres.
"""

from itertools import product

import numpy as np
from scipy.spatial.transform import Rotation

from ..fixed import groups
from ..solids import unit


DENSITY = 1260.0  # kg/m³, same solid PLA reference as free.describe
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


def _measure(meshes, plan, source):
    root, order = _tree(source)
    active = [j for j in order if j["type"] != "fixed"]
    if not active:
        return {}
    owners = plan["parts"]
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
    mass = dict.fromkeys(source["links"], 0.)
    moments = {link: np.zeros_like(g[root]) for link in mass}
    carried = {link: [] for link in mass}
    for part, link in owners.items():
        mesh = meshes[part]
        if not mesh.is_volume or not np.isfinite(mesh.center_mass).all():
            raise ValueError(f"Invalid solid {part}")
        m = float(mesh.volume) * DENSITY * 1e-9
        mass[link] += m
        moments[link] += m * np.asarray(mesh.center_mass)
        carried[link].append(part)

    results = {}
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
            results[name] = dict(
                status="measured", samples=len(poses),
                peak_abs_nm=None if linear else float(abs(load[i])),
                rest_nm=None if linear else float(load[rest]),
                peak_abs_n=float(abs(load[i])) if linear else None,
                rest_n=float(load[rest]) if linear else None,
                pose={key: float(q[i]) for key, q in coordinates.items()},
                carried_parts=sorted(carried[b]), mass_kg=mass[b],
                density_kg_m3=DENSITY, gravity_m_s2=GRAVITY.tolist(),
                scope="Nominal gravity only, fixed base, solid PLA, declared ownership "
                      "and fixed attachments assumed. Pose in rad or mm. Sampled lower "
                      "bound on nominal peak, no collision, retention or holding proof.",
            )
        mass[a] += mass[b]
        moments[a] += moment
        carried[a].extend(carried[b])
    return results


def gravity_loads(meshes, plan, source):
    """Return a load per movable joint. Missing evidence is never zero load."""
    try:
        return _measure(meshes, plan, source)
    except (KeyError, ValueError, ArithmeticError, TypeError, AttributeError) as exc:
        return {j["name"]: dict(status="unknown", reason=f"Gravity load unknown: {exc}",
                               peak_abs_nm=None, rest_nm=None, pose=None)
                for j in source["joints"] if j["type"] != "fixed"}
