"""Probe simple unwanted motions before choosing an interface.

A clear off-axis path describes missing restraint at this scale. Failure of
one straight path cannot prove confinement or rule out coupled escape.
"""

from itertools import product

import numpy as np
from trimesh.transformations import rotation_matrix, translation_matrix

from verification.solids import SurfaceDistances, path_check

from .local_geometry import checked, length
from .dof import MULTI, screen_chart


def partition(data):
    moving = {data.joint["child"]}
    while True:
        children = {j["child"] for j in data.source["joints"] if j["parent"] in moving}
        if children <= moving:
            break
        moving.update(children)
    return sorted(moving), sorted(data.source["links"].keys() - moving)


def role(joint, kind, axis, delta):
    expected = {
        "prismatic": "translation",
        "continuous": "rotation",
        "revolute": "rotation",
    }.get(joint["type"])
    if axis != 2 or kind != expected:
        return "off_target"
    if joint["type"] == "continuous":
        return "requested"
    low, high = joint["limits"]
    return (
        "requested"
        if low <= min(0, delta) and max(0, delta) <= high
        else "extends_beyond_limits"
    )


def probe(data, *, translation_mm=1, rotation_deg=3):
    shift = length(translation_mm, "translation_mm")
    angle = length(rotation_deg, "rotation_deg")
    if angle > 180:
        raise ValueError("Use rotation_deg <= 180 for a local probe")
    if data.joint["type"] in MULTI:
        return screen_chart(data, translation_mm=shift, rotation_deg=angle)
    moving, stationary = partition(data)
    out = dict(
        **data.metadata(),
        moving=moving,
        stationary=stationary,
        probes=[],
        scope="Rigid source geometry at rest, moving the entire child subtree together. All other links are held fixed. A clear off-target path reaches the stated displacement. A blocked path reports one overlapping pose, not first contact or a bound. No contacts, friction, deformation, coupled escape or motion uniqueness are inferred.",
    )
    if data.invalid_links:
        return dict(
            out,
            state="unknown",
            reason="Repair invalid source solids before interpreting probes",
        )
    pairs = list(product(moving, stationary))
    if not pairs:
        return dict(
            out, state="unknown", reason="Need both a moving and a stationary group"
        )
    conflicts = []
    for a, b in pairs:
        cut = checked(data.bodies[a] ^ data.bodies[b])
        if cut.volume() > 1e-7:
            conflicts.append(
                dict(
                    parts=[a, b],
                    volume_mm3=float(cut.volume()),
                    local_bounds_mm=np.reshape(cut.bounding_box(), (2, 3)).tolist(),
                )
            )
    if conflicts:
        return dict(
            out,
            state="unknown",
            reason="Resolve rest intersections before inferring constraints",
            rest_intersections=conflicts,
        )
    distances = SurfaceDistances()
    radii = {
        a: float(
            np.linalg.norm(
                np.max(
                    np.abs(np.reshape(data.bodies[a].bounding_box(), (2, 3))), axis=0
                )
            )
        )
        for a in moving
    }
    for kind, axis, sign in product(("translation", "rotation"), range(3), (-1, 1)):
        direction = np.eye(3)[axis]
        rotating = kind == "rotation"
        delta = float(sign * (np.deg2rad(angle) if rotating else shift))

        def pose(t):
            return (
                rotation_matrix(delta * t, direction)
                if rotating
                else translation_matrix(delta * t * direction)
            )

        row = dict(
            kind=kind,
            axis="xyz"[axis],
            role=role(data.joint, kind, axis, delta),
            amount=sign * (angle if rotating else shift),
            unit="deg" if rotating else "mm",
            state="clear",
        )
        unresolved = []
        for a, b in pairs:
            speed = abs(delta) * (radii[a] if rotating else 1.0)
            state, t = path_check(
                data.bodies[a],
                data.bodies[b],
                pose,
                speed,
                distances=distances,
                budget=64,
            )
            if state == "blocked":
                trial = checked(data.bodies[a].transform(pose(t)[:3]))
                cut = checked(trial ^ data.bodies[b])
                row.update(
                    state=state,
                    witness=dict(
                        parts=[a, b],
                        amount=t * row["amount"],
                        overlap_mm3=float(cut.volume()),
                        local_bounds_mm=np.reshape(cut.bounding_box(), (2, 3)).tolist(),
                    ),
                )
                break
            if state == "unknown":
                unresolved.append([a, b])
        else:
            if unresolved:
                row.update(state="unknown", unresolved_pairs=unresolved)
        out["probes"].append(row)
    return dict(out, state="probed")
