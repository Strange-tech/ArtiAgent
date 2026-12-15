"""Independent replay of the stored MuJoCo poses for multi-axis crossings.

Recomputes the projected coordinates from the archived body poses using SciPy.
A complete trace needs one frame covering every moving coordinate of each
requested leg, including the mixed corners. This tests immutable observations,
not all intermediate positions, contact accuracy or passive stability.
"""

import math

import numpy as np
from scipy.spatial.transform import Rotation

from .multi_drive import paths


def projections(joint, trace):
    """Decode the relative pose in the prescribed rest frame, in mm and degrees."""
    def body(name):
        p = np.array([f["poses"][joint[name]] for f in trace], dtype=float)
        if p.shape != (len(trace), 7) or not len(p) or not np.isfinite(p).all():
            raise ValueError("Missing or non-finite body trace")
        return p[:, :3], Rotation.from_quat(p[:, [4, 5, 6, 3]])

    p, rp = body("parent")
    c, rc = body("child")
    relative = rp.inv() * rc
    axes = np.asarray(joint["axes"])
    if joint["type"] in {"universal", "spherical"}:
        basis = axes if len(axes) == 3 else np.vstack([axes, np.cross(*axes)])
        local = Rotation.from_matrix(basis @ relative.as_matrix() @ basis.T)
        xyz = local.as_euler("XYZ")
        if np.min(abs(np.cos(xyz[:, 1]))) < 1e-7:
            raise ValueError("Singular chart in trace")
        return np.degrees(np.unwrap(xyz[:, :len(axes)], axis=0))

    org = np.asarray(joint["origin_mm"])
    displacement = rp.inv().apply(c - p + rc.apply(org)) - org
    quat = relative.as_quat()
    along, w = quat[:, :3] @ axes[-1], quat[:, 3]
    if np.min(np.hypot(along, w)) < 1e-9:
        raise ValueError("Ambiguous axial twist")
    angles = np.unwrap(2 * np.arctan2(along, w))
    return np.column_stack([displacement @ axes[:-1].T, np.degrees(angles - angles[0])])


def audit_crossings(spec, result):
    """Report directional crossing counts. Inconsistent records raise ValueError."""
    rows = []
    for joint in spec["targets"]:
        if "axes" not in joint:
            continue
        tests = [t for t in result["trials"] if t["joint"] == joint["name"]]
        requested = list(paths(joint, spec["cycles"], spec["bidirectional"]))
        if len(tests) != len(requested):
            raise ValueError("Incomplete set of chart trials")
        scale = np.array([1 if unit == "mm" else 180 / math.pi
                          for unit in joint["coordinate_units"]])
        for (direction, waypoints), trial in zip(requested, tests):
            trace = trial["trace"]
            if direction != trial["direction"]:
                raise ValueError("Unexpected drive direction")
            positions = projections(joint, trace)
            timestamps = np.array([f["t"] for f in trace])
            if not np.all(np.diff(timestamps) > 0):
                raise ValueError("Non-monotone trace")
            # Numerical comparison of identical body transforms only. No
            # engineering clearance or deviation threshold is introduced.
            if not np.allclose(positions, [f["q"] for f in trace], rtol=0, atol=1e-7):
                raise ValueError("Recorded projection disagrees with body poses")
            count = corners = 0
            previous = np.zeros_like(scale)
            last = -1
            for goal, leg in zip(waypoints * scale, trial["legs"]):
                if not np.allclose(goal, leg["target"], atol=1e-9, rtol=0):
                    raise ValueError("Retargeted coordinate")
                if not leg["reached"]:
                    break
                t = leg["first_crossing_s"]
                i = int(np.searchsorted(timestamps, t))
                if i <= last or i >= len(trace) or timestamps[i] != t:
                    raise ValueError("Crossing has no distinct trace frame")
                sign = np.sign(goal - previous)
                if np.any(sign*(positions[i] - goal) < -1e-8):
                    raise ValueError("Missing simultaneous target crossing")
                count += 1
                corners += int(np.count_nonzero(goal) > 1)
                previous, last = goal, i
            if trial["outcome"] == "traversed":
                if (count != len(waypoints) or count != len(trial["legs"])
                        or trial["cycles_completed"] != spec["cycles"]
                        or len(trial["cycle_ends"]) != spec["cycles"]
                        or any(e["driven_contact_steps"] <= 0 for e in trial["cycle_ends"])):
                    raise ValueError("Incomplete trial labelled traversed")
            rows.append(dict(joint=joint["name"], direction=direction, crossed=count,
                             corners=corners, required=len(waypoints),
                             matched=trial["outcome"] == "traversed"))
    return rows
