"""Passive C2 hold probes, measured in each joint's moving parent frame.

Place a mechanism at a reproducible interior coordinate, release it at zero
velocity, and compare gravity alone with two signed external loads.  Only the
initial pose uses source ancestry.  No stop, spring or ideal hinge is added.
"""

import math

import numpy as np
from scipy.spatial.transform import Rotation

if not __package__:
    from multi_drive import Projection
else:
    from .multi_drive import Projection


def _initial(spec, joint, coordinate):
    """Return rest-to-initial transforms of all parts, including loose hardware."""
    attached = {}
    for target in spec["targets"]:
        for name, monitor in target.get("monitors", {}).items():
            attached[name] = monitor["reference"]
    attached.update(spec.get("owners", {}))
    moving = {joint["child"]}
    while True:
        size = len(moving)
        moving.update(j["child"] for j in spec["targets"] if j["parent"] in moving)
        moving.update(n for n, owner in attached.items() if owner in moving)
        if len(moving) == size:
            break
    if joint["parent"] in moving or spec["fixture"] in moving:
        raise ValueError("Invalid moving subtree for hold probe")
    axis = np.asarray(joint["axis"], dtype=float)
    if joint["type"] == "prismatic":
        displacement = axis * coordinate
        rot = Rotation.identity()
    else:
        rot = Rotation.from_rotvec(axis * coordinate)
        pivot = np.asarray(joint["origin_mm"], dtype=float)
        displacement = pivot - rot.apply(pivot)
    transform = displacement.tolist() + rot.as_quat()[[3, 0, 1, 2]].tolist()
    return {
        n: transform.copy() if n in moving else [0., 0., 0., 1., 0., 0., 0.]
        for n in spec["bodies"]
    }


def _measure(row, joint):
    """Use release as the zero of drift, retaining gravity-driven settling."""
    trace = row["trace"]
    if not trace:
        raise ValueError("No recorded pose")

    def poses(name):
        p = np.asarray([f["poses"][name] for f in trace], dtype=float)
        if p.shape != (len(trace), 7) or not np.isfinite(p).all():
            raise ValueError("Invalid hold trajectory")
        return p[:, :3], Rotation.from_quat(p[:, [4, 5, 6, 3]])

    x, parent = poses(joint["parent"])
    y, child = poses(joint["child"])
    axis = np.asarray(joint["axis"])
    pivot = np.asarray(joint["origin_mm"])
    rel = parent.inv() * child
    delta = parent.inv().apply(y + child.apply(pivot) - x - parent.apply(pivot))
    axial = delta @ axis
    radial = delta - axial[:, None] * axis
    if joint["type"] == "prismatic":
        coordinate = axial
        tilt = rel.magnitude()
    else:
        quat = rel.as_quat()
        signed, w = quat[:, :3] @ axis, quat[:, 3]
        if np.any(np.hypot(signed, w) <= 1e-9):
            raise ValueError("Undefined twist in hold trajectory")
        angle = np.unwrap(2 * np.arctan2(signed, w))
        coordinate = np.degrees(angle)
        # Choose the equivalent branch nearest the prescribed release position.
        coordinate += 360 * round((row["initial_at"] - coordinate[0]) / 360)
        tilt = np.arccos(np.clip(rel.apply(axis) @ axis, -1., 1.))
    if not math.isclose(coordinate[0], row["initial_at"], abs_tol=1e-6):
        raise ValueError("First sample does not match the specified release coordinate")
    for frame, q in zip(trace, coordinate):
        frame["q"] = float(q)
    drift = coordinate - coordinate[0]
    peak = int(np.argmax(abs(drift)))
    row.update(
        end_at=float(coordinate[-1]),
        observed=[float(coordinate.min()), float(coordinate.max())],
        end_drift=float(drift[-1]),
        peak_abs_drift=float(abs(drift[peak])),
        peak_frame=peak,
        peak_time_s=trace[peak]["t"],
        peak_tilt_deg=float(np.degrees(tilt.max())),
        peak_off_axis_mm=float(np.linalg.norm(radial, axis=1).max()),
        axial_range_mm=[float(axial.min()), float(axial.max())],
    )
    if joint["type"] != "prismatic":
        row["peak_pivot_translation_mm"] = float(np.linalg.norm(delta, axis=1).max())
    if row["target"] is not None:
        lo, hi = row["target"]
        row["lower_extra"] = max(0., lo - row["observed"][0])
        row["upper_extra"] = max(0., row["observed"][1] - hi)


def _chart_trials(spec, joint, run, duration_s, torque_nm, force_n):
    """Release at the assembled rest pose. Probe each basis effort separately."""
    control = None
    samples = [("gravity", None, 0.)]
    for i, unit in enumerate(joint["coordinate_units"]):
        effort = force_n if unit == "mm" else torque_nm
        samples.extend([(f"axis{i}+", i, effort), (f"axis{i}-", i, -effort)])
    for case, i, load in samples:
        axis = None
        if i is not None:
            linear = joint["coordinate_units"][i] == "mm"
            axis = dict(joint, axis=joint["axes"][i],
                        type="prismatic" if linear else "revolute")
        probe = run(spec["gravity_m_s2"], duration_s, effort=(axis, load) if axis else None)
        chart = Projection(joint)
        row = dict(probe, joint=joint["name"], case=case, coordinate=i, effort=load,
                   load_unit=None if axis is None else ("N" if linear else "Nm"),
                   unit="mixed", units=["deg" if x else "mm" for x in chart.rot],
                   target=(np.array(joint["limits"])*chart.scale[:,None]).tolist(),
                   duration_s=duration_s, initial_at=[0.]*chart.n, delta_vs_gravity=None)
        origin = np.asarray(joint["origin_mm"])
        try:
            off = 0.
            tilt = 0.
            for frame in row["trace"]:
                a, b = (frame["poses"][joint[k]] for k in ("parent","child"))
                p, c = (Rotation.from_quat([*x[4:], x[3]]) for x in (a, b))
                delta = p.inv().apply(np.asarray(b[:3]) + c.apply(origin) - a[:3]) - origin
                d, theta = chart.observe((p.inv()*c).as_matrix(), delta)
                off, tilt = max(off, d), max(tilt, math.degrees(theta))
                frame["q"] = (chart.q*chart.scale).tolist()
            q = np.array([f["q"] for f in row["trace"]])
            if not len(q) or not np.allclose(q[0], 0., rtol=0., atol=1e-6):
                raise ValueError("Missing chart release at rest")
            row.update(end_at=q[-1].tolist(), end_drift=(q[-1]-q[0]).tolist(),
                       observed=np.column_stack((q.min(axis=0), q.max(axis=0))).tolist(),
                       peak_abs_drift=abs(q-q[0]).max(axis=0).tolist(),
                       peak_off_axis_mm=off, peak_tilt_deg=tilt,
                       scope="Unpreloaded basis loads at rest, not engaged holding evidence.")
            if row["outcome"] == "completed":
                if i is None:
                    control = q[-1]
                elif control is not None:
                    row["delta_vs_gravity"] = (q[-1]-control).tolist()
        except ValueError as exc:
            row.update(outcome="inconclusive", reason=row.get("reason") or str(exc))
        yield row


def holding_trials(spec, run, duration_s=0.30, torque_nm=0.001, force_n=0.1):
    """Three fresh starts per joint. Completion describes simulation only.

    Drift is signed in degrees or mm. Peaks and extrema are observations at
    trace samples. Rotation unwrapping assumes <180 degrees per sample. A
    free-spinning wheel need not hold its angle. No acceptance rule is implied.
    """
    for value in (duration_s, torque_nm, force_n):
        if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
            raise ValueError("Hold duration and load magnitudes must be positive and finite")
    result = []
    for joint in spec["targets"]:
        if "axes" in joint:
            result.extend(_chart_trials(spec, joint, run, duration_s, torque_nm, force_n))
            continue
        linear = joint["type"] == "prismatic"
        continuous = joint["type"] == "continuous"
        scale = 1. if linear else 180 / math.pi
        target = None if continuous else [v * scale for v in joint["limits"]]
        coordinate = 0. if continuous else sum(joint["limits"]) / 2
        magnitude = force_n if linear else torque_nm
        control = None
        for case, load in (("gravity", 0.), ("positive", magnitude), ("negative", -magnitude)):
            probe = run(
                spec["gravity_m_s2"], duration_s,
                initial=_initial(spec, joint, coordinate),
                effort=(joint, load) if load else None,
            )
            row = dict(probe)
            row.update(
                joint=joint["name"], case=case, effort=load,
                load_unit="N" if linear else "Nm", unit="mm" if linear else "deg",
                target=target, initial_at=coordinate * scale, duration_s=duration_s,
                delta_vs_gravity=None,
            )
            try:
                _measure(row, joint)
            except ValueError as exc:
                row.update(outcome="inconclusive", reason=row.get("reason") or str(exc))
            if row["outcome"] == "completed":
                if not load:
                    control = row["end_drift"]
                if control is not None:
                    row["delta_vs_gravity"] = row["end_drift"] - control
            result.append(row)
    return result
