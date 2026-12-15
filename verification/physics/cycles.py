"""C2 drive schedules and relative motion of independent retention hardware."""

import math

import numpy as np
from scipy.spatial.transform import Rotation


def schedules(joint, cycles, bidirectional):
    """Return ordered goals in source coordinates, grouped by fresh starts."""
    if type(cycles) is not int or cycles < 1 or type(bidirectional) is not bool:
        raise ValueError("Expected a positive integer cycle count and a boolean direction flag")
    low, high = joint["limits"]
    if joint["type"] == "continuous":
        signs = (1, -1) if bidirectional else (1,)
        return [[sign * math.tau * k for k in range(1, cycles + 1)] for sign in signs]
    ends = [v for v in (low, high) if v != 0]
    if len(ends) == 1:
        # With rest at a stop there is only one valid first direction.
        return [(ends + [0.0]) * cycles]
    if cycles == 1 and not bidirectional:
        return [ends]  # Historical single traverse.
    orders = [ends, ends[::-1]] if bidirectional else [ends]
    return [(order + [0.0]) * cycles for order in orders]


def monitor_specs(plan, by_link, joint, bodies=None):
    """Measurement frames only. These associations never constrain the solver."""
    steps = {step["part"]: step for step in plan["assembly"]}
    pins = {pin["part"]: pin for pin in plan.get("pins", [])}
    monitors = {}
    for name, link in plan["parts"].items():
        owner = by_link[link]
        if name == owner or owner not in (joint["parent"], joint["child"]):
            continue
        step = steps.get(name, {})
        thread = step.get("thread")
        # A receiver alone does not specify a thread measurement axis.
        if thread and "insert" in step and "origin_mm" in thread:
            ref = thread["receiver"]
            origin, axis = thread["origin_mm"], -np.asarray(step["insert"], float)
            basis = "thread_outward"
        elif name in pins and "axis" in pins[name]:
            ref, basis = owner, "declared_pin"
            origin = pins[name].get("origin_mm", joint["origin_mm"])
            axis = pins[name]["axis"]
        else:
            ref, basis = owner, "joint_axis"
            origin, axis = joint["origin_mm"], joint["axis"]
        axis = np.asarray(axis, float)
        length = np.linalg.norm(axis)
        if (ref not in plan["parts"] or ref == name or axis.shape != (3,)
                or np.shape(origin) != (3,) or not np.isfinite(origin).all()
                or not np.isfinite(length) or length == 0):
            raise ValueError(f"Invalid connector measurement frame for {name}")
        monitors[name] = dict(reference=ref, origin_mm=origin,
                              axis=(axis / length).tolist(), basis=basis)
        # A keeper can slide off perpendicular to the hinge axis. Measure
        # its centre of mass along the reverse of the declared straight
        # insertion in its moving owner's frame, independently of axial play.
        if not thread and "insert" in step and bodies is not None:
            reverse = -np.asarray(step["insert"], dtype=float)
            norm = np.linalg.norm(reverse)
            if reverse.shape != (3,) or not np.isfinite(norm) or norm <= 0:
                raise ValueError(f"Invalid insertion vector for {name}")
            monitors[name]["release_probe"] = dict(
                axis=(reverse / norm).tolist(), datum_mm=bodies[name]["com_mm"]
            )
    return monitors


def connector_readings(trace, monitors, cycle_ends):
    """Sample the same material datum in the receiver frame, independent of global motion."""
    def poses(name):
        data = np.array([f["poses"][name] for f in trace])
        return data[:, :3], Rotation.from_quat(data[:, [4, 5, 6, 3]])

    rows = {}
    for name, frame in monitors.items():
        ref = frame["reference"]
        origin, axis = np.asarray(frame["origin_mm"]), np.asarray(frame["axis"])
        tx, rot = poses(name)
        base, receiver = poses(ref)
        delta = receiver.inv().apply(tx + rot.apply(origin) - base - receiver.apply(origin))
        axial = delta @ axis
        relative = (receiver.inv() * rot).as_quat()
        along, w = relative[:, :3] @ axis, relative[:, 3]
        # Twist is undefined for a half-turn about an orthogonal axis.
        valid = np.all(np.hypot(along, w) > 1e-9)
        twist = None
        if valid:
            # The identical rest rotation may be represented by q or -q.
            # Unwrap first and measure change from the actual initial frame.
            angle = np.unwrap(2 * np.arctan2(along, w))
            twist = np.degrees(angle - angle[0])
        for end in cycle_ends:
            i = end["frame"]
            end["connectors"][name] = dict(
                axial_mm=float(axial[i]),
                relative_twist_deg=float(twist[i]) if valid else None,
            )
        rows[name] = dict(**frame, end_axial_mm=float(axial[-1]),
                          sampled_axial_range_mm=[float(axial.min()), float(axial.max())],
                          end_relative_twist_deg=float(twist[-1]) if valid else None)
        if probe := frame.get("release_probe"):
            datum = np.asarray(probe["datum_mm"])
            displacement = receiver.inv().apply(
                tx + rot.apply(datum) - base - receiver.apply(datum)
            )
            reverse = displacement @ np.asarray(probe["axis"])
            peak = int(reverse.argmax())
            rows[name].update(
                reverse_insert_range_mm=[float(reverse.min()), float(reverse[peak])],
                reverse_insert_peak=dict(frame=peak, t=trace[peak]["t"]),
                end_reverse_insert_mm=float(reverse[-1]),
            )
            for end in cycle_ends:
                end["connectors"][name]["reverse_insert_mm"] = float(reverse[end["frame"]])
    return rows


def _frame(trace, index, cycle_ends):
    """Indices refer to the stored trace, including incomplete trials."""
    completed = sum(end["frame"] < index for end in cycle_ends)
    return dict(frame=int(index), t=trace[index]["t"], cycle=completed + 1)


def _passive(trace, joint, ends, settled):
    """Follow the joint in its own moving parent frame, without constraining it."""
    def poses(key):
        p = np.asarray([row["poses"][joint[key]] for row in trace])
        return p[:, :3], Rotation.from_quat(p[:, [4, 5, 6, 3]])

    x, parent = poses("parent")
    y, child = poses("child")
    origin, axis = np.asarray(joint["origin_mm"]), np.asarray(joint["axis"])
    delta = parent.inv().apply(y + child.apply(origin) - x - parent.apply(origin))
    relative = parent.inv() * child
    axial = delta @ axis
    if "axes" in joint:
        if not __package__:
            from multi_drive import Projection
        else:
            from .multi_drive import Projection
        chart = Projection(joint)
        values, residual = [], []
        try:
            for R, dp in zip(relative.as_matrix(), delta):
                distance, tilt = chart.observe(R, dp)
                values.append((chart.q * chart.scale).tolist())
                residual.append((distance, math.degrees(tilt)))
        except ValueError as exc:
            return dict(status="unknown", reason=str(exc))
        q = np.array(values)
        for end in ends:
            i = end["frame"]
            end["passive_joints"][joint["name"]] = dict(
                at=values[i], drift_mm=residual[i][0], tilt_deg=residual[i][1])
        return dict(status="sampled", parent=joint["parent"], child=joint["child"],
                    unit="mixed", units=["deg" if x else "mm" for x in chart.rot],
                    target=(np.array(joint["limits"])*chart.scale[:,None]).tolist(),
                    observed=np.column_stack([q.min(axis=0),q.max(axis=0)]).tolist(),
                    settled_at=values[settled], end_at=values[-1],
                    peak_drift_mm=max(x for x,y in residual),
                    peak_tilt_deg=max(y for x,y in residual))
    linear = joint["type"] == "prismatic"
    bounded = joint["type"] != "continuous"
    unit = "mm" if linear else "deg"
    limits = np.asarray(joint["limits"]) * (1 if linear else 180 / math.pi)
    info = dict(parent=joint["parent"], child=joint["child"], unit=unit,
                target=limits.tolist() if bounded else None)
    if linear:
        value = axial
        delta -= axial[:, None] * axis
        tilt = np.degrees(relative.magnitude())
    else:
        q = relative.as_quat()
        along = q[:, :3] @ axis
        if np.any(np.hypot(along, q[:, 3]) <= 1e-9):
            return dict(**info, status="unknown", reason="Undefined passive twist")
        angle = np.unwrap(2 * np.arctan2(along, q[:, 3]))
        value = np.degrees(angle - angle[0])
        tilt = np.degrees(np.arccos(np.clip(relative.apply(axis) @ axis, -1, 1)))
    drift = np.linalg.norm(delta, axis=1)
    for end in ends:
        i = end["frame"]
        end["passive_joints"][joint["name"]] = dict(
            at=float(value[i]), axial_mm=float(axial[i]),
            drift_mm=float(drift[i]), tilt_deg=float(tilt[i]))
    lo, hi = int(value.argmin()), int(value.argmax())
    result = dict(**info, status="sampled", observed=[float(value[lo]), float(value[hi])],
                  minimum=_frame(trace, lo, ends), maximum=_frame(trace, hi, ends),
                  axial_range_mm=[float(axial.min()), float(axial.max())],
                  peak_drift_mm=float(drift.max()), peak_tilt_deg=float(tilt.max()),
                  settled_at=float(value[settled]), end_at=float(value[-1]))
    if bounded:
        result.update(lower_extra=max(0., float(limits[0] - value[lo])),
                      upper_extra=max(0., float(value[hi] - limits[1])))
    return result


def cross_joint_readings(trace, targets, driven, ends, drive_start):
    """Measure all links and hardware on the same free-body trajectory.

    Keep the original connector frame. For shared, undeclared hardware there
    need not be a unique axis. Prefer an incident driven joint, then source
    order, and expose all incident joints and the actual projection used.
    """
    frames, incident = {}, {}
    for j in targets:
        for name, frame in j.get("monitors", {}).items():
            incident.setdefault(name, []).append(j["name"])
            if name not in frames or j["name"] == driven:
                frames[name] = dict(**frame, frame_joint=j["name"])
    settled = max(i for i, f in enumerate(trace) if f["t"] <= drive_start)
    baseline = dict(frame=settled, connectors={})
    readings = connector_readings(trace, frames, [baseline, *ends])
    for name, row in readings.items():
        row["incident_joints"] = incident[name]
        row["remote"] = driven not in incident[name]
        row["settled"] = baseline["connectors"][name]
        if len(ends) >= 2:
            first, last = (end["connectors"][name] for end in (ends[0], ends[-1]))
            row["change_since_first_cycle_mm"] = last["axial_mm"] - first["axial_mm"]
    for end in ends:
        end["passive_joints"] = {}
    passive = {j["name"]: _passive(trace, j, ends, settled)
               for j in targets if j["name"] != driven}
    return dict(connectors=readings, passive_joints=passive,
                settled_frame=settled, settled_time_s=trace[settled]["t"])


def coupling_summary(trials):
    """Compact, per-drive observations for the start of the agent response."""
    result = []
    for trial in trials:
        if not trial.get("passive_joints"):
            continue
        ends = trial["cycle_ends"]
        result.append(dict(
            driven=trial["joint"], start=trial["direction"],
            travel=trial["outcome"], reason=trial["reason"],
            cycles_completed=len(ends), requested=trial["cycles_requested"],
            passive_joints=trial["passive_joints"],
            hardware={name: dict(
                reference=frame["reference"], basis=frame["basis"], remote=frame["remote"],
                settled_mm=frame["settled"]["axial_mm"],
                cycle_end_mm=[end["connectors"][name]["axial_mm"] for end in ends],
                end_twist_deg=frame["end_relative_twist_deg"],
                **(dict(reverse_insert_range_mm=frame["reverse_insert_range_mm"],
                        reverse_insert_peak=frame["reverse_insert_peak"],
                        cycle_reverse_insert_mm=[
                            end["connectors"][name]["reverse_insert_mm"] for end in ends
                        ]) if "release_probe" in frame else {}))
                for name, frame in trial["connectors"].items()}))
    return result
