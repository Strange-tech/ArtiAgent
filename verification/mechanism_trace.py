"""Compare an unconstrained contact trial to the frozen mechanism path.

The independent variable is the observed driver coordinate, never elapsed time.
Translations in a saved pose map assembly coordinates to world coordinates. They
already include the mesh centre-of-mass correction. All errors are sampled.
"""

import math

import numpy as np
from scipy.spatial.transform import Rotation

from .explore import chains
from .physics.cycles import schedules


# Only for floating point roundoff in pose decoding and waypoint interpolation.
_EPS = 1e-8
_INVALID = (KeyError, ValueError, TypeError, IndexError, AttributeError, ArithmeticError)


def _unit(joint):
    return "mm" if joint["type"] == "prismatic" else "deg"


def _scale(joint):
    return 1. if _unit(joint) == "mm" else 180. / math.pi


def _poses(trace, name):
    rows = np.array([f["poses"][name] for f in trace], dtype=float)
    if rows.shape != (len(trace), 7) or not np.isfinite(rows).all():
        raise ValueError(f"Missing or invalid poses for {name}")
    if not np.allclose(np.linalg.norm(rows[:, 3:], axis=1), 1., atol=1e-7, rtol=0):
        raise ValueError(f"Invalid orientation for {name}")
    return rows[:, :3], Rotation.from_quat(rows[:, [4, 5, 6, 3]])


def _coordinate(joint, parent, child):
    p, rp = parent
    c, rc = child
    axis = np.asarray(joint["axis"], float)
    axis = axis / np.linalg.norm(axis)
    org = np.asarray(joint["origin_mm"], float)
    if _unit(joint) == "mm":
        return rp.inv().apply(c - p + rc.apply(org) - rp.apply(org)) @ axis
    quat = (rp.inv() * rc).as_quat()
    along, w = quat[:, :3] @ axis, quat[:, 3]
    if np.any(np.hypot(along, w) < 1e-10):
        raise ValueError("Undefined joint twist")
    angle = 2 * np.arctan2(along, w)
    # Start near the assembly rest orientation, independent of quaternion sign.
    return np.degrees(np.unwrap((angle + np.pi) % (2*np.pi) - np.pi))


def _interpolate(mechanism, driver, q, joints):
    """Piecewise linear interpolation in original waypoint order, as in coupled()."""
    wp = mechanism["waypoints"]
    coord = np.array([row[driver["name"]] for row in wp]) * _scale(driver)
    if len(wp) < 2 or not (np.all(np.diff(coord) > 0) or np.all(np.diff(coord) < 0)):
        raise ValueError("Expected strictly monotone driver coordinates")
    sign = np.sign(coord[-1] - coord[0])
    seg = np.clip(np.searchsorted(sign*coord, sign*q) - 1, 0, len(wp)-2)
    frac = np.clip((q - coord[seg]) / (coord[seg+1] - coord[seg]), 0., 1.)
    values = {}
    for j in joints:
        if j["type"] == "fixed":
            continue
        if j["type"] not in ("revolute", "prismatic", "continuous"):
            raise ValueError("Expected scalar joint coordinates on the mechanism path")
        v = np.array([point.get(j["name"], 0.) for point in wp], float)
        if v.shape != coord.shape or not np.isfinite(v).all():
            raise ValueError("Invalid reference path")
        values[j["name"]] = v[seg] + frac * (v[seg+1] - v[seg])
    return values, seg, frac


def _fk(path, values, n):
    """Batch equivalent of explore.pose for the scalar joint tree."""
    t, r = np.zeros((n, 3)), Rotation.identity(n)
    for j in path:
        if j["type"] == "fixed":
            continue
        axis = np.asarray(j["axis"], float)
        motion = values[j["name"]][:, None] * (axis / np.linalg.norm(axis))
        if _unit(j) == "mm":
            t += r.apply(motion)
        else:
            origin = np.asarray(j["origin_mm"])
            local = Rotation.from_rotvec(motion)
            t += r.apply(origin - local.apply(origin))
            r = r * local
    return t, r


def _measure(j, path, values, actual, q):
    """Compare corresponding joint datums in space and local joint travel."""
    rx, rr = _fk(path, values, len(q))
    ax, ar = actual
    org = np.asarray(j["origin_mm"])
    axis = np.asarray(j["axis"], float)
    axis = axis / np.linalg.norm(axis)
    ref, obs = rx + rr.apply(org), ax + ar.apply(org)
    desired = values[j["name"]] * _scale(j)
    tilt = np.linalg.norm(rr.apply(axis) - ar.apply(axis), axis=1)
    return dict(
        expected=(desired, ref, rr), observed=(q, obs, ar),
        position_mm=np.linalg.norm(obs - ref, axis=1),
        rotation_deg=np.degrees((rr.inv() * ar).magnitude()),
        tilt_deg=np.degrees(2*np.arcsin(np.clip(tilt/2, 0, 1))),
        **{"tracking_" + _unit(j): np.abs(q - desired)},
    )


def _state(series, index, unit):
    values, point, rot = series
    return dict(q=float(values[index]), unit=unit, point_mm=point[index].tolist(),
                rotation_wxyz=rot[index].as_quat()[[3, 0, 1, 2]].tolist())


def _crossings(q, goals, start):
    """Locate the ordered crossing frames, keeping distinct legs separate."""
    cuts = [start]
    previous = 0.
    for goal in goals:
        if np.sign(goal - previous) * (goal - q[cuts[-1]]) <= _EPS:
            break  # Crossing during settling cannot count as driver evidence.
        first = cuts[-1] + 1
        reached = np.flatnonzero(np.sign(goal - previous) * (q[first:] - goal) >= -_EPS)
        if not len(reached):
            break
        cuts.append(first + int(reached[0]))
        previous = goal
    return cuts


def _status(findings):
    return next((s for s in ("fail", "unknown") if any(f["status"] == s for f in findings)), "pass")

def _trial(source, mechanism, spec, trial, index, goals):
    driver = mechanism["driver"]
    names = [driver] + list(mechanism["followers"])
    targets = {j["name"]: j for j in spec["targets"]}
    js = {j["name"]: j for j in source["joints"]}
    paths = chains(source)
    direction = trial["direction"]
    findings, witnesses = [], []
    metrics = {}
    report = dict(trial_index=index, direction=direction, status="unknown",
                  phase=trial.get("phase", "drive"), joints=metrics,
                  findings=findings, witnesses=witnesses)

    def finding(status, joint, reason, **details):
        findings.append(dict(status=status, joint=joint, reason=reason,
                             trial_index=index, direction=direction, **details))

    before_drive = trial.get("drive_started") is False or trial.get("phase") == "settling" or (
        trial.get("peak_load") == 0 and not trial.get("driven_contact_steps")
    )
    if before_drive:
        report["phase"] = "settling"
        finding("unknown", driver, trial.get("reason") or "No applied drive",
                kind="no_drive", termination=trial.get("termination"))
        if not trial.get("trace"):
            return report

    trace = trial["trace"]
    times = np.array([frame["t"] for frame in trace], float)
    if not trace or not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
        raise ValueError("Missing frames or non-monotone sample times")
    start = trial.get("settled_frame", 0)
    if "drive_start_s" in trial:
        start = max(0, int(np.searchsorted(times, trial["drive_start_s"], side="right"))-1)
    if before_drive:
        start = len(trace)-1
    elif not 0 <= start < len(trace)-1:
        raise ValueError("No post-settling trajectory")
    poses = {targets[k][role]: None for k in names for role in ("parent", "child")}
    for part in poses:
        poses[part] = _poses(trace, part)
    actual = {}
    for name in names:
        t = targets[name]
        actual[name] = _coordinate(js[name], poses[t["parent"]], poses[t["child"]])
    q = np.array([frame["q"] for frame in trace], float)
    if q.shape != times.shape or trial["unit"] != _unit(js[driver]):
        raise ValueError("Invalid recorded driver coordinate or unit")
    if not np.allclose(q, actual[driver], atol=1e-7, rtol=0):
        raise ValueError("Recorded driver differs from the measured body poses")
    paths_used = {j["name"]: j for name in names for j in paths[js[name]["child"]]}
    values, seg, frac = _interpolate(mechanism, js[driver], q, paths_used.values())
    cuts = _crossings(q, goals, start)
    report.update(baseline_frame=start, baseline_time_s=float(times[start]),
                  driven_frames=len(times)-start-1, crossed=len(cuts)-1,
                  target_count=len(goals), cycles_completed=trial.get("cycles_completed"))
    valid = (not before_drive and trial["outcome"] in ("partial", "traversed") and not trial.get("reason")
             and trial.get("driven_contact_steps", 0) > 0 and trial.get("peak_load", 0) > 0)
    complete = (valid and trial["outcome"] == "traversed" and len(cuts) == len(goals)+1
                and trial.get("cycles_completed", 0) >= spec["cycles"])
    if not valid and not before_drive:
        finding("unknown", driver, trial.get("reason") or "Unverified physical drive",
                kind="incomplete_drive", termination=trial.get("termination"))
    elif valid and not complete:
        finding("unknown", driver, "Requested drive cycles not demonstrated",
                kind="driver_shortfall", crossed=len(cuts)-1, target_count=len(goals))

    for name in names:
        j, part = js[name], targets[name]["child"]
        unit = _unit(j)
        data = _measure(j, paths[j["child"]], values, poses[part], actual[name])
        expected, observed = data["expected"][0], data["observed"][0]
        signal = "tracking_" + unit
        limits = mechanism.get("tolerances", {}).get(name, {})
        required = np.array([row[name] for row in mechanism["waypoints"]]) * _scale(j)
        lo, hi = float(required.min()), float(required.max())
        measured = observed[min(start+1, len(observed)-1):]
        low = float(measured.min())
        high = float(measured.max())
        metrics[name] = dict(
            part=part, output=name in mechanism["outputs"], unit=unit, required=[lo, hi],
            observed=[low, high], lower_extra=max(0., lo-low), upper_extra=max(0., high-hi),
            lower_shortfall=max(0., low-lo), upper_shortfall=max(0., hi-high),
            peak_position_mm=float(data["position_mm"][start:].max()),
            peak_rotation_deg=float(data["rotation_deg"][start:].max()),
            peak_tilt_deg=float(data["tilt_deg"][start:].max()),
            peak_tracking_error=float(data[signal][start:].max()),
            as_assembled=_state(data["observed"], 0, unit),
            drive_start=None if before_drive else _state(data["observed"], start, unit),
            settling_change=float(observed[start]-observed[0]),
            end_minus_start=None if before_drive else float(observed[-1] - observed[start]),
            driven_range=None if before_drive else [low - float(observed[start]),
                                                   high - float(observed[start])],
        )

        if before_drive:
            # These samples record the assembly settling only.
            first = metrics[name]
            metrics[name] = {k: first[k] for k in ("part", "output", "unit", "as_assembled",
                                                    "drive_start", "settling_change", "driven_range")}
            metrics[name]["last_settling"] = _state(data["observed"], start, unit)
            continue

        # Do not subtract the initial deflection from absolute error. Also
        # expose the incremental response so the two effects are separable.
        expected_delta = expected[start:] - expected[start]
        response_error = observed[start:] - observed[start] - expected_delta
        metrics[name].update(expected_end_minus_start=float(expected_delta[-1]),
                             end_response_error=float(response_error[-1]),
                             peak_response_error=float(np.max(np.abs(response_error))))

        def witness(frame, metric, reason, measurement=True, goal=None):
            ref = _state(data["expected"], frame, unit)
            if goal is not None:
                # Requested driver progress is separate from the pose predicted
                # at the observed progress, which is the reference for replay.
                ref["next_goal"] = float(goal)
            obs = _state(data["observed"], frame, unit)
            witnesses.append(dict(
                kind="mechanism_tracking", mechanism=mechanism["name"], joint=name,
                driver=driver, direction=direction, trial_index=index, frame=frame,
                time_s=float(times[frame]), signal=metric, measurement_only=measurement,
                reason=reason, driver_value=float(q[frame]), driver_unit=trial["unit"],
                waypoint_segment=int(seg[frame]), waypoint_fraction=float(frac[frame]),
                expected=ref, observed=obs, part=part,
                error=dict(position_mm=float(data["position_mm"][frame]),
                           rotation_deg=float(data["rotation_deg"][frame]),
                           response=float(response_error[frame-start]),
                           coordinate=obs["q"]-ref["q"]),
            ))

        # A wall-clock cutoff leaves valid samples up to the last accepted step.
        # Numerical guard exits and pre-drive motion do not supply drive witnesses.
        if not valid:
            if ((trial.get("termination") or {}).get("kind") == "timeout"
                    and trial.get("driven_contact_steps", 0) > 0 and trial.get("peak_load", 0) > 0
                    and name in mechanism["outputs"]):
                peak = start + 1 + int(data[signal][start+1:].argmax())
                witness(peak, signal, "Sampled tracking difference before timeout")
            continue
        if name == driver and len(cuts) <= len(goals):
            goal = goals[len(cuts)-1]
            witness(len(trace)-1, "driver_travel", "Driver target not observed", goal=goal)
        violation = False
        for metric in ("position_mm", "rotation_deg", signal):
            key = ("position_mm" if unit == "mm" else "rotation_deg") if metric == signal else metric
            if key not in limits:
                continue
            peak = start + int(data[metric][start:].argmax())
            if data[metric][peak] > limits[key] + _EPS:
                violation = True
                finding("fail", name, "Explicit tracking limit exceeded", kind="tracking_limit",
                        frame=peak, signal=metric, limit=limits[key], actual=float(data[metric][peak]))
                witness(peak, metric, "Explicit tracking limit exceeded", measurement=False)

        if name != driver:
            for a, b in zip(cuts, cuts[1:]):
                change = expected[b]-expected[a]
                response = observed[b]-observed[a]
                # A missing or inverse transmission over a full leg contradicts
                # the requested direction regardless of the amount of free play.
                if abs(change) > _EPS and response*np.sign(change) <= _EPS:
                    reason = "No follower movement" if abs(response) <= _EPS else "Reversed follower"
                    finding("fail", name, reason, kind="response", frame=b, from_frame=a,
                            expected_change=float(change), observed_change=float(response), unit=unit)
                    witness(b, signal, reason, measurement=False)
                    violation = True
                    break
            if not violation and complete:
                short = max(metrics[name]["lower_shortfall"], metrics[name]["upper_shortfall"])
                allowance = limits.get("position_mm" if unit == "mm" else "rotation_deg")
                if short > (allowance or 0.) + _EPS:
                    finding("unknown", name, "Follower endpoint not demonstrated",
                            kind="follower_shortfall", shortfall=short, unit=unit)
        if not violation:
            # Preserve a signed lag observation. Never treat a default play
            # magnitude as a functional limit.
            peak = start + int(data[signal][start:].argmax())
            if data[signal][peak] > _EPS:
                witness(peak, signal, "Peak sampled tracking difference")
            else:
                for metric in ("position_mm", "rotation_deg"):
                    if metrics[name]["peak_" + metric] > _EPS:
                        peak = start + int(data[metric][start:].argmax())
                        witness(peak, metric, "Peak spatial difference")
                        break
        if name in mechanism["outputs"]:
            metrics[name]["legs"] = [
                dict(frame=i, time_s=float(times[i]), driver=float(q[i]),
                     expected=float(expected[i]), observed=float(observed[i]),
                     signed_lag=float(expected[i]-observed[i]))
                for i in cuts
            ]

    report["status"] = _status(findings)
    return report

def compare_trajectories(source, mechanism, spec, trials):
    """Return per-direction tracking evidence without imposing a generic tolerance."""
    result = dict(
        name=mechanism.get("name"), driver=mechanism.get("driver"), status="unknown",
        trials=[], findings=[], witnesses=[],
        scope="Sampled free-body poses against coupled FK at measured driver positions. "
              "Reference is clamped at path endpoints. Errors are lower bounds on sampled "
              "excursions. Missing endpoint evidence is not a certified motion limit.",
    )
    try:
        driver = mechanism["driver"]
        joint = next(j for j in source["joints"] if j["name"] == driver)
        cycles = spec["cycles"]
        if cycles < mechanism.get("required_cycles", 1):
            raise ValueError("Insufficient requested cycles")
        schedules_by_direction = {
            "positive" if goals[0] > 0 else "negative": np.asarray(goals) * _scale(joint)
            for goals in schedules(joint, cycles, spec["bidirectional"])
        }
        for i, trial in enumerate(trials):
            if trial["joint"] != driver:
                continue
            direction = trial["direction"]
            if direction not in schedules_by_direction:
                raise ValueError("Unexpected or duplicate drive direction")
            goals = schedules_by_direction.pop(direction)
            row = _trial(source, mechanism, spec, trial, i, goals)
            result["witnesses"].extend(row.pop("witnesses"))
            result["findings"].extend(row.pop("findings"))
            result["trials"].append(row)
        if schedules_by_direction:
            raise ValueError("Missing driver trial for " + ", ".join(schedules_by_direction))
        result["status"] = _status(result["findings"])
    except (*_INVALID, StopIteration) as exc:
        result["findings"].append(dict(status="unknown", reason=str(exc) or "Invalid trace",
                                       joint=result["driver"], kind="incomplete_trace"))
    issues = [f for f in result["findings"] if f["status"] == result["status"]]
    if issues:
        result["reason"] = issues[0]["reason"]
    # Keep first violations and output witnesses ahead of passive observations.
    result["witnesses"].sort(key=lambda w: (
        w["measurement_only"], w["joint"] not in mechanism["outputs"], w["trial_index"]))
    result["witness_count"] = len(result["witnesses"])
    result["witnesses"] = result["witnesses"][:12]
    return result


def replay_witness(source, mechanism, spec, trials, witness):
    """Re-decode an archived contact measurement. Does not rerun the physics."""
    report = compare_trajectories(source, mechanism, spec, trials)
    for row in report["witnesses"]:
        if all(row[k] == witness.get(k) for k in row):
            frame = trials[row["trial_index"]]["trace"][row["frame"]]
            return dict(status="replayed", witness=row, frame=frame,
                        scope="Original drive evidence only. A revision needs a new simulation.")
    return dict(status="unknown", reason="The supplied trace did not reproduce the measurement.")

