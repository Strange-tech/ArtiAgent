"""Reconstruct short C2 drives from saved body poses, including the pre-load interval.

Each replay starts from a known branch of the prescribed path. Sampled crossings
belong to that local trial only, even when several windows overlap.
"""
import math

import numpy as np

from ..mechanism_trace import _coordinate, _crossings, _interpolate, _poses, _scale, _unit


# Decoding roundoff for coordinates expressed in degrees or millimetres.
_EPS = 1e-7


def _same(a, b):
    return np.shape(a) == np.shape(b) and np.allclose(a, b, rtol=0, atol=_EPS)


def _range(series):
    return [float(series.min()), float(series.max())]


def _body_trace(spec, window, trace):
    """Check initial transforms for all hardware, independent of quaternion sign."""
    parts = set(spec.get("bodies", window["poses"]))
    if (set(window["poses"]) != parts or spec["fixture"] not in parts
            or any(set(f["poses"]) != parts for f in trace)):
        raise ValueError("Local pose inventory differs from the assembly")
    poses = {}
    for part in parts:
        t, r = _poses(trace, part)
        t0, r0 = _poses([window], part)
        if not _same(t[0], t0[0]) or (r[0].inv() * r0[0]).magnitude() > _EPS:
            raise ValueError(f"Incorrect initial pose for {part}")
        if part == spec["fixture"] and (np.max(abs(t)) > _EPS or np.max(r.magnitude()) > _EPS):
            raise ValueError("Fixture moved in local trial")
        poses[part] = t, r
    return poses


def _coordinates(source, group, spec, window, trial):
    driver, trace = window["joint"], trial["trace"]
    if (trial["local_id"] != window["id"] or trial["joint"] != driver
            or (group and group["driver"] != driver)):
        raise ValueError("Local trial does not match the requested window")
    names = [driver] + (group["followers"] if group else [])
    js = {j["name"]: j for j in source["joints"] if j["name"] in names}
    targets = {j["name"]: j for j in spec["targets"]}
    if (any(j["type"] not in ("prismatic", "revolute", "continuous") for j in js.values())
            or trial["unit"] != _unit(js[driver])):
        raise ValueError("Expected scalar coordinates in mm or degrees")
    path = np.asarray([window["start"], *window["goals"]], float) * _scale(js[driver])
    if (path.ndim != 1 or len(path) < 2 or not np.isfinite(path).all()
            or np.any(np.diff(path) == 0) or not _same(path[0], trial["start"])
            or not _same(path[1:], trial["goals"])):
        raise ValueError("Invalid or changed local drive targets")
    times = np.array([f["t"] for f in trace], float)
    q = np.array([f["q"] for f in trace], float)
    if (not trace or times.ndim != 1 or q.shape != times.shape or times[0] != 0
            or not np.isfinite([times, q]).all() or np.any(np.diff(times) <= 0)
            or not _same(q[0], path[0])):
        raise ValueError("Invalid local time series or starting coordinate")
    poses = _body_trace(spec, window, trace)
    # Driver phase comes from the requested start, never from the worker's
    # crossing labels. The reference trajectory is evaluated at the input
    # actually recorded, including any settling before the first applied load.
    expected = {driver: q}
    if group:
        values, _, _ = _interpolate(group, js[driver], q, js.values())
        expected.update({n: values[n] * _scale(js[n]) for n in group["followers"]})
    actual = {}
    for name in names:
        joint, target = js[name], targets[name]
        x = _coordinate(joint, poses[target["parent"]], poses[target["child"]])
        phase = expected[name][0]
        if name in window.get("coordinates", {}):
            if not _same(window["coordinates"][name] * _scale(joint), phase):
                raise ValueError(f"Initial coordinate disagrees with prescribed path for {name}")
        if _unit(joint) == "deg":
            x += 360. * round((phase - x[0]) / 360.)
            if np.any(np.abs(np.diff(x)) >= 180. - _EPS):
                raise ValueError(f"Ambiguous half-turn between samples for {name}")
        if not np.isfinite(x).all() or not _same(x[0], phase):
            raise ValueError(f"Initial body poses disagree with {name}")
        if name == driver and not _same(x, q):
            raise ValueError("Driver projection disagrees with body poses")
        actual[name] = x
    return js, times, path, expected, actual


def _metrics(actual, expected, start, times, path=None):
    observed, reference = actual[start:], expected[start:]
    delta, ideal = observed - observed[0], reference - reference[0]
    residual = delta - ideal
    peak = int(np.argmax(abs(residual)))
    row = dict(
        observed=_range(observed), driven_range=_range(delta), end_minus_start=float(delta[-1]),
        minimum_frame=start + int(np.argmin(observed)), maximum_frame=start + int(np.argmax(observed)),
    )
    if path is not None:
        # No time law is imposed on the input. Comparing its pose to itself
        # would give a misleading zero error even when the driver is stuck.
        requested = np.r_[observed[0], path[1:]]
        return dict(row, reference="commanded_goals", expected=_range(requested),
                    expected_driven_range=_range(requested - observed[0]),
                    expected_end_minus_start=float(path[-1] - observed[0]),
                    end_response_error=float(observed[-1] - path[-1]))
    return dict(row, reference="measured_driver", expected=_range(reference),
                expected_driven_range=_range(ideal), expected_end_minus_start=float(ideal[-1]),
                end_response_error=float(residual[-1]), peak_response_error=float(abs(residual[peak])),
                peak_tracking_error=float(np.max(abs(observed - reference))),
                peak_frame=start + peak, peak_time_s=float(times[start + peak]))


def _legs(trial, times, path, start, actual, expected):
    """Recheck each ordered crossing and distinguish the approach from the return."""
    driver = trial["joint"]
    q = actual[driver]
    # _crossings expects a zero nominal start. The measured start can differ
    # after settling, and a goal already exceeded then receives no credit.
    cuts = _crossings(q - path[0], path[1:] - path[0], start)
    rows = []
    issues = []
    for i, leg in enumerate(trial["legs"]):
        a, b = leg["start_frame"], leg["end_frame"]
        if (i + 1 >= len(path) or a != cuts[i] or not a <= b < len(q)
                or not _same(leg["target"], path[i + 1]) or not _same(leg["at"], q[b])
                or not _same(leg["t"], times[b])):
            raise ValueError("Leg indices or endpoints do not match the local drive")
        reached = i + 1 < len(cuts)
        if reached != leg["reached"] or (reached and (
                b != cuts[i + 1] or b != leg["crossing_frame"]
                or not _same(leg["first_crossing_s"], times[b]))):
            raise ValueError("Local crossing disagrees with sampled poses")
        if (leg["directed_effort"] is not True or type(leg["driven_contact_steps"]) is not int
                or leg["driven_contact_steps"] <= 0):
            raise ValueError("Leg lacks directed effort or driven contact")
        responses = {}
        for name in actual:
            change = float(actual[name][b] - actual[name][a])
            reference = float(path[i+1] if name == driver else expected[name][b])
            intended = float(reference - expected[name][a])
            direction = ("no_net_change_expected" if abs(intended) <= _EPS
                         else "stationary" if abs(change) <= _EPS
                         else "opposite" if intended * change < 0 else "aligned")
            if direction in ("stationary", "opposite"):
                issues.append(dict(joint=name, leg=i, frame=b, direction=direction))
            responses[name] = dict(expected_change=intended, observed_change=change,
                                   expected=reference, observed=float(actual[name][b]),
                                   direction=direction)
        rows.append(dict(start_frame=a, end_frame=b, time_s=float(times[b]),
                         target=float(path[i+1]), reached=reached,
                         crossing_frame=b if reached else None, joints=responses))
    if not rows or rows[-1]["end_frame"] != len(q)-1 or len(cuts)-1 != sum(r["reached"] for r in rows):
        raise ValueError("Incomplete local leg records")
    return rows, len(cuts)-1, issues


def _turns(window, driver, js, legs, actual, expected, issues):
    """A follower can reverse inside one input leg and end where it started."""
    events = [e for e in window.get("events", []) if e["kind"] in ("follower_reversal", "dwell_edge")]
    for i, leg in enumerate(legs):
        a, b = leg["start_frame"], leg["end_frame"]
        q = actual[driver]
        for name in sorted({e["follower"] for e in events}):
            split = {a, b}
            for event in events:
                if event["follower"] != name:
                    continue
                value = event["q"] * _scale(js[driver])
                if min(q[a], q[b]) < value < max(q[a], q[b]):
                    crossed = np.flatnonzero(np.sign(q[b]-q[a]) * (q[a:b+1]-value) >= -_EPS)
                    if len(crossed):
                        split.add(a + int(crossed[0]))
            cuts = sorted(split)
            if len(cuts) == 2:
                continue
            segments = []
            for v, w in zip(cuts, cuts[1:]):
                diff = float(actual[name][w] - actual[name][v])
                target = float(expected[name][w] - expected[name][v])
                segments.append(dict(start_frame=v, end_frame=w, expected_change=target,
                                     observed_change=diff))
                if abs(target) > _EPS and np.sign(target)*diff <= _EPS:
                    issues.append(dict(joint=name, leg=i, frame=w, from_frame=v,
                                       direction="stationary" if abs(diff) <= _EPS else "opposite"))
            leg["joints"][name]["segments"] = segments


def measure(source, group, spec, window, trial):
    """Audit one independent local probe. Never promote it to full-stroke evidence."""
    result = dict(status="unknown", reason=None, crossed=0, legs=[], joints={},
                  scope="Local contact samples only. No full traverse or cycle credit.")
    try:
        js, times, path, expected, actual = _coordinates(source, group, spec, window, trial)
        t0 = trial["drive_start_s"]
        if not math.isfinite(t0) or t0 < 0:
            raise ValueError("Invalid drive start time")
        start = int(np.searchsorted(times, t0, side="right")) - 1
        if trial["drive_started"] and (
                not _same(times[start], t0) or trial["settled_frame"] != start):
            raise ValueError("Missing or inconsistent pre-drive frame")
        result.update(local_id=window["id"], joint=window["joint"], target_count=len(path)-1,
                      baseline_frame=start, baseline_time_s=float(times[start]))
        powered = (trial["drive_started"] is True and start < len(times)-1
                   and math.isfinite(trial["peak_load"]) and trial["peak_load"] > 0
                   and type(trial["driven_contact_steps"]) is int and trial["driven_contact_steps"] > 0)
        interruption = (trial.get("termination") or {}).get("kind")
        for name, values in actual.items():
            row = dict(unit=_unit(js[name]), output=bool(group and name in group["outputs"]),
                       initial=float(values[0]), drive_start=float(values[start]) if powered else None,
                       settling_change=float(values[start] - values[0]))
            if powered and interruption in (None, "timeout"):
                row.update(_metrics(values, expected[name], start, times,
                                    path if name == window["joint"] else None))
            result["joints"][name] = row
        if not powered or interruption or trial["outcome"] == "inconclusive":
            result["reason"] = trial.get("reason") or interruption or "No verified drive"
            if interruption != "timeout" or not powered:
                return result
        legs, count, issues = _legs(trial, times, path, start, actual, expected)
        _turns(window, window["joint"], js, legs, actual, expected, issues)
        complete = count == len(path)-1
        if not result["reason"] and trial["outcome"] != ("sampled" if complete else "partial"):
            raise ValueError("Worker outcome inconsistent with ordered crossings")
        result.update(crossed=count, legs=legs, response_issues=issues)
        if not result["reason"]:
            result["status"] = "sampled" if complete and not issues else "partial"
            if issues:
                result["reason"] = "Measured direction differs from the prescribed response"
            elif not complete:
                result["reason"] = trial.get("reason") or "Local driver goal not observed"
    except (KeyError, TypeError, ValueError, IndexError, AttributeError, ArithmeticError) as exc:
        result.update(status="unknown", reason=str(exc) or "Invalid local trace")
    return result
