"""One independent input for a prescribed operating branch of a closed loop.

Only a host declaration changes which strokes C2 must exercise. A sampled curve
can suggest a driver but cannot prove either physical closure or uniqueness.
"""

from copy import deepcopy
import math
import re

import numpy as np


_FIELDS = {
    "name", "topology", "driver", "followers", "outputs", "coupled_test",
    "virtual_outputs", "drive_limits", "tolerances",
}


def _finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _names(values, field, *, empty=False):
    if (not isinstance(values, list) or (not empty and not values)
            or any(not isinstance(k, str) or not k.strip() for k in values)
            or len(set(values)) != len(values)):
        raise ValueError(f"Expected distinct joint names for {field}")
    return list(values)


def _monotone(values):
    return (all(a < b for a, b in zip(values, values[1:]))
            or all(a > b for a, b in zip(values, values[1:])))


def _path(source, test):
    """Read a complete branch without silently filling missing follower samples."""
    args = test.get("args") if isinstance(test, dict) else None
    if (not isinstance(args, dict) or test.get("op") != "coupled"
            or set(args) != {"waypoints"}):
        raise ValueError("Expected one coupled test with waypoints")
    rows = args["waypoints"]
    if not isinstance(rows, list) or len(rows) < 2 or any(not isinstance(r, dict) for r in rows):
        raise ValueError("Expected at least two joint coordinate maps")
    joints = {j["name"]: j for j in source["joints"]}
    if len(joints) != len(source["joints"]):
        raise ValueError("Duplicate joint names in source")
    keys = set().union(*rows)
    if keys - joints.keys():
        raise ValueError("Unknown coordinate in coupled test")
    series = {}
    for name, joint in joints.items():
        if name not in keys:
            continue
        if joint["type"] not in ("revolute", "prismatic"):
            raise ValueError(f"{name} needs a bounded revolute or prismatic coordinate")
        values = [row.get(name, 0) for row in rows]
        if not all(_finite(value) for value in values):
            raise ValueError(f"Expected finite scalar samples for {name} in radians or mm")
        if not any(values):
            continue
        # A lone {} is the explicit rest pose used by existing coupled tests.
        if any(row and name not in row for row in rows):
            raise ValueError(f"Missing sample for {name} in coupled path")
        limits = joint.get("limits")
        if (not isinstance(limits, (list, tuple)) or len(limits) != 2
                or not all(_finite(v) for v in limits)
                or not limits[0] <= 0 <= limits[1] or limits[0] == limits[1]):
            raise ValueError(f"Expected finite nonempty travel including zero for {name}")
        lo, hi = min(values), max(values)
        # Allow only numerical roundoff on inward endpoints. Membership itself
        # agrees with verification.explore.coupled, including strict bounds.
        if (lo < limits[0] or hi > limits[1] or lo == hi
                or not math.isclose(lo, limits[0], rel_tol=1e-9, abs_tol=1e-12)
                or not math.isclose(hi, limits[1], rel_tol=1e-9, abs_tol=1e-12)):
            raise ValueError(f"Path must cover the full source range of {name} within its limits")
        series[name] = values
    if len(series) < 2:
        raise ValueError("A mechanism needs both an input and moving followers")
    if not any(all(row.get(k, 0) == 0 for k in series) for row in rows):
        raise ValueError("Path must contain the assembled rest pose at a common waypoint")
    return joints, series


def _check_remote_output(source, joint, gap):
    """Conservative separation of the two original links at rest only."""
    def box(key):
        link = source.get("links", {}).get(joint.get(key), {})
        try:
            boxes = np.asarray([v["bounds_mm"] for v in link["visuals"]], dtype=float)
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            raise ValueError("A virtual output needs measured source bounds") from exc
        if (boxes.ndim != 3 or boxes.shape[1:] != (2, 3)
                or not np.isfinite(boxes).all() or (boxes[:, 0] > boxes[:, 1]).any()):
            raise ValueError("Invalid source bounds for virtual output")
        return boxes[:, 0].min(axis=0), boxes[:, 1].max(axis=0)

    lo, hi = box("parent")
    a, b = box("child")
    distance = np.linalg.norm(np.maximum(0, np.maximum(lo - b, a - hi)))
    if not math.isfinite(distance) or distance <= gap:
        raise ValueError(f"Cannot exclude a direct interface for {joint['name']} at rest")


def _limits(record, members):
    drive = record.get("drive_limits", {})
    if (not isinstance(drive, dict) or ("drive_limits" in record and not drive)
            or set(drive) - {"max_effort", "speed"}
            or any(not _finite(x) or x <= 0 for x in drive.values())):
        raise ValueError("drive_limits requires positive max_effort and/or speed")
    tolerances = record.get("tolerances", {})
    if not isinstance(tolerances, dict) or not tolerances.keys() <= members:
        raise ValueError("Tolerances must be keyed by participating coordinates")
    for name, entry in tolerances.items():
        if (not isinstance(entry, dict) or not entry
                or set(entry) - {"position_mm", "rotation_deg"}
                or any(not _finite(x) or x < 0 for x in entry.values())):
            raise ValueError(f"Invalid position_mm or rotation_deg tolerance for {name}")


def resolve_mechanisms(source, contract):
    """Return validated, detached records. Legacy coupled tests stay diagnostic."""
    declarations = contract.get("mechanisms", [])
    if not isinstance(declarations, list):
        raise ValueError("mechanisms must be a list")
    tests = contract.get("tests", [])
    used = set()
    names = set()
    groups = []
    for record in declarations:
        if (not isinstance(record, dict) or set(record) - _FIELDS
                or record.get("topology") != "closed_loop"):
            raise ValueError("Expected a closed_loop mechanism with known fields")
        name = record.get("name")
        if (not isinstance(name, str) or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_-]{0,63}", name)
                or name in names):
            raise ValueError("Expected distinct mechanism identifiers")
        index = record.get("coupled_test")
        if (not isinstance(tests, list) or type(index) is not int or not 0 <= index < len(tests)):
            raise ValueError(f"{name} needs a valid zero-based coupled_test index")
        joints, series = _path(source, tests[index])
        driver = record.get("driver")
        if not isinstance(driver, str) or driver not in series or not _monotone(series[driver]):
            raise ValueError(f"{name} needs one strictly monotone driver")
        followers = _names(record.get("followers", [k for k in series if k != driver]), "followers")
        if set(followers) != series.keys() - {driver}:
            raise ValueError(f"{name} followers must match every other varying coordinate")
        outputs = _names(record.get("outputs"), "outputs")
        virtual = _names(record.get("virtual_outputs", []), "virtual_outputs", empty=True)
        if not set(virtual) <= set(outputs) <= set(followers):
            raise ValueError("Every output must be a follower and every virtual output monitored")
        for k in virtual:
            gap = contract.get("gap_mm")
            if not isinstance(gap, (tuple, list)) or len(gap) != 2 or not _finite(gap[1]) or gap[1] < 0:
                raise ValueError("A virtual output needs the host interface gap interval")
            _check_remote_output(source, joints[k], gap[1])
        if used.intersection(series):
            raise ValueError("Closed-loop mechanisms must have disjoint coordinates")
        _limits(record, series.keys())
        names.add(name)
        used.update(series)
        path = [dict(zip(series, sample)) for sample in zip(*series.values())]
        groups.append(dict(deepcopy(record), followers=followers, virtual_outputs=virtual,
                           waypoints=path, tolerances=deepcopy(record.get("tolerances", {}))))
    return groups


def _lead_candidates(joints, series, drivers):
    """Look for one-turn or longer rotary inputs with aligned proportional slides."""
    evidence = []
    for name in drivers:
        rot = joints[name]
        q = np.asarray(series[name], dtype=float)
        if rot["type"] != "revolute" or abs(q[-1] - q[0]) < math.tau - 1e-9:
            continue
        for other, samples in series.items():
            slide = joints[other]
            if slide["type"] != "prismatic":
                continue
            if "axis" not in rot or "axis" not in slide:
                continue
            u, v = np.asarray([rot["axis"], slide["axis"]], dtype=float)
            scale = np.linalg.norm(u) * np.linalg.norm(v)
            if not scale or not math.isclose(abs(u @ v), scale, rel_tol=1e-8):
                continue
            ratio = (samples[-1] - samples[0]) / (q[-1] - q[0])
            if np.allclose(q * ratio, samples, rtol=1e-8, atol=1e-10):
                evidence.append(dict(driver=name, follower=other,
                                     signed_lead_mm_per_turn=float(ratio * math.tau)))
    return evidence


def suggest_mechanisms(source, contract):
    """Offer C1 hypotheses without inferring a mechanical constraint from correlation."""
    frozen = {g["coupled_test"]: g for g in resolve_mechanisms(source, contract)}
    result = []
    for i, test in enumerate(contract.get("tests", [])):
        if not isinstance(test, dict) or test.get("op") != "coupled":
            continue
        try:
            joints, series = _path(source, test)
        except ValueError as exc:
            result.append(dict(coupled_test=i, state="unsupported", verified=False,
                               basis=str(exc), driver=None, driver_candidates=[],
                               followers=[], outputs=[]))
            continue
        candidates = [k for k, values in series.items() if _monotone(values)]
        lead = _lead_candidates(joints, series, candidates)
        screws = {r["driver"] for r in lead}
        group = frozen.get(i)
        if group:
            driver = group["driver"]
            state, basis = "declared", "Host-selected operating input"
        elif len(candidates) == 1:
            driver = candidates[0]
            state, basis = "suggested", "Only strictly monotone coordinate"
        elif len(screws) == 1:
            driver = next(iter(screws))
            state, basis = "suggested", "Aligned rotary and sliding coordinates with constant lead"
        else:
            driver = None
            state, basis = "ambiguous", "The sampled branch does not identify a unique actuator"
        followers = [k for k in series if k != driver] if driver else []
        result.append(dict(
            coupled_test=i, state=state, verified=False, basis=basis,
            driver=driver, driver_candidates=candidates,
            followers=followers, outputs=group["outputs"] if group else [],
            virtual_outputs=group["virtual_outputs"] if group else [],
            lead_candidates=lead,
        ))
    return result

