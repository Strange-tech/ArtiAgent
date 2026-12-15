"""Choose local contact experiments from an operating path, never from object IDs.

Selection resolutions control where to spend computation. They impose no
acceptance tolerance. A finite proposal list cannot enumerate all failure modes.
"""
import math

import numpy as np
from scipy.signal import find_peaks
from scipy.spatial.transform import Rotation

from .local_geometry import body_poses, proximity_profile


def coordinates(driver, group, q):
    """Interpolate the same branch used by coupled() in *unwrapped* coordinates."""
    if not group:
        return {driver: float(q)}
    points = sorted(group["waypoints"], key=lambda p: p[driver])
    axis = [p[driver] for p in points]
    if q < axis[0] or q > axis[-1]:
        raise ValueError("Local start outside the prescribed branch")
    return {n: float(np.interp(q, axis, [p[n] for p in points]))
            for n in [driver, *group["followers"]]}


def _gravity(plan, source, bodies, samples):
    """Derivative of nominal potential energy along the operating branch."""
    names = list(bodies)
    mass = np.array([bodies[n]["mass_kg"] for n in names])
    centers = np.array([bodies[n]["com_mm"] for n in names])
    energy = []
    for sample in samples:
        frame = body_poses(plan, source, sample)
        rows = np.array([frame[n] for n in names])
        moved = rows[:, :3] + Rotation.from_quat(rows[:, [4, 5, 6, 3]]).apply(centers)
        energy.append(float((moved[:, 2]-centers[:, 2]) @ mass * .00981))
    return np.asarray(energy)


def _extrema(values, periodic, prominence):
    """Find prominent interior extrema including a periodic seam only once."""
    if periodic:
        n = len(values)-1
        v = np.tile(values[:-1], 3)
        indices, _ = find_peaks(v, prominence=prominence)
        return [int(i-n) for i in indices if n <= i < 2*n]
    return find_peaks(values, prominence=prominence)[0].tolist()


def events(target, group, axis, samples, gaps, energy, gap_scale):
    """Return physically interesting poses and reasons on an increasing driver axis."""
    periodic = target["type"] == "continuous"
    lo, hi = axis[0], axis[-1]
    rows = []

    def add(q, kind, **meta):
        rows.append(dict(q=float(q), kind=kind, **meta))

    if not periodic:
        add(lo, "lower_end")
        add(hi, "upper_end")
    # Detect directional changes, dwells and abrupt changes in transmission.
    for name in group["followers"] if group else []:
        y = np.array([p[name] for p in samples])
        velocity = np.diff(y) / np.diff(axis)
        scale = abs(velocity).max()
        if scale == 0:
            continue
        sign = np.sign(np.where(abs(velocity) < 1.e-9*scale, 0., velocity))
        for i in range(1, len(velocity)):
            if sign[i] != sign[i-1]:
                add(axis[i], "follower_reversal" if sign[i]*sign[i-1] < 0 else "dwell_edge",
                    follower=name)
            elif abs(velocity[i]-velocity[i-1]) > .30*scale:
                add(axis[i], "transmission_change", follower=name)
    # Potential extrema change the gravity load direction. A separate peak
    # in its derivative indicates a high load even if it never reverses.
    if np.ptp(energy) > 1.e-10:
        for direction in (-1., 1.):
            for i in _extrema(direction*energy, periodic, .03*np.ptp(energy)):
                add(axis[i], "gravity_reversal")
        torque = abs(np.gradient(energy, axis))
        for i in _extrema(torque, periodic, max(1.e-10, .12*torque.max())):
            add(axis[i], "gravity_peak")
    # Ignore tiny mesh-facet ripples compared to the assembly's own gap.
    for pair in sorted(set().union(*(set(g) for g in gaps))):
        y = np.array([g.get(pair, 2.) for g in gaps])
        for i in _extrema(-y, periodic, max(1.e-6, .2*gap_scale)):
            add(axis[i], "clearance_minimum", parts=list(pair), gap_mm=float(y[i]))
    return rows


def _windows(target, group, limits, events):
    """Merge close events only if a common window actually contains them."""
    name, kind = target["name"], target["type"]
    periodic = kind == "continuous"
    lo, hi = limits
    span = hi-lo
    speed = ((group or {}).get("drive_limits") or {}).get("speed", 110. if kind == "prismatic" else 4.)
    # Shorten the excursion on small strokes. Long drives cost roughly the
    # same nominal time per event, regardless of the number of turns.
    # When the whole stroke is shorter than a gravity initialization, a
    # smooth joint can start in the middle and test each half independently.
    smooth = {e["kind"] for e in events} == {"lower_end", "upper_end"}
    compact = smooth and span/speed <= .24
    width = span/2 if compact else min(span*.20, speed*.18)
    if not math.isfinite(width) or width <= 0:
        raise ValueError("Expected a positive local stroke")
    grouped = []
    for event in sorted(events, key=lambda r:r["q"]):
        q = event["q"]
        if grouped and q - grouped[-1][0]["q"] <= width*.65:
            grouped[-1].append(event)
        else:
            grouped.append([event])
    if periodic and len(grouped) > 1 and grouped[0][-1]["q"]+span-grouped[-1][0]["q"] <= width*.65:
        grouped[0] = [dict(e, q=e["q"]-span) for e in grouped.pop()] + grouped[0]
    # A smooth branch with no interior landmark gets one representative
    # reversal. A periodic branch has no artificial lower or upper stop.
    if periodic and not grouped:
        grouped.append([dict(kind="periodic_phase", q=0.)])
    elif smooth and not compact:
        grouped.insert(1, [dict(kind="smooth_span", q=float((lo+hi)/2))])
    windows = []
    for cluster in grouped:
        a, b = cluster[0]["q"], cluster[-1]["q"]
        q = (a+b)*.5
        kinds = {e["kind"] for e in cluster}
        if "lower_end" in kinds or "upper_end" in kinds:
            lower = "lower_end" in kinds
            q = lo if lower else hi
            start = (lo+hi)/2 if compact else (q+width if lower else q-width)
            goals = [q, start]
        elif kinds & {"smooth_span", "periodic_phase"}:
            start = q
            goals = [q+width/2, q-width/2, q]
        else:
            start = q-width/2
            if not periodic:
                start = min(max(start, lo), hi-width)
            goals = [min(hi, start+width) if not periodic else start+width, start]
        windows.append(dict(joint=name, unit="mm" if kind=="prismatic" else "rad",
                            mechanism=group["name"] if group else None,
                            events=cluster, start=float(start), goals=list(map(float, goals)),
                            coordinates=coordinates(name, group, start),
                            nominal_drive_s=float(sum(abs(np.diff([start, *goals])))/speed)))
    # Budget pressure should not leave all the interior cases ahead of one end.
    return sorted(windows, key=lambda w:not any(e["kind"].endswith("_end") for e in w["events"]))


def _repeated_gaps(events, plan, source, driver, group, midpoint):
    """Sample one instance of repeated relative poses of the same part pair.

    Only the local configuration of those two bodies repeats. Keep the other
    locations explicit, since the load and the rest of the assembly can differ.
    """
    kept, representatives = [], {}
    for event in sorted(events, key=lambda e: abs(e["q"]-midpoint)):
        if event["kind"] != "clearance_minimum":
            kept.append(event)
            continue
        a, b = event["parts"]
        frame = body_poses(plan, source, coordinates(driver, group, event["q"]))
        def transform(name):
            v = np.asarray(frame[name])
            return v[:3], Rotation.from_quat(v[[4, 5, 6, 3]])
        x, r = transform(a)
        y, s = transform(b)
        relative = np.r_[r.inv().apply(y-x), (r.inv()*s).as_matrix().ravel()]
        key = (a,b)
        same = next((ref for pose,ref in representatives.get(key, [])
                     if np.allclose(relative, pose, rtol=0., atol=1.e-6)), None)
        if same is None:
            representatives.setdefault(key, []).append((relative, event))
            kept.append(event)
        else:
            same.setdefault("other_occurrences_unverified", []).append(event["q"])
    return kept


def schedule(meshes, plan, source, spec, groups=()):
    by_driver = {g["driver"]:g for g in groups}
    passive = {n for g in groups for n in g["followers"]}
    result = dict(windows=[], drivers=[], unresolved=[],
                  scope="Candidate local reversals from sampled geometry, gravity and transmission. "
                        "Sampling does not bound missed events or certify continuous travel.")
    for j in spec["targets"]:
        name = j["name"]
        if name in passive:
            continue
        if j["type"] not in ("continuous", "revolute", "prismatic"):
            result["unresolved"].append(dict(joint=name, reason="Requires the multi-axis chart protocol"))
            continue
        group = by_driver.get(name)
        if group:
            knots = sorted(float(p[name]) for p in group["waypoints"])
            lo, hi = knots[0], knots[-1]
        else:
            lo, hi = j["limits"]
            knots = [lo, hi]
        # Always include all source knots. Use a finer grid on long paths.
        scale = (max(spec["bodies"][j["child"]]["radius_mm"]*.1, 1.e-6)
                 if j["type"] == "prismatic" else math.pi/8)
        n = max(12, min(64, math.ceil((hi-lo)/scale)))
        # Snap the grid to nearby source knots to avoid tiny derivative steps.
        grid = [q for q in np.linspace(lo,hi,n+1)
                if min(abs(q-k) for k in knots) > (hi-lo)/(n*4)]
        axis = np.array(sorted([*knots, *grid]))
        samples = [coordinates(name, group, q) for q in axis]
        energy = _gravity(plan, source, spec["bodies"], samples)
        try:
            distances = proximity_profile(meshes, plan, source, samples, radius_mm=2.)
        except (ValueError, RuntimeError, ArithmeticError) as exc:
            distances = [{} for _ in samples]
            result["unresolved"].append(dict(joint=name, reason="Proximity unavailable: "+str(exc)))
        candidates = events(j, group, axis, samples, distances, energy, spec["min_initial_gap_mm"])
        distinct = _repeated_gaps(candidates, plan, source, name, group, (lo+hi)/2)
        windows = _windows(j, group, (lo, hi), distinct)
        result["drivers"].append(dict(joint=name, bounds=[lo, hi], samples=len(samples),
                                      candidate_events=len(candidates),
                                      events=sum(len(w["events"]) for w in windows),
                                      windows=len(windows), periodic=j["type"]=="continuous"))
        result["windows"].extend(windows)
    for index, w in enumerate(result["windows"]):
        w["id"] = f'window-{index+1:03d}'
    return result
