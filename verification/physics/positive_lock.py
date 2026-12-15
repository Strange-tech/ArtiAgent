"""Geometry and load probes for discrete locks. No design fields are executed."""
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from ..solids import SurfaceDistances, solid, unit


def stations(limits, teeth):
    if type(teeth) is not int or not 2 <= teeth <= 1024:
        raise ValueError("A declared integer tooth count is needed for a detent experiment")
    pitch = 2 * math.pi / teeth
    lo, hi = limits
    # A partial pitch at an end is not evidence of an indexed seat.
    if not (math.isfinite(lo) and math.isfinite(hi) and lo <= 0 <= hi and lo < hi):
        raise ValueError("Expected a finite source range containing zero")
    first, last = round(lo / pitch), round(hi / pitch)
    if (last <= first or last - first > 64 or
            max(abs(first * pitch - lo), abs(last * pitch - hi)) > 1e-7):
        raise ValueError("The phase-zero seat grid does not span the source range")
    return [i * pitch for i in range(first, last + 1)]


def axial_profile(moving, fixed, origin, axis, angles, max_search):
    """Conservative advance to first contact along either seating direction.

    The gap is Lipschitz in axial translation. Check that the measured axial
    closure in a valley exceeds the available closure halfway to its neighbor.
    Contact is a numerical bracket, not proof of a load-bearing tooth.
    """
    m, f = solid(moving), solid(fixed)
    distances = SurfaceDistances()
    tolerance = 1e-5

    def first_touch(theta, sign):
        pose = np.eye(4)
        rot = Rotation.from_rotvec(axis * theta).as_matrix()
        pose[:3, :3] = rot
        distance = 0.
        for _ in range(256):
            pose[:3, 3] = origin - rot @ origin + sign * distance * axis
            gap = distances.gap(m, f, pose)
            if gap <= tolerance:
                return distance
            distance += .95 * gap
            if distance > max_search:
                break
        return None

    mids = [(l + r) / 2 for l, r in zip(angles, angles[1:])]
    probes = []
    for sign in (-1, 1):
        seats = [first_touch(a, sign) for a in angles]
        between = [first_touch(a, sign) for a in mids]
        relief = (None if None in seats + between else min(seats) - max(between))
        probes.append(dict(sign=sign, seats_mm=seats, midpoints_mm=between, relief_mm=relief))
    candidates = [p for p in probes if p['relief_mm'] is not None and
                  p['relief_mm'] > 4 * tolerance and min(p['midpoints_mm']) > tolerance]
    return dict(probes=probes, tolerance_mm=tolerance,
                seat_profile=max(candidates, key=lambda p:p['relief_mm']) if candidates else None)


def discrete_probe(meshes, plan, source, name, demand, out=None, cycles=1):
    from .free import describe

    record = plan.get("joint_protocols", {}).get(name, {})
    family = record.get("family")
    result = dict(family=family, status="unknown", drive_status="inconclusive",
                  cycles_completed=0, cycles_requested=cycles)
    if family not in ("indexing_gear", "hirth", "ratchet"):
        return dict(result, reason="No discrete contact protocol for this family")
    if type(cycles) is not int or cycles < 1:
        raise ValueError("Expected positive integer cycle count")
    joint = next(j for j in source["joints"] if j["name"] == name)
    if len(source["joints"]) != 1 or len(meshes) != 2 or joint["type"] != "revolute":
        return dict(result, reason="This protocol needs a single revolute pair of complete meshes")
    roles = record.get("parts", {})
    stationary, moving = (("base", "face") if family == "hirth" else ("stator", "wheel"))
    pa, ch = roles.get(stationary), roles.get(moving)
    if (plan["parts"].get(pa) != joint["parent"] or plan["parts"].get(ch) != joint["child"]):
        return dict(result, reason="Unbound stator or wheel in joint protocol")
    grid = stations(joint["limits"], record.get("parameters", {}).get("teeth"))
    result.update(target_deg=np.degrees(grid).tolist(), pitch_deg=math.degrees(grid[1]-grid[0]))
    if family == "hirth":
        axis = unit(joint["axis"])
        origin = np.array(joint["origin_mm"])
        result["axial"] = axial_profile(meshes[ch], meshes[pa], origin, axis, grid,
                                        float(np.ptp(meshes[ch].vertices @ axis)))
        if not result["axial"]["seat_profile"]:
            return dict(result, reason="No resolved seat-to-crest change in axial closure")
    else:
        from .lock_profile import pawl_profile
        result["follower_section"] = pawl_profile(
            meshes[ch], meshes[pa], np.asarray(joint["origin_mm"]), unit(joint["axis"]),
            record["parameters"]["teeth"],
        )
    if out is None:
        return dict(result, reason="Full dynamics needed for staged contact and holding probes")
    spec, samples = describe(meshes, plan, source)
    # 1 mNm is the same light exploratory disturbance used by the release
    # control. No extrapolation to user loads beyond this specific experiment.
    result.update(probe_torque_nm=max(.001, float(demand)), required_torque_nm=float(demand))
    spec.update(lock=result, seats=grid, dt_s=min(spec["dt_s"], .0002))
    path = Path(out) / "positive_lock" / hashlib.sha256(name.encode()).hexdigest()[:16]
    path.mkdir(exist_ok=True, parents=True)
    (path/"inputs.json").write_text(json.dumps(spec, allow_nan=False))
    np.savez(path/"mesh_samples.npz", **samples)
    sibling = Path(sys.executable).resolve().parents[2] / "mujoco/bin/python"
    python = os.getenv("ARTIAGENT_MUJOCO_PYTHON") or (str(sibling) if sibling.is_file() else sys.executable)
    try:
        proc = subprocess.run([python, "-I", str(Path(__file__).with_name("lock_trial.py")), str(path)],
                              timeout=max(1, int(os.getenv("ARTIAGENT_DRIVE_TIMEOUT_S", "900"))),
                              capture_output=True, text=True)
    except subprocess.TimeoutExpired:
        return dict(result, reason="Staged drive timed out")
    (path/"worker.log").write_text(proc.stdout + proc.stderr)
    if proc.returncode:
        return dict(result, reason="Staged probe unavailable: " + proc.stderr[-400:])
    measured = json.loads((path/"trials.json").read_text())
    measured.pop("trace", None)
    phases = measured.pop("phases", [])
    if phases:
        holds = [p for p in phases if p["phase"] == "hold"]
        lifts = [phases[i-1]["end_depth_mm"] - p["end_depth_mm"]
                 for i, p in enumerate(phases) if i and p["phase"] == "lift" and not p["reason"]]
        measured.update(
            release_stroke_mm=[min(lifts), max(lifts)] if lifts else None,
            turns=sum(p["phase"] == "turn" and not p["reason"] for p in phases),
            holds=len(holds),
            max_hold_error_deg=max((abs(q-p["target_deg"]) for p in holds
                                    for q in p["range_deg"]), default=None),
            hold_depth_mm=([min(p["depth_mm"][0] for p in holds),
                            max(p["depth_mm"][1] for p in holds)] if holds else None),
            last_phase=phases[-1],
        )
    measured["friction"] = spec["friction"]
    measured["evidence"] = str((path/"trials.json").relative_to(out))
    return {**result, **measured}

