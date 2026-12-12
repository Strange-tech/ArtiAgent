"""Isolated MuJoCo experiment. Only the root is fixed, every other solid has 6 DOFs."""

import json
import math
import sys
import xml.etree.ElementTree as ET
from itertools import combinations
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from mesh_contacts import Surface, pair
    from cycles import coupling_summary, cross_joint_readings, schedules
else:
    from .mesh_contacts import Surface, pair
    from .cycles import coupling_summary, cross_joint_readings, schedules


def vector(v):
    return " ".join(str(float(x)) for x in v)


def model(spec):
    root = ET.Element("mujoco")
    ET.SubElement(
        root,
        "option",
        timestep=str(spec["dt_s"]),
        gravity=vector(spec["gravity_m_s2"]),
        cone="elliptic",
        jacobian="dense",
        integrator="Euler",
        tolerance="1e-12",
    )
    world = ET.SubElement(root, "worldbody")
    for name, body in spec["bodies"].items():
        node = ET.SubElement(
            world, "body", name=name, pos=vector(np.asarray(body["com_mm"]) * 0.001)
        )
        if name != spec["fixture"]:
            ET.SubElement(node, "freejoint")
        inertia = np.array(body["inertia"])
        ET.SubElement(
            node,
            "inertial",
            pos="0 0 0",
            mass=str(body["mass_kg"]),
            fullinertia=vector(
                [*inertia.diagonal(), inertia[0, 1], inertia[0, 2], inertia[1, 2]]
            ),
        )
        # Noncolliding IDs for the external contact solver. Real contacts use STLs.
        ET.SubElement(
            node,
            "geom",
            name=name,
            type="sphere",
            size=".0001",
            contype="0",
            conaffinity="0",
            mass="0",
        )
    xml = ET.tostring(root, encoding="unicode")
    m = mj.MjModel.from_xml_string(xml)
    if m.nv != 6 * (len(spec["bodies"]) - 1) or m.neq or m.nu:
        raise ValueError("Unexpected kinematic coupling")
    return m, xml


def add_contact(m, d, ga, gb, row, friction, timeconst):
    c = mj.MjContact()
    c.geom[:] = (ga, gb)
    c.flex[:] = c.elem[:] = c.vert[:] = -1
    c.dim = 3
    c.dist = row[0] * 0.001
    c.pos[:] = row[1:4] * 0.001
    n = row[4:]
    c.frame[:3] = n
    tangent = (
        np.array([-n[1], n[0], 0.0])
        if abs(n[2]) < 0.9
        else np.array([0.0, -n[2], n[1]])
    )
    tangent /= math.sqrt(tangent @ tangent)
    c.frame[3:6] = tangent
    x, y, z = n
    a, b, h = tangent
    c.frame[6:] = [y * h - z * b, z * a - x * h, x * b - y * a]
    c.friction[:] = [friction, friction, 0.001, 0.0001, 0.0001]
    c.solref[:] = [timeconst, 1.0]
    c.solimp[:] = [0.95, 0.99, 0.001, 0.5, 2]
    if mj.mj_addContact(m, d, c):
        raise ValueError("No space for mesh contacts")


def trial(spec, joint, m, surfaces, goals):
    dt = spec["dt_s"]
    d = mj.MjData(m)
    names = list(spec["bodies"])
    ids = {n: m.body(n).id for n in names}
    geoms = {n: m.geom(n).id for n in names}
    centers = {n: np.array(b["com_mm"]) for n, b in spec["bodies"].items()}
    pa, ch = joint["parent"], joint["child"]
    axis, org = np.array(joint["axis"]), np.array(joint["origin_mm"])
    linear = joint["type"] == "prismatic"
    endless = joint["type"] == "continuous"
    scale = 1 if linear else 180 / math.pi
    low, high = joint["limits"]
    if endless:
        low, high = sorted((0.0, goals[-1]))
    # A bounded speed demand in ONE force/torque direction. No corrections to
    # lateral position, angular alignment, pivot location or any other body.
    body = spec["bodies"][ch]
    mass = body["mass_kg"]
    arm = np.linalg.norm(np.cross(centers[ch] - org, axis)) * 0.001
    inertia = axis @ np.array(body["inertia"]) @ axis + mass * arm**2
    speed = 110.0 if linear else 4.0
    # Account for the gravity load of downstream links (e.g. the lamp head).
    # This sizes the drive only: these bodies retain all 6 DOFs.
    downstream = {ch}
    for _ in spec["targets"]:
        downstream.update(
            j["child"] for j in spec["targets"] if j["parent"] in downstream
        )
    lever_mass = sum(
        spec["bodies"][n]["mass_kg"]
        * np.linalg.norm(np.cross(centers[n] - org, axis))
        * 0.001
        for n in downstream
    )
    gain = (
        mass / 0.01 if linear else max(inertia / 0.009, 2 * 9.81 * lever_mass / speed)
    )
    cap = gain * (speed * 0.001 if linear else speed) * 1.5
    cycles = spec.get("cycles", 1)
    stride = len(goals) // cycles
    cycle_ends = []
    cycle_start_contacts = 0
    legs, trace = [], []
    t0, goal_idx, direction = 0.045, 0, 1 if goals[0] > 0 else -1
    # Leave time for a turning knob slowed by friction. A time cap is not a stop.
    bound = t0 + 0.18 + (6.0 if endless else 2.1) * abs(goals[0]) / speed
    q, lo, hi, drift, tilt, penetration, peak_load = 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    error = None
    pairs = list(combinations(names, 2))
    touches = {a + "/" + b: 0 for a, b in pairs}
    active_steps = 0
    peak_pair = None
    longest_free_s = 0.0
    last_contact_t = 0.0
    step, last_pose = 0, None
    reached_end = False
    crossing = None
    hold = 0.0 if endless else spec.get("drive_past_s", 0.0)
    # Guard numerical resolution separately from task success.
    # Rigid limit study: contact compliance and integration step shrink
    # together. The penetration guard is unchanged between resolutions.
    timeconst = 2.5 * dt
    depth_limit = (
        min(0.20, 0.5 * spec["min_initial_gap_mm"])
        if spec["min_initial_gap_mm"] > 1e-5
        else 0.10
    )
    while True:
        t = step * dt
        mj.mj_step1(m, d)
        poses = {
            n: (d.xmat[i].reshape(3, 3), d.xpos[i] * 1000.0) for n, i in ids.items()
        }
        Rp, xp = poses[pa]
        Rc, xc = poses[ch]
        z = Rp @ axis
        dp = xc + Rc @ (org - centers[ch]) - xp - Rp @ (org - centers[pa])
        R = Rp.T @ Rc
        if linear:
            q = float(z @ dp)
            dp -= q * z
            theta = math.acos(np.clip((np.trace(R) - 1) / 2, -1.0, 1.0))
        else:
            quat = Rotation.from_matrix(R).as_quat()
            psi = 2 * math.atan2(quat[:3] @ axis, quat[3])
            q += math.remainder(psi - q, 2 * math.pi)
            theta = math.acos(np.clip(axis @ R @ axis, -1.0, 1.0))
        drift = max(drift, float(np.linalg.norm(dp)))
        tilt = max(tilt, math.degrees(theta))
        lo, hi = min(lo, q), max(hi, q)
        contact_now = []
        for a, b in pairs:
            rows = pair(surfaces[a], *poses[a], surfaces[b], *poses[b])
            if len(rows):
                if -rows[0, 0] > penetration:
                    penetration = -float(rows[0, 0])
                    peak_pair = dict(parts=[a, b], t=t, point_mm=rows[0, 1:4].tolist())
                touches[a + "/" + b] += 1
                contact_now.append(a + "/" + b)
                for row in rows:
                    add_contact(
                        m, d, geoms[a], geoms[b], row, spec["friction"], timeconst
                    )
        if any(ch in key.split("/") for key in contact_now):
            last_contact_t = t
            active_steps += int(t >= t0)
        longest_free_s = max(longest_free_s, t - last_contact_t)
        if penetration > depth_limit:
            error = "Penetration exceeds numerical resolution guard"
        if last_pose is not None:
            # A sample cannot reliably resolve crossing the complete contact band.
            for n, (rot, x) in poses.items():
                r0, x0 = last_pose[n]
                if (
                    np.linalg.norm(x - x0)
                    + np.linalg.norm(rot - r0)
                    * spec["bodies"][n]["radius_mm"]
                    / math.sqrt(2)
                    > 0.55
                ):
                    error = "Surface motion exceeds the sampled contact band"
        last_pose = {n: (r.copy(), x) for n, (r, x) in poses.items()}
        goal = goals[goal_idx]
        if crossing is None and t >= t0 and direction * (q - goal) >= 0:
            crossing = t
        reached = crossing is not None
        # Zero may be the middle of a bounded joint, not a physical stop.
        dwell = 0.0 if goal == 0 and low < 0 < high else hold
        finish = (reached and t - crossing >= dwell) or (not reached and t >= bound) or error
        capture = finish or crossing == t
        if finish:
            legs.append(
                dict(
                    target=goal * scale,
                    at=q * scale,
                    reached=reached,
                    t=t,
                    first_crossing_s=crossing,
                    cycle=goal_idx // stride + 1,
                )
            )
            crossing = None
            goal_idx += 1
            if goal_idx % stride == 0 and not error and all(
                leg["reached"] for leg in legs[-stride:]
            ):
                cycle_ends.append(dict(
                    cycle=goal_idx // stride, t=t, at=q * scale,
                    frame=len(trace), connectors={},
                    driven_contact_steps=active_steps - cycle_start_contacts,
                ))
                cycle_start_contacts = active_steps
            if goal_idx == len(goals) or error or (not reached and (cycles > 1 or endless)):
                reached_end = True
            else:
                goal = goals[goal_idx]
                direction = 1 if goal > q else -1
                bound = t + 0.18 + (6.0 if endless else 2.1) * abs(goal - q) / speed
        if step % max(1, round(0.008 / dt)) == 0 or capture:
            frame = {}
            for n, (r, x) in poses.items():
                frame[n] = [*((x - r @ centers[n]).tolist()), *d.xquat[ids[n]].tolist()]
            trace.append(dict(t=t, q=q * scale, poses=frame, contacts=contact_now))
        if reached_end:
            break
        d.xfrc_applied[:] = 0.0
        if t >= t0:
            # MuJoCo spatial velocity at each COM in world coordinates.
            velocity = np.empty(6)
            parent_v = np.empty(6)
            mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_BODY, ids[ch], velocity, 0)
            mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_BODY, ids[pa], parent_v, 0)
            i = 3 if linear else 0
            rate = z @ (velocity - parent_v)[i : i + 3]
            effort = float(
                np.clip(
                    gain * (direction * speed * (0.001 if linear else 1.0) - rate),
                    -cap,
                    cap,
                )
            )
            peak_load = max(peak_load, abs(effort))
            d.xfrc_applied[ids[ch], 3 - i : 6 - i] = effort * z
        mj.mj_makeConstraint(m, d)
        mj.mj_projectConstraint(m, d)
        mj.mj_fwdVelocity(m, d)
        mj.mj_step2(m, d)
        step += 1
        if (
            np.any(d.warning.number)
            or not np.isfinite(d.qpos).all()
            or abs(d.time - step * dt) > 1e-6
        ):
            error = "Solver warning or reset"
            break
    # Reaching the requested coordinates without any contact is not joint evidence.
    connected = {spec["fixture"]}
    for _ in names:
        for a, b in pairs:
            if touches[a + "/" + b] and (a in connected or b in connected):
                connected.update((a, b))
    if ch not in connected:
        error = error or "No observed contact chain from driven part to base"
    if active_steps == 0:
        error = error or "No driven contact observed after settling"
    if any(row["driven_contact_steps"] == 0 for row in cycle_ends):
        error = error or "A cycle had no driven contact"
    complete = (hi >= high and lo <= low and len(legs) == len(goals)
                and all(leg["reached"] for leg in legs))
    readings = cross_joint_readings(trace, spec["targets"], joint["name"], cycle_ends, t0)
    return_test = legs[-1]["reached"] if legs and legs[-1]["target"] == 0 else None
    return dict(
        joint=joint["name"],
        direction="positive" if goals[0] > 0 else "negative",
        cycles_requested=cycles,
        cycles_completed=len(cycle_ends),
        cycle_ends=cycle_ends,
        **readings,
        unit="mm" if linear else "deg",
        target=[low * scale, high * scale],
        observed=[lo * scale, hi * scale],
        peak_drift_mm=drift,
        peak_tilt_deg=tilt,
        peak_penetration_mm=penetration,
        peak_contact=peak_pair,
        driven_contact_steps=active_steps,
        longest_free_s=longest_free_s,
        numerical_guard_mm=depth_limit,
        contact_time_s=timeconst,
        contact_steps=touches,
        steps=step,
        load_unit="N" if linear else "Nm",
        peak_load=peak_load,
        speed_request=speed * scale,
        returned=return_test,
        legs=legs,
        trace=trace,
        outcome="inconclusive" if error else "traversed" if complete else "partial",
        reason=error,
    )


def main(path):
    spec = json.loads((path / "inputs.json").read_text())
    m, xml = model(spec)
    (path / "bodies.xml").write_text(xml)
    with np.load(path / "mesh_samples.npz", allow_pickle=False) as f:
        surfaces = {
            n: Surface(f[f"v{i}"], f[f"f{i}"], f[f"p{i}"])
            for i, n in enumerate(spec["bodies"])
        }
    cycles = spec.get("cycles", 1)
    bidirectional = spec.get("bidirectional", False)
    trials = [
        trial(spec, j, m, surfaces, goals)
        for j in spec["targets"]
        for goals in schedules(j, cycles, bidirectional)
    ]
    summary = {}
    for row in trials:
        # A second direction must never overwrite an unresolved first run.
        outcomes = (summary.get(row["joint"]), row["outcome"])
        summary[row["joint"]] = next(
            s for s in ("inconclusive", "partial", "traversed") if s in outcomes
        )
    result = dict(
        status="simulated",
        engine="MuJoCo " + mj.__version__,
        fixture=spec["fixture"],
        dt_s=spec["dt_s"],
        drive_past_s=spec.get("drive_past_s", 0.0),
        free_dofs=m.nv,
        cross_joint=coupling_summary(trials),
        trials=trials,
        cycles=cycles,
        bidirectional=bidirectional,
        summary=summary,
        scope="Force-driven projected travel with sampled mesh contacts. No prescribed joints, lateral correction or preload. Rigid uniform PLA reference, uncalibrated friction. No proof of range limits, retention or print performance.",
    )
    (path / "trials.json").write_text(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main(Path(sys.argv[1]))
