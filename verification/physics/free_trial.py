"""Isolated MuJoCo experiment. Only the root is fixed, every other solid has 6 DOFs."""

import json
import math
import sys
import time
import xml.etree.ElementTree as ET
from itertools import combinations
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from mesh_contacts import ContactScene, Surface, pair
    from multi_drive import chart_trial, paths
    from cycles import coupling_summary, cross_joint_readings, schedules
else:
    from .mesh_contacts import ContactScene, Surface, pair
    from .multi_drive import chart_trial, paths
    from .cycles import coupling_summary, cross_joint_readings, schedules


# A 0.4 ms nominal step permits four halvings. Keep the same lower bound
# for fine meshes and narrow gaps, which already start on a finer grid.
MIN_SETTLING_STEP_S = 0.000025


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
        jacobian="sparse" if spec.get("drive_targets") or spec.get("local_trials") else "dense",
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


def displacement_guard(poses, previous, bodies, surfaces, limit_mm=0.55):
    """Certify the same material-point displacement limit for long thin bodies.

    The rotation bound based on the whole COM radius is conservative. If it
    exceeds the band, use the exact maximum of ||(R-R0)v + t-t0|| over the
    vertices. Convexity gives the same maximum over all triangle surfaces.
    Angles here compare successive samples, not the accumulated joint angle.
    """
    for name, (rot, center) in poses.items():
        r0, x0 = previous[name]
        dr, dx = rot - r0, center - x0
        estimate = float(np.linalg.norm(dx) +
                         np.linalg.norm(dr) * bodies[name]["radius_mm"] / math.sqrt(2))
        if estimate <= limit_mm:
            continue
        shift = surfaces[name].vertices @ dr.T + dx
        d2 = np.einsum("ij,ij->i", shift, shift)
        i = int(d2.argmax())
        if d2[i] > limit_mm ** 2:
            return dict(part=name, vertex=i, displacement_mm=math.sqrt(d2[i]),
                        sphere_bound_mm=estimate, limit_mm=limit_mm)
    return None


def _start_pose(m, d, centers, fixture, poses):
    """Map each original assembly datum to the initial free-body COM and orientation."""
    if not isinstance(poses, dict) or poses.keys() != centers.keys():
        raise ValueError("A local start needs one pose for every solid")
    for name, center in centers.items():
        row = np.asarray(poses[name], float)
        if (row.shape != (7,) or not np.isfinite(row).all()
                or abs(np.linalg.norm(row[3:]) - 1) > 1e-7):
            raise ValueError("Invalid local starting transform for " + name)
        rotation = Rotation.from_quat(row[[4, 5, 6, 3]])
        if name == fixture:
            if np.linalg.norm(row[:3]) > 1e-8 or rotation.magnitude() > 1e-8:
                raise ValueError("A local trial cannot move the fixture")
            continue
        address = m.jnt_qposadr[m.body_jntadr[m.body(name).id]]
        d.qpos[address:address+3] = (row[:3] + rotation.apply(center)) * .001
        d.qpos[address+3:address+7] = row[3:] / np.linalg.norm(row[3:])


def _anchor_passive(readings, coordinates):
    """Ordinary passive rotation is relative to frame zero. Restore the local branch."""
    for name, row in readings["passive_joints"].items():
        if row.get("unit") != "deg" or row["status"] != "sampled":
            continue
        offset = math.degrees(coordinates.get(name, 0.))
        row["observed"] = [x + offset for x in row["observed"]]
        row["settled_at"] += offset
        row["end_at"] += offset
        if row.get("target") is not None:
            lo, hi = row["target"]
            row["lower_extra"] = max(0., lo - row["observed"][0])
            row["upper_extra"] = max(0., row["observed"][1] - hi)


def trial(spec, joint, m, surfaces, goals, *, local=None):
    """Retry numerical settling violations from the original trial start."""
    start = time.monotonic()
    timeout = spec.get("trial_timeout_s") if local is None else local["timeout_s"]
    if timeout is not None and (not math.isfinite(timeout) or timeout <= 0):
        raise ValueError("Expected a finite positive trial timeout")
    deadline = None if timeout is None else start + timeout
    attempts = []
    original = m.opt.timestep
    gravity = m.opt.gravity.copy()
    try:
        matched = local is not None and "control_times_s" in local
        dt = spec["dt_s"]
        while True:
            m.opt.timestep = dt
            m.opt.gravity[:] = gravity
            row = _attempt(dict(spec, dt_s=dt), joint, m, surfaces, goals, deadline, local)
            attempts.append(dict(dt_s=dt, **{k: row[k] for k in (
                "phase", "drive_started", "outcome", "reason", "termination", "steps",
                "numerical_guard_mm", "peak_penetration_mm", "peak_contact", "contact_time_s",
            )}))
            # Only restart unresolved initialization, on the same shared clock.
            # A matched control must use the driven trial's exact grid.
            if (matched or row["drive_started"] or row["phase"] != "settling"
                    or not row["termination"]
                    or row["termination"]["kind"] not in ("displacement", "penetration")
                    or dt / 2 < MIN_SETTLING_STEP_S
                    or (deadline is not None and time.monotonic() >= deadline)):
                break
            dt /= 2
    finally:
        m.opt.timestep = original
        m.opt.gravity[:] = gravity
    row["integration"] = dict(attempts=attempts, wall_s=time.monotonic()-start,
                              timeout_s=timeout, nominal_dt_s=spec["dt_s"], dt_s=dt)
    return row


def _attempt(spec, joint, m, surfaces, goals, deadline, local=None):
    dt = spec["dt_s"]
    control_steps = set()
    if local is not None and "control_times_s" in local:
        times = local["control_times_s"]
        if not isinstance(times, list) or not times:
            raise ValueError("Expected at least one gravity control time")
        for t in times:
            if (type(t) not in (float, int) or not math.isfinite(t) or t < 0
                    or abs(round(t / dt) * dt - t) > 1e-10):
                raise ValueError("Control times must lie on the original integration grid")
            control_steps.add(round(t / dt))
        last_control_step = max(control_steps)
    d = mj.MjData(m)
    names = list(spec["bodies"])
    ids = {n: m.body(n).id for n in names}
    geoms = {n: m.geom(n).id for n in names}
    centers = {n: np.array(b["com_mm"]) for n, b in spec["bodies"].items()}
    start = 0.0
    if local is not None:
        start = local["start"]
        _start_pose(m, d, centers, spec["fixture"], local["poses"])
    pa, ch = joint["parent"], joint["child"]
    axis, org = np.array(joint["axis"]), np.array(joint["origin_mm"])
    linear = joint["type"] == "prismatic"
    endless = joint["type"] == "continuous"
    scale = 1 if linear else 180 / math.pi
    low, high = joint["limits"]
    if endless and goals:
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
    # The host may supply the user's actuation envelope in N / Nm and
    # mm/s / rad/s. Always apply effort to the driver body only.
    limits = spec.get("drive_limits", {}).get(joint["name"], {})
    speed = limits.get("speed", speed)
    cap = limits.get("max_effort", gain * (speed * 0.001 if linear else speed) * 1.5)
    if not all(math.isfinite(x) and x > 0 for x in (speed, cap)):
        raise ValueError("Invalid drive effort or speed")
    if "max_effort" in limits:
        gain = cap / (speed * 0.001 if linear else speed)
    cycles = spec.get("cycles", 1) if local is None else 1
    stride = len(goals) // cycles
    cycle_ends = []
    cycle_start_contacts = 0
    legs, trace = [], []
    # A released assembly with many clearances can absorb a sudden drop
    # as one impact. Ramp body forces only, never guide a pose, and observe
    # an equally long interval at full gravity before applying driver effort.
    ramp_s = 0.120 if spec.get("drive_targets") or local is not None else 0.
    gravity = np.asarray(spec["gravity_m_s2"])
    t0 = math.ceil((2 * ramp_s if ramp_s else 0.045) / dt) * dt
    first_goal = goals[0] if goals else start
    goal_idx, direction = 0, 1 if first_goal > start else -1
    leg_has_effort = False
    leg_start_contacts = 0
    leg_start_frame = None
    # Leave time for a turning knob slowed by friction. A time cap is not a stop.
    bound = t0 + 0.18 + (6.0 if endless else 2.1) * abs(first_goal - start) / speed
    q, lo, hi = start, start, start
    drift, tilt, penetration, peak_load = 0.0, 0.0, 0.0, 0.0
    error = None
    scene = ContactScene(surfaces)
    termination = None
    drive_started = False
    pairs = list(combinations(names, 2))
    touches = {a + "/" + b: 0 for a, b in pairs}
    active_steps = 0
    peak_pair = None
    settling_depth, settling_pair = 0., None
    longest_free_s = 0.0
    last_contact_t = 0.0
    step, last_pose = 0, None
    reached_end = False
    crossing = None
    hold = 0.0 if endless or local is not None else spec.get("drive_past_s", 0.0)
    # Guard numerical resolution separately from task success.
    # Rigid limit study: contact compliance and integration step shrink
    # together. The penetration guard is unchanged between resolutions.
    timeconst = 2.5 * dt
    depth_limit = (
        min(0.20, 0.5 * spec["min_initial_gap_mm"])
        if spec["min_initial_gap_mm"] > 1e-5
        else 0.10
    )
    if local is not None and local.get("min_initial_gap_mm") is not None:
        gap = local["min_initial_gap_mm"]
        if not math.isfinite(gap) or gap <= 0:
            raise ValueError("Local initial clearance must be positive")
        depth_limit = min(depth_limit, 0.5 * gap)
    while True:
        t = step * dt
        if ramp_s and t <= ramp_s + dt:
            scale_g = .5 - .5 * math.cos(math.pi * min(1., t / ramp_s))
            m.opt.gravity[:] = gravity * scale_g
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
        if step == 0 and local is not None and abs(q - start) > 1e-7:
            raise ValueError("Local driver pose differs from the requested coordinate")
        drift = max(drift, float(np.linalg.norm(dp)))
        tilt = max(tilt, math.degrees(theta))
        lo, hi = min(lo, q), max(hi, q)
        contact_now = []
        for a, b, rows in scene.contacts(poses):
            if -rows[0, 0] > penetration:
                penetration = -float(rows[0, 0])
                peak_pair = dict(parts=[a, b], t=t, point_mm=rows[0, 1:4].tolist())
            touches[a + "/" + b] += 1
            contact_now.append(a + "/" + b)
            for row in rows:
                add_contact(
                    m, d, geoms[a], geoms[b], row, spec["friction"], timeconst
                )
        if not drive_started and not control_steps:
            settling_depth, settling_pair = penetration, peak_pair
        # Measure actual resolved motion before crediting the first drive.
        if any(ch in key.split("/") for key in contact_now):
            last_contact_t = t
            active_steps += int(drive_started)
        longest_free_s = max(longest_free_s, t - last_contact_t)
        if penetration > depth_limit:
            error = "Penetration exceeds numerical resolution guard"
            termination = dict(kind="penetration", parts=peak_pair["parts"],
                               point_mm=peak_pair["point_mm"], penetration_mm=penetration,
                               limit_mm=depth_limit)
        elif last_pose is not None:
            violation = displacement_guard(poses, last_pose, spec["bodies"], surfaces)
            if violation:
                error = "Surface motion exceeds the sampled contact band"
                termination = dict(kind="displacement", **violation)
        if not error and deadline is not None and time.monotonic() >= deadline:
            error = "Trial time budget exhausted"
            termination = dict(kind="timeout")
        last_pose = {n: (r.copy(), x) for n, (r, x) in poses.items()}
        goal = goals[goal_idx] if goals else start
        if local is not None and not control_steps and not error and t >= t0:
            if leg_start_frame is None:
                leg_start_frame = len(trace)
                bound = t + 0.18 + (6.0 if endless else 2.1) * abs(goal - q) / speed
            # A crossing during settling or unpowered coasting is not a drive.
            if not leg_has_effort and direction * (q - goal) >= 0:
                error = "Local target reached before directed effort"
                termination = dict(kind="unpowered_crossing")
        if crossing is None and drive_started and not error and direction * (q - goal) >= 0:
            crossing = t
        reached = crossing is not None
        # Zero may be the middle of a bounded joint, not a physical stop.
        dwell = 0.0 if goal == 0 and low < 0 < high else hold
        finish = (reached and t - crossing >= dwell) or (not reached and t >= bound) or error
        capture = finish or crossing == t or t == t0
        if control_steps:
            reached_end = bool(error) or step == last_control_step
            capture = reached_end or step in control_steps or t == t0
        elif finish:
            legs.append(
                dict(
                    target=goal * scale,
                    at=q * scale,
                    reached=reached,
                    t=t,
                    first_crossing_s=crossing,
                    **(dict(cycle=goal_idx // stride + 1) if local is None else
                       dict(start_frame=leg_start_frame, end_frame=len(trace),
                            crossing_frame=len(trace) if reached else None,
                            driven_contact_steps=active_steps - leg_start_contacts,
                            directed_effort=leg_has_effort)),
                )
            )
            crossing = None
            goal_idx += 1
            if local is None and goal_idx % stride == 0 and not error and all(
                leg["reached"] for leg in legs[-stride:]
            ):
                cycle_ends.append(dict(
                    cycle=goal_idx // stride, t=t, at=q * scale,
                    frame=len(trace), connectors={},
                    driven_contact_steps=active_steps - cycle_start_contacts,
                ))
                cycle_start_contacts = active_steps
            if goal_idx == len(goals) or error or (not reached and (cycles > 1 or endless or local is not None)):
                reached_end = True
            else:
                goal = goals[goal_idx]
                previous = goals[goal_idx-1] if local is not None else q
                direction = 1 if goal > previous else -1
                leg_has_effort = False
                leg_start_contacts = active_steps
                leg_start_frame = len(trace)
                if local is not None and direction * (q - goal) >= 0:
                    error = "Previous leg already crossed the next target"
                    termination = dict(kind="unpowered_crossing")
                    reached_end = True
                bound = t + 0.18 + (6.0 if endless else 2.1) * abs(goal - q) / speed
        if step % max(1, round(0.008 / dt)) == 0 or capture:
            frame = {}
            for n, (r, x) in poses.items():
                frame[n] = [*((x - r @ centers[n]).tolist()), *d.xquat[ids[n]].tolist()]
            trace.append(dict(t=t, q=q * scale, poses=frame, contacts=contact_now))
        if reached_end:
            break
        d.xfrc_applied[:] = 0.0
        if not control_steps and t >= t0:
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
            leg_has_effort |= direction * effort > 0
            drive_started |= bool(effort)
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
            termination = dict(kind="solver_warning")
            break
    # Reaching the requested coordinates without any contact is not joint evidence.
    connected = {spec["fixture"]}
    for _ in names:
        for a, b in pairs:
            if touches[a + "/" + b] and (a in connected or b in connected):
                connected.update((a, b))
    if not control_steps and ch not in connected:
        error = error or "No observed contact chain from driven part to base"
    if not control_steps and active_steps == 0:
        error = error or "No driven contact observed after settling"
    if any(row["driven_contact_steps"] == 0 for row in cycle_ends):
        error = error or "A cycle had no driven contact"
    complete = (hi >= high and lo <= low and len(legs) == len(goals)
                and all(leg["reached"] for leg in legs))
    readings = cross_joint_readings(trace, spec["targets"], joint["name"], cycle_ends, t0)
    if local is not None:
        _anchor_passive(readings, local.get("coordinates", {}))
    return_test = legs[-1]["reached"] if legs and legs[-1]["target"] == 0 else None
    phase = "control" if control_steps else "drive" if drive_started else "settling"
    if termination:
        termination.update(t_s=t, phase=phase, reason=error)
    row = dict(
        joint=joint["name"],
        drive_start_s=t0, drive_started=drive_started, phase=phase,
        gravity_ramp_s=ramp_s, full_gravity_before_drive_s=t0-ramp_s,
        termination=termination, max_effort=cap,
        direction="positive" if first_goal > start else "negative",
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
        settling_peak_penetration_mm=None if control_steps else settling_depth,
        settling_peak_contact=settling_pair,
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
    if control_steps:
        row.update(local_id=local["id"], start=start * scale, goals=[],
                   control_times_s=local["control_times_s"], drive_start_s=None,
                   full_gravity_before_drive_s=None, max_effort=0., speed_request=0.,
                   direction=None, cycles_requested=0, outcome="inconclusive" if error else "control")
    elif local is not None:
        complete = len(legs) == len(goals) and all(leg["reached"] for leg in legs)
        if any(leg["reached"] and not leg["driven_contact_steps"] for leg in legs):
            error = error or "A sampled leg had no driven contact"
        row.update(local_id=local["id"], start=start * scale,
                   goals=[goal * scale for goal in goals],
                   cycles_requested=0, cycles_completed=0, returned=None,
                   outcome="inconclusive" if error else "sampled" if complete else "partial",
                   reason=error or (None if complete else "Local target not reached in the drive window"))
    return row


def _local_trials(spec, m, surfaces):
    """Run independent short probes and never promote them to a full traverse."""
    targets = {j["name"]: j for j in spec["targets"]}
    rows, seen = [], set()
    if not isinstance(spec["local_trials"], list) or not spec["local_trials"]:
        raise ValueError("Expected at least one local drive")
    for local in spec["local_trials"]:
        name = local["joint"]
        if name not in targets or name not in spec.get("drive_targets", targets) or "axes" in targets[name]:
            raise ValueError("Expected a declared scalar drive for the local trial")
        if not isinstance(local["id"], str) or not local["id"] or local["id"] in seen:
            raise ValueError("Local trial IDs must be unique nonempty strings")
        seen.add(local["id"])
        if type(local.get("timeout_s")) not in (int, float):
            raise ValueError("Local drive requires an explicit trial timeout")
        goals = local.get("goals", [])
        if not isinstance(goals, list) or (not goals and "control_times_s" not in local):
            raise ValueError("Expected local goals")
        path = [local["start"], *goals]
        joint = targets[name]
        lo, hi = joint["limits"]
        if (any(type(k) not in (float, int) or not math.isfinite(k) for k in path)
                or any(a == b for a, b in zip(path, path[1:]))
                or (joint["type"] != "continuous" and (min(path) < lo or max(path) > hi))):
            raise ValueError("Local goals need distinct consecutive coordinates in the declared range")
        rows.append(trial(spec, joint, m, surfaces, path[1:], local=local))
    return dict(status="sampled", engine="MuJoCo " + mj.__version__,
                fixture=spec["fixture"], dt_s=spec["dt_s"], free_dofs=m.nv,
                trials=rows, cycles_completed=0,
                scope="Independent local contact probes. Full travel and cycles remain unverified.")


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
    targets = spec.get("drive_targets")
    if targets is not None:
        known = {j["name"] for j in spec["targets"]}
        if (not isinstance(targets, list) or not targets or len(set(targets)) != len(targets)
                or not set(targets) <= known):
            raise ValueError("Expected a non-empty list of distinct known drive targets")
    if "local_trials" in spec:
        result = _local_trials(spec, m, surfaces)
        (path / "trials.json").write_text(json.dumps(result, allow_nan=False))
        return
    trials = [
        chart_trial(spec, j, m, surfaces, goals, pair, add_contact)
        if "axes" in j else trial(spec, j, m, surfaces, goals)
        for j in spec["targets"]
        if targets is None or j["name"] in targets
        for goals in (paths if "axes" in j else schedules)(j, cycles, bidirectional)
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
    if "snap_material" in spec:
        result["snap_material"] = spec["snap_material"]
    (path / "trials.json").write_text(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main(Path(sys.argv[1]))
