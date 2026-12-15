"""Rigid staged contact probes. Input poses are released, never a welded lock."""
import json
import math
from pathlib import Path
import sys

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from environment_trial import Release
    from free_trial import add_contact
    from mesh_contacts import pair
else:
    from .environment_trial import Release
    from .free_trial import add_contact
    from .mesh_contacts import pair


def released_pawl(run):
    """Test what the actual rigid endpoints resist, without a fictitious bias."""
    spec = run.spec
    lock = spec["lock"]
    joint = spec["targets"][0]
    axis = np.array(joint["axis"])
    center = np.array(joint["origin_mm"])
    pitch = math.radians(lock["pitch_deg"])
    torque = lock["probe_torque_nm"]
    trials = []
    traces = []
    for q in spec["seats"]:
        for sign in (-1, 1):
            if not spec["seats"][0] < q + sign * pitch / 2 < spec["seats"][-1]:
                continue
            # End stops cannot be allowed to masquerade as holding teeth.
            rot = Rotation.from_rotvec(axis * q)
            pose = [*(center - rot.apply(center)), *rot.as_quat()[[3, 0, 1, 2]]]
            t = run(spec["gravity_m_s2"], .08, initial={joint["child"]: pose},
                    effort=(joint, sign * torque))
            trace = t.pop("trace")
            angles = []
            for frame in trace:
                quat = frame["poses"][joint["child"]][3:]
                angle = 2 * math.atan2(np.dot(axis, quat[1:]), quat[0])
                angles.append(math.remainder(angle - q, 2 * math.pi))
            t.update(start_deg=math.degrees(q), applied_nm=sign*torque,
                     direction="advance" if sign > 0 else "reverse",
                     drift_deg=math.degrees(angles[-1]),
                     left_station=(max(abs(a) for a in angles) >= pitch / 2
                                   if t["outcome"] == "completed" else None))
            trials.append(t)
            traces.append(trace)
    return dict(status="unknown", drive_status="inconclusive", trace=traces,
                released_controls=trials, engagement="unmodeled_elastic_activation",
                reason="Torque trials at the released indices do not establish pawl activation, "
                       "loaded engagement or elastic recovery in the next seat.")


def route(seats, cycles):
    """Step one physical tooth per adjustment, never skip intermediate seats."""
    i = seats.index(0.)
    for _ in range(cycles):
        for stop in (len(seats)-1, 0, seats.index(0.)):
            while i != stop:
                i += 1 if stop > i else -1
                yield i


def hirth(run):
    spec, m = run.spec, run.m
    d = mj.MjData(m)
    joint, = spec["targets"]
    pa, ch = joint["parent"], joint["child"]
    i = run.ids[ch]
    a = np.array(joint["axis"])
    org = np.array(joint["origin_mm"])
    com = run.centers[ch]
    lock = spec["lock"]
    profile = lock["axial"]["seat_profile"]
    sign = profile["sign"]
    crest = max(profile["midpoints_mm"])
    relief = profile["relief_mm"]
    torque = lock["probe_torque_nm"]
    seats = spec["seats"]
    pitch = seats[1] - seats[0]
    mass = spec["bodies"][ch]["mass_kg"]
    inertia = a @ np.array(spec["bodies"][ch]["inertia"]) @ a
    inertia += mass * np.linalg.norm(np.cross(com-org, a))**2 * 1e-6
    dt = spec["dt_s"]
    guard = min(.2, .5 * spec["min_initial_gap_mm"])
    # Compression is applied as a force at the pivot, with gravity staying on.
    # It is a short hand-load probe, never an inferred user force or strength.
    press = .5
    reach = spec["bodies"][ch]["radius_mm"]
    weight = mass * np.dot(a, spec["gravity_m_s2"])
    state = dict(theta=0., depth=0., peak_penetration_mm=0., tilt_deg=0., lateral_mm=0.,
                 step=0, contact_steps=0, previous=None)
    rows, trace = [], []

    def phase(label, target, duration, counter=0.):
        q0 = state["theta"]
        depth_min, depth_max = math.inf, -math.inf
        q_min, q_max = math.inf, -math.inf
        n_contact = 0
        ticks = math.ceil(duration/dt)
        max_effort, max_push = 0., 0.
        failed = None
        for tick in range(ticks):
            mj.mj_step1(m, d)
            R = d.xmat[i].reshape(3, 3)
            x = d.xpos[i] * 1000.
            shift = x - R @ com
            delta = shift + R @ org - org
            z = float(delta @ a)
            depth = sign*z
            quat = d.xquat[i]
            theta = 2 * math.atan2(quat[1:] @ a, quat[0])
            q = state["theta"] + math.remainder(theta - state["theta"], 2*math.pi)
            state.update(theta=q, depth=depth)
            state["tilt_deg"] = max(state["tilt_deg"], math.degrees(
                math.acos(np.clip(a @ R @ a, -1, 1))))
            state["lateral_mm"] = max(state["lateral_mm"], float(np.linalg.norm(delta - a*z)))
            q_min, q_max = min(q, q_min), max(q, q_max)
            depth_min, depth_max = min(depth_min, depth), max(depth_max, depth)
            prev = state["previous"]
            if prev and np.linalg.norm(x-prev[0]) + np.linalg.norm(R-prev[1])*reach/math.sqrt(2) > .55:
                failed = "Step exceeds sampled contact band"
            state["previous"] = (x.copy(), R.copy())
            contacts = pair(run.surfaces[pa], np.eye(3), run.centers[pa],
                            run.surfaces[ch], R, x)
            if len(contacts):
                n_contact += 1
                state["contact_steps"] += 1
            for row in contacts:
                state["peak_penetration_mm"] = max(state["peak_penetration_mm"], float(-row[0]))
                add_contact(m, d, run.geoms[pa], run.geoms[ch], row, spec["friction"], 2.5*dt)
            if state["peak_penetration_mm"] > guard:
                failed = "Penetration exceeds numerical guard"
            if failed:
                break
            velocity = np.empty(6)
            mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_BODY, i, velocity, 0)
            axial_rate = float(a @ velocity[3:])
            yaw_rate = float(a @ velocity[:3])
            if label in ("press", "hold"):
                # No angular feedback or lateral stabilization during load.
                force = sign * press if label == "hold" else sign * min(
                    press, mass * (.07 - sign*axial_rate) / .002)
                moment = counter
                arm = R @ (org - com) * .001
            else:
                # Hand applies an axial lift at the center of mass and an axial
                # torque only. Free lateral error, tilt, and sliding at contacts.
                speed = np.clip(-z * .24, -.075, .075)
                force = np.clip(mass*(speed-axial_rate)/.002 - weight, -press, press)
                omega = np.clip((target-q)*105, -4., 4.)
                # Maintain a finite approach speed until the requested
                # endpoint is crossed. Then brake with the same torque cap.
                if label == "turn" and not q_min <= target <= q_max:
                    omega = math.copysign(max(.35, abs(omega)), target-q)
                moment = np.clip(inertia*(omega-yaw_rate)/.004, -.006, .006)
                arm = np.zeros(3)
            max_effort = max(max_effort, abs(float(moment)))
            max_push = max(max_push, abs(float(force)))
            d.xfrc_applied[:] = 0.
            d.xfrc_applied[i, :3] = a * force
            d.xfrc_applied[i, 3:] = a * moment + np.cross(arm, a * force)
            if tick % max(1, round(.004/dt)) == 0 or tick == ticks-1:
                trace.append(dict(t=float(d.time), phase=label, at_deg=math.degrees(q),
                                  depth_mm=depth, counter_nm=counter,
                                  axial_n=float(force), drive_nm=float(moment),
                                  pose=[*shift.tolist(), *quat.tolist()], contacts=len(contacts)))
            mj.mj_makeConstraint(m, d)
            mj.mj_projectConstraint(m, d)
            mj.mj_fwdVelocity(m, d)
            mj.mj_step2(m, d)
            state["step"] += 1
            if (np.any(d.warning.number) or not np.isfinite(d.qpos).all() or
                    abs(d.time-state["step"]*dt) > 1e-6):
                failed = "MuJoCo warning or reset"
                break

        q, depth = state["theta"], state["depth"]
        if not failed:
            if label in ("lift", "turn"):
                if depth >= crest or (label == "turn" and depth_max >= crest):
                    failed = "Tooth crest not cleared"
                elif label == "turn" and not q_min <= target <= q_max:
                    failed = "Angular endpoint not reached in the released state"
            elif label == "press":
                if depth <= crest or not n_contact or abs(q-target) >= pitch/2:
                    failed = "No distinct seating below the crest"
            elif label == "hold":
                if depth_min <= crest or not n_contact or max(target-q_min, q_max-target) >= pitch/2:
                    failed = "Lost engagement or crossed the half-pitch boundary under countertorque"
        rows.append(dict(phase=label, target_deg=math.degrees(target), start_deg=math.degrees(q0),
                         end_deg=math.degrees(q), end_depth_mm=depth,
                         range_deg=np.degrees([q_min, q_max]).tolist(),
                         depth_mm=[depth_min, depth_max], contact_steps=n_contact,
                         peak_effort_nm=max_effort, peak_axial_n=max_push,
                         counter_nm=counter, duration_s=(tick+1)*dt, reason=failed))
        return not failed

    def engage(goal):
        if not phase("press", goal, .060):
            return False
        return all(phase("hold", goal, .080, sense*torque) for sense in (-1, 1))

    completed = 0
    if relief > guard and engage(0.):
        current = 0.
        for _ in range(lock["cycles_requested"]):
            for ix in route(seats, 1):
                target = seats[ix]
                if not phase("lift", current, .085):
                    break
                if not phase("turn", target, .110 + pitch/3):
                    break
                if not engage(target):
                    break
                current = target
            else:
                completed += 1
                continue
            break
    ok = completed == lock["cycles_requested"]
    reason = ("All measured seats reached and retained under a finite axial hand load and "
              "both torque signs." if ok else rows[-1]["reason"] if rows else
              "Measured face relief is below the numerical contact guard")
    return dict(status="supported" if ok else "unknown", reason=reason,
                drive_status="traversed" if ok else "partial", trace=trace,
                cycles_completed=completed, cycles_requested=lock["cycles_requested"],
                bidirectional=True, axial_hand_load_n=press, hold_s=.080,
                peak_penetration_mm=state["peak_penetration_mm"], guard_mm=guard,
                peak_tilt_deg=state["tilt_deg"], peak_lateral_mm=state["lateral_mm"],
                phases=rows)


def main(path):
    spec = json.loads((path/"inputs.json").read_text())
    run = Release(spec, path)
    result = hirth(run) if spec["lock"]["family"] == "hirth" else released_pawl(run)
    result.update(engine="MuJoCo "+mj.__version__, dt_s=spec["dt_s"], free_dofs=run.m.nv,
                  scope="Discrete stations only. Uniform rigid PLA, sampled surface contacts, "
                        "uncalibrated friction. No claims for fatigue, strength or continuous holding.")
    (path/"trials.json").write_text(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main(Path(sys.argv[1]))

