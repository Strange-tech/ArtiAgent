"""Free-body tests of ordered charts. Control only the declared tangent span.

The pose is measured from the integrated STL bodies, never written to MuJoCo.
A bounded hand-like wrench tracks the desired coordinates. No forces align
the pivot or remove parasitic motion. Contact is the sole inter-body coupling.
"""

from itertools import combinations
import math

import numpy as np

if not __package__:
    from cycles import cross_joint_readings
else:
    from .cycles import cross_joint_readings


def paths(joint, cycles, bidirectional):
    """Each independent end, return and coupled corners. Fresh reverse order."""
    if type(cycles) is not int or cycles < 1 or type(bidirectional) is not bool:
        raise ValueError("Expected a positive cycle count and a boolean direction flag")
    limits = np.array(joint["limits"])
    n = len(limits)
    zero = np.zeros(n)
    for reverse in ([False, True] if bidirectional else [False]):
        ends = limits[:, ::-1] if reverse else limits
        order = range(n - 1, -1, -1) if reverse else range(n)
        steps = []
        for i in order:
            for value in ends[i]:
                if value:
                    point = zero.copy()
                    point[i] = value
                    steps.append(point)
            steps.append(zero)
        # Include same-sign and mixed corners when available. A one-sided
        # coordinate must leave zero even during a diagonal exercise.
        for j in (0, 1):
            corner = ends[:, j].copy()
            if reverse:
                corner[1::2] = ends[1::2, 1-j]
            corner[corner == 0] = ends[corner == 0].sum(axis=1)
            if not np.array_equal(steps[-1], corner):
                steps.append(corner)
        steps.append(zero)
        yield ("positive" if reverse else "negative"), np.array(steps * cycles)


class Projection:
    """Inverse of dof.transform near the intrinsic chart's regular branch."""

    def __init__(self, joint):
        self.axes = np.array(joint["axes"], float)
        self.rot = np.array(joint["coordinate_units"]) == "rad"
        self.scale = np.where(self.rot, 180 / math.pi, 1.)
        self.kind = joint["type"]
        self.n = len(self.axes)
        self.serial = self.kind in ("spherical", "universal")
        self.basis = (np.vstack([self.axes, np.cross(*self.axes)])
                      if self.kind == "universal" else self.axes)
        self.q = np.zeros(self.n)
        self.tangent = self.axes.copy()

    def observe(self, R, dp):
        """Return complementary translation and angle in mm, rad."""
        if self.serial:
            u = self.basis @ R @ self.basis.T
            c = math.hypot(u[0, 0], u[0, 1])
            if c < 1e-7:
                raise ValueError("Singular intrinsic orientation measurement")
            x = math.atan2(-u[1, 2], u[2, 2])
            y = math.atan2(u[0, 2], c)
            z = math.atan2(-u[0, 1], u[0, 0])
            self.q[0] += math.remainder(x-self.q[0], math.tau)
            self.q[1] = y
            self.tangent[1] = math.cos(x)*self.basis[1] + math.sin(x)*self.basis[2]
            if self.n == 3:
                self.q[2] += math.remainder(z-self.q[2], math.tau)
                self.tangent[2] = R @ self.axes[2]
            return float(np.linalg.norm(dp)), abs(z) if self.n == 2 else 0.
        axis = self.axes[-1]
        # Twist/remnant swing about the axial or planar normal.
        sine = (axis[0]*(R[2,1]-R[1,2]) + axis[1]*(R[0,2]-R[2,0])
                + axis[2]*(R[1,0]-R[0,1]))
        cosine = R.trace() - axis @ R @ axis
        if math.hypot(sine, cosine) < 1e-9:
            raise ValueError("Undefined twist after a half-turn of swing")
        self.q[-1] += math.remainder(math.atan2(sine, cosine)-self.q[-1], math.tau)
        self.q[:-1] = self.axes[:-1] @ dp
        drift = dp - self.q[:-1] @ self.axes[:-1]
        return float(np.linalg.norm(drift)), math.acos(min(1., max(-1., axis @ R @ axis)))


class Wrench:
    """Velocity request in the allowed chart only, capped in SI units."""

    def __init__(self, chart, spec, joint):
        self.chart = chart
        self.pa = joint['parent']
        self.ch = joint['child']
        body = spec["bodies"][self.ch]
        self.mass = body["mass_kg"]
        self.gravity = np.asarray(spec["gravity_m_s2"]) * self.mass
        self.lever = (np.array(body["com_mm"]) - joint["origin_mm"]) * .001
        self.inertia = np.asarray(body["inertia"])
        # The drive traverses larger angles faster, bounded by contact resolution.
        maximum = np.max(np.abs(joint["limits"]), axis=1)
        speed = np.minimum(9., np.maximum(4., maximum * 4.))
        self.speed = np.where(chart.rot, speed, 90.)
        self.peak = np.zeros(chart.n)
        self.peak_cap = np.zeros(chart.n)
        self.integral = np.zeros(chart.n)
        self.dt = spec["dt_s"]
        self.previous = None
        self.vc, self.vp = np.empty(6), np.empty(6)

    def apply(self, mj, m, d, ids, Rp, Rc, goal, direction):
        chart = self.chart
        axes = chart.tangent @ Rp.T
        mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_BODY, ids[self.ch], self.vc, 0)
        mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_BODY, ids[self.pa], self.vp, 0)
        v = self.vc - self.vp
        arm = Rc @ self.lever
        local = axes @ Rc
        radial2 = np.maximum(self.lever @ self.lever - (axes @ arm)**2, 0.)
        effective = np.sum((local @ self.inertia)*local, axis=1) + self.mass * radial2
        weight = self.mass * 9.81
        # Follow through the requested boundary so a solver step must actually
        # cross it. All chart coordinates are targeted, including zeros.
        demand = np.clip(55.*(goal - chart.q) / self.speed + .18*direction, -1., 1.)
        speed = self.speed * np.where(chart.rot, 1., .001)
        torque = np.cross(arm, self.gravity)
        # Intrinsic spherical axes are not mutually orthogonal away from
        # rest. Resolve the gravity wrench in the dual basis so it is not
        # counted twice along the first and last axes.
        angular = axes @ torque
        if chart.kind == "spherical":
            c = axes[0] @ axes[2]
            angular[[0,2]] = (angular[[0,2]] - c*angular[[2,0]]) / (1.-c*c)
            requested = axes @ ((demand*speed) @ axes)
        else:
            requested = demand*speed
        disturbance = np.where(chart.rot, angular, axes @ self.gravity)
        cap_load = np.where(chart.rot, weight*np.sqrt(radial2), weight)
        gains = np.maximum(np.where(chart.rot, effective, self.mass) / .007,
                           2.*cap_load / speed)
        rate = np.where(chart.rot, axes @ v[:3], axes @ v[3:])
        cap = 1.5*gains*speed
        self.peak_cap = np.maximum(self.peak_cap, cap)
        if self.previous is not goal:
            self.integral[:] = 0.
            self.previous = goal
        # Bounded, per-leg velocity PI. Integrate only the moving command,
        # with anti-windup saturation. Never bias the complementary space.
        error = gains*(requested-rate)
        self.integral = np.clip(self.integral + (direction != 0)*error*(45.*self.dt),
                                -.5*cap, .5*cap)
        effort = np.clip(error + self.integral - disturbance, -cap, cap)
        self.peak = np.maximum(self.peak, abs(effort))
        out = d.xfrc_applied[ids[self.ch]]
        out[3:] = (effort*chart.rot) @ axes
        out[:3] = (effort*~chart.rot) @ axes


def chart_trial(spec, joint, model, surfaces, path, pair, add_contact):
    """Require crossings of all independent targets and co-attained corners."""
    import mujoco as mj
    m = model
    direction_name, goals = path
    chart = Projection(joint)
    drive = Wrench(chart, spec, joint)
    d = mj.MjData(m)
    names = list(spec["bodies"])
    ids = {n: m.body(n).id for n in names}
    geoms = {n: m.geom(n).id for n in names}
    centers = {n: np.array(b["com_mm"]) for n, b in spec["bodies"].items()}
    pa, ch = joint['parent'], joint['child']
    org = np.asarray(joint["origin_mm"])
    pairs = list(combinations(names, 2))
    dt, t0 = spec["dt_s"], .045
    depth_limit = min(.20, .5*spec["min_initial_gap_mm"])
    timeconst = 2.5 * dt
    peak, hit, last = 0., None, None
    drift = tilt = longest = last_contact = 0.
    contacts = {a+"/"+b:0 for a,b in pairs}
    cycles = spec['cycles']
    stride = len(goals)//cycles
    leg = step = active_steps = cycle_steps = 0
    legs, trace, ends = [], [], []
    q, scale = chart.q, chart.scale
    lo, hi = q.copy(), q.copy()
    error = partial = None
    target = goals[0]
    direction = np.sign(target)
    duration = lambda a, b: .2 + 2.2*float(np.max(abs(a - b)/drive.speed))
    deadline = t0 + duration(target, q)
    crossed = None
    edges = set()
    while True:
        t = step*dt
        mj.mj_step1(m, d)
        poses = {n:(d.xmat[i].reshape(3,3), d.xpos[i]*1000.) for n,i in ids.items()}
        Rp, xp = poses[pa]
        Rc, xc = poses[ch]
        dp = Rp.T @ (xc + Rc @ (org-centers[ch]) - xp) - (org-centers[pa])
        try:
            dist, angle = chart.observe(Rp.T @ Rc, dp)
            drift, tilt = max(drift, dist), max(tilt, angle)
        except ValueError as exc:
            error = str(exc)
        lo, hi = np.minimum(lo, q), np.maximum(hi, q)
        now = []
        for a,b in pairs:
            rows = pair(surfaces[a], *poses[a], surfaces[b], *poses[b])
            if not len(rows):
                continue
            key = a+"/"+b
            now.append(key)
            contacts[key] += 1
            if t >= t0:
                edges.add((a,b))
            for row in rows:
                if -row[0] > peak:
                    peak = float(-row[0])
                    hit = dict(parts=[a,b], t=t, point_mm=row[1:4].tolist())
                add_contact(m, d, geoms[a], geoms[b], row, spec["friction"], timeconst)
        if any(ch in key.split("/") for key in now):
            active_steps += int(t >= t0)
            last_contact = t
        longest = max(longest, t-last_contact)
        if peak > depth_limit:
            error = "Penetration exceeds numerical resolution guard"
        if last:
            for n, (r,x) in poses.items():
                r0, x0 = last[n]
                bound = (np.linalg.norm(x-x0) + np.linalg.norm(r-r0)
                         *spec['bodies'][n]['radius_mm']/math.sqrt(2))
                if bound > .55:
                    error = "Surface motion exceeds the sampled contact band"
        last = {n:(r.copy(),x) for n,(r,x) in poses.items()}
        reached = bool(t >= t0 and np.all(direction*(q-target) >= 0))
        if reached and crossed is None:
            crossed = t
        dwell = spec.get("drive_past_s", 0.) if np.any(target) else 0.
        finish = error or t >= deadline or (crossed is not None and t-crossed >= dwell)
        if finish or crossed == t or step % max(1,round(.008/dt)) == 0:
            frame = {n:[*(x-r@centers[n]).tolist(), *d.xquat[ids[n]].tolist()]
                     for n,(r,x) in poses.items()}
            trace.append(dict(t=t, q=(q*scale).tolist(), poses=frame, contacts=now))
        if finish:
            goal_met = crossed is not None and t-crossed >= dwell
            legs.append(dict(target=(target*scale).tolist(), at=(q*scale).tolist(),
                             cycle=leg//stride+1, first_crossing_s=crossed,
                             reached=goal_met, t=t, frame=len(trace)-1))
            if error:
                break
            if not goal_met:
                partial = "Requested chart waypoint not reached within the force-drive window"
                break
            leg += 1
            if leg % stride == 0:
                connected = {spec['fixture']}
                for _ in names:
                    for a,b in edges:
                        if a in connected or b in connected:
                            connected.update((a,b))
                if not {ch,*joint.get("stages",{})} <= connected or active_steps == cycle_steps:
                    error = "Missing cycle contact chain to fixture"
                    break
                ends.append(dict(cycle=leg//stride,t=t,at=(q*scale).tolist(),
                                 frame=len(trace)-1, connectors={},
                                 driven_contact_steps=active_steps-cycle_steps))
                cycle_steps = active_steps
                edges.clear()
            if leg == len(goals):
                break
            direction = np.sign(goals[leg]-target)
            target = goals[leg]
            deadline = t + duration(target, q)
            crossed = None
        d.xfrc_applied[:] = 0.
        if t >= t0:
            drive.apply(mj,m,d,ids,Rp,Rc,target,direction)
        mj.mj_makeConstraint(m,d)
        mj.mj_projectConstraint(m,d)
        mj.mj_fwdVelocity(m,d)
        mj.mj_step2(m,d)
        step += 1
        if (np.any(d.warning.number) or not np.isfinite(d.qpos).all()
                or abs(d.time-step*dt) > 1e-6):
            error = "Solver warning or reset"
            break
    result = cross_joint_readings(trace,spec['targets'],joint["name"],ends,t0)
    if active_steps == 0 and not error:
        error = "No contact with driven part during test"
    success = len(ends) == cycles and not error and not partial
    return dict(joint=joint['name'], type=joint["type"], direction=direction_name,
                cycles_requested=cycles, cycles_completed=len(ends), cycle_ends=ends,
                unit="mixed", units=["deg" if b else "mm" for b in chart.rot],
                target=(np.array(joint["limits"])*scale[:,None]).tolist(),
                observed=np.column_stack((lo*scale,hi*scale)).tolist(),
                peak_drift_mm=drift, peak_tilt_deg=math.degrees(tilt),
                peak_penetration_mm=peak, numerical_guard_mm=depth_limit, peak_contact=hit,
                contact_time_s=timeconst, driven_contact_steps=active_steps,
                contact_steps=contacts, longest_free_s=longest, steps=step,
                peak_load=drive.peak.tolist(), peak_effort_limit=drive.peak_cap.tolist(),
                effort_policy="Clipped PI, 7 ms rate gain and integral 45/s limited to half cap. "
                              "Per-axis cap = 1.5 speed * max(effective inertia/0.007, "
                              "twice weight moment/speed). Linear terms use mass and weight. "
                              "Projected gravity compensation inside cap. Other requested chart "
                              "coordinates at zero, no complementary constraint or body drive.",
                load_unit=["Nm" if b else "N" for b in chart.rot],
                speed_request=(drive.speed*scale).tolist(),
                returned=bool(legs and legs[-1]["reached"] and not any(legs[-1]["target"])),
                legs=legs, trace=trace, **result,
                outcome="inconclusive" if error else "traversed" if success else "partial",
                reason=error or partial,
                scope="Bounded force and torque along declared directions only. Endpoint "
                      "crossings, coupled corners, reversal and sampled contact per cycle. "
                      "No passive guidance or retention proof. All bodies except base free.")
