"""MuJoCo release tests on actual parts, with no virtual joint or pose servo."""
import json
import math
import sys
from itertools import combinations
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from mesh_contacts import Surface, pair
    from free_trial import add_contact, model
    from cycles import connector_readings
    from holding import holding_trials
else:
    from .mesh_contacts import Surface, pair
    from .free_trial import add_contact, model
    from .cycles import connector_readings
    from .holding import holding_trials


GRAVITY = {"inverted": (0, 0, 1), "upright": (0, 0, -1),
           "+X": (1, 0, 0), "-X": (-1, 0, 0),
           "+Y": (0, 1, 0), "-Y": (0, -1, 0)}


class Release:
    def __init__(self, spec, path):
        self.spec = spec
        self.m, xml = model(spec)
        (path / "bodies.xml").write_text(xml)
        self.centers = {n: np.asarray(b["com_mm"]) for n, b in spec["bodies"].items()}
        self.ids = {n: self.m.body(n).id for n in self.centers}
        self.geoms = {n: self.m.geom(n).id for n in self.centers}
        self.pairs = list(combinations(self.centers, 2))
        self.surfaces, self.vertices = {}, {}
        with np.load(path / "mesh_samples.npz", allow_pickle=False) as f:
            for i, name in enumerate(self.centers):
                v = f[f"v{i}"]
                self.vertices[name] = v + self.centers[name]
                self.surfaces[name] = Surface(v, f[f"f{i}"], f[f"p{i}"])

    def __call__(self, gravity, duration_s, *, initial=None, effort=None, elastic_start=None):
        m, spec = self.m, self.spec
        m.opt.gravity[:] = gravity
        dt = spec["dt_s"]
        d = mj.MjData(m)
        for joint, displacement in (elastic_start or {}).items():
            d.qpos[m.jnt_qposadr[m.joint(joint).id]] = displacement
        for name, pose in (initial or {}).items():
            if name == spec["fixture"]:
                continue
            addr = m.jnt_qposadr[m.body_jntadr[self.ids[name]]]
            rot = Rotation.from_quat([*pose[4:], pose[3]])
            d.qpos[addr:addr+3] = (rot.apply(self.centers[name]) + pose[:3]) * .001
            d.qpos[addr+3:addr+7] = pose[3:]
        depth_limit = min(.20, .5 * spec["min_initial_gap_mm"])
        steps = round(duration_s / dt)
        trace, prev = [], {}
        peak, hit, reason = 0., None, None
        for step in range(steps + 1):
            t = step * dt
            mj.mj_step1(m, d)
            poses = {n: (d.xmat[i].reshape(3, 3).copy(), d.xpos[i] * 1000.)
                     for n, i in self.ids.items()}
            if prev:
                for n, (r, x) in poses.items():
                    r0, x0 = prev[n]
                    reach = spec["bodies"][n]["radius_mm"]
                    if np.linalg.norm(x - x0) + np.linalg.norm(r - r0) * reach / math.sqrt(2) > .55:
                        reason = "Surface motion exceeds the sampled contact band"
            prev = poses
            contacts = []
            for a, b in self.pairs:
                rows = pair(self.surfaces[a], *poses[a], self.surfaces[b], *poses[b])
                if len(rows):
                    contacts.append(a + "/" + b)
                for row in rows:
                    if -row[0] > peak:
                        peak = float(-row[0])
                        hit = dict(parts=[a, b], t=t, point_mm=row[1:4].tolist())
                    add_contact(m, d, self.geoms[a], self.geoms[b], row,
                                spec["friction"], 2.5 * dt)
            if peak > depth_limit:
                reason = "Penetration exceeds numerical resolution guard"
            if step % max(1, round(.002 / dt)) == 0 or step == steps or reason:
                frame = {n: [*(x - r @ self.centers[n]).tolist(),
                             *d.xquat[self.ids[n]].tolist()] for n, (r, x) in poses.items()}
                trace.append(dict(t=t, poses=frame, contacts=contacts))
                if elastic_start:
                    trace[-1]["extension_mm"] = {
                        k: -1000.*float(d.qpos[m.jnt_qposadr[m.joint(k).id]])
                        for k in elastic_start
                    }
            if reason or step == steps:
                break
            d.xfrc_applied[:] = 0
            if effort:
                joint, scalar = effort
                axis = poses[joint["parent"]][0] @ np.asarray(joint["axis"])
                j = 0 if joint["type"] == "prismatic" else 3
                d.xfrc_applied[self.ids[joint["child"]], j:j+3] = scalar * axis
            mj.mj_makeConstraint(m, d)
            mj.mj_projectConstraint(m, d)
            mj.mj_fwdVelocity(m, d)
            mj.mj_step2(m, d)
            if (np.any(d.warning.number) or not np.isfinite(d.qpos).all()
                    or abs(d.time - (step + 1) * dt) > 1e-6):
                reason = "Solver warning or reset"
                break
        return dict(outcome="inconclusive" if reason else "completed", reason=reason,
                    gravity_m_s2=list(gravity), peak_penetration_mm=peak, peak_contact=hit,
                    numerical_guard_mm=depth_limit, elapsed_s=trace[-1]["t"], trace=trace)


def projected_bounds(trace, vertices, direction):
    """Exact vertex support planes on the axis of gravity at stored poses."""
    out = {}
    for name, v in vertices.items():
        p = np.array([f["poses"][name] for f in trace])
        rot = Rotation.from_quat(p[:, [4, 5, 6, 3]])
        along = rot.inv().apply(direction)
        shift = p[:, :3] @ direction
        out[name] = np.array([[a.min(), a.max()] for a in
                              (v @ axis for axis in along)]) + shift[:, None]
    return out


def clearance(bounds, name, others):
    """Positive only once the whole body lies beyond every specified body."""
    return bounds[name][:, 0] - np.maximum.reduce([bounds[n][:, 1] for n in others])


def gravity_row(run, name, direction):
    spec = run.spec
    g = [9.81 * x for x in direction]
    row = run(g, spec["gravity_duration_s"])
    trace = row["trace"]
    monitors = {k: v for j in spec["targets"] for k, v in j["monitors"].items()}
    hardware = connector_readings(trace, monitors, [])
    bounds = projected_bounds(trace, run.vertices, direction)
    links = set(bounds) - set(hardware)
    detached = []
    releases = {}
    # The two cap trajectories can cross different parallel lines at the
    # same height. Check each against the main links, not the other cap.
    # This is escape from the mechanism, not proof of no cap-cap contact.
    for part in sorted(set(bounds) - {spec["fixture"]}):
        # A pin that still spans the gap can retain an otherwise clear link.
        # For links require projection clearance from all other solids.
        other = (links if part in hardware else set(bounds)) - {part}
        gap = clearance(bounds, part, other)
        out = np.flatnonzero(gap > 0)
        known = row["outcome"] == "completed" and gap[0] <= 0
        escaped = bool(gap[-1] > 0 and len(out) and gap[0] <= 0)
        first = int(out[0]) if len(out) and gap[0] <= 0 else None
        entry = dict(detached=escaped if known else None,
                     separation_mm=float(gap[-1]), peak_separation_mm=float(gap.max()),
                     first_clear_s=trace[first]["t"] if first is not None else None,
                     first_clear_frame=first)
        if part in hardware:
            h = hardware[part]
            owner = h["reference"]
            dist = clearance(bounds, part, [owner])
            h.update(**entry, outside_owner=bool(dist[-1] > 0),
                     owner_separation_mm=float(dist[-1]))
        else:
            releases[part] = entry
        if known and escaped:
            detached.append(part)
    if not spec["targets"]:
        # Report displacement of each centre of mass, not the change of
        # the arbitrary world-frame origin. These samples give lower bounds.
        drift = {}
        for part in sorted(set(bounds) - {spec["fixture"]}):
            poses = np.array([frame["poses"][part] for frame in trace])
            rot = Rotation.from_quat(poses[:, [4, 5, 6, 3]])
            com = run.centers[part]
            shift = poses[:, :3] + rot.apply(com) - com
            drift[part] = dict(max_com_mm=float(np.max(np.linalg.norm(shift, axis=1))),
                               max_angle_deg=float(np.max(np.degrees(rot.magnitude()))))
        row["fixed_drift"] = drift
    return dict(**row, orientation=name, detached=detached, hardware=hardware,
                link_projections=releases, duration_s=spec["gravity_duration_s"])


def main(path):
    spec = json.loads((path / "inputs.json").read_text())
    run = Release(spec, path)
    gravity, holding = [], []
    if spec["inversion"]:
        for name, direction in GRAVITY.items():
            row = gravity_row(run, name, direction)
            gravity.append(row)
            (path / ("gravity-" + name + ".json")).write_text(json.dumps(row, allow_nan=False))
    if spec["holding"]:
        holding = holding_trials(spec, run, spec["hold_duration_s"],
                                 spec["external_torque_nm"], spec["external_force_n"])
    complete = all(t["outcome"] == "completed" for t in gravity + holding)
    report = dict(status="measured" if complete else "partial", engine="MuJoCo " + mj.__version__,
                  dt_s=spec["dt_s"], fixture=spec["fixture"], free_dofs=run.m.nv,
                  gravity=gravity, holding=holding,
                  scope="Independent static gravity orientations from assembled rest. "
                  "Positive separation is a projected clearance beyond all main links, "
                  "not a general proof of retention when absent. Holding probes apply "
                  "constant effort at release, not payload inertia. No preload or lifetime model.")
    if "snap_material" in spec:
        report["snap_material"] = spec["snap_material"]
    (path / "trials.json").write_text(json.dumps(report, allow_nan=False))


if __name__ == "__main__":
    main(Path(sys.argv[1]))
