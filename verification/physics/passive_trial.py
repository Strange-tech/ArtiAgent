"""MuJoCo worker in SI units. Contact positions are constructed in millimetres."""

import json
import math
import sys

import mujoco as mj
import numpy as np
from scipy.ndimage import map_coordinates
from scipy.spatial.transform import Rotation


def rotation(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def drive(t, limits, period):
    # Start seated at zero, approach the lower endpoint, then repeat full strokes.
    a, b = limits
    if a and t < period / 2:
        return a * (
            1 - math.cos(2 * math.pi * t / period)
        ) / 2, a * math.pi / period * math.sin(2 * math.pi * t / period)
    t -= period / 2 if a else 0
    phase = 2 * math.pi * t / period
    return a + (b - a) * (1 - math.cos(phase)) / 2, (
        b - a
    ) * math.pi / period * math.sin(phase)


def model(args, dt):
    I = np.asarray(args["inertia"])
    inertia = " ".join(map(str, [*I.diagonal(), I[0, 1], I[0, 2], I[1, 2]]))
    # Tiny disabled geoms identify the bodies for externally supplied contacts.
    xml = f"""<mujoco><option timestep="{dt}" cone="elliptic" jacobian="dense" integrator="Euler"/>
    <default><geom type="sphere" size=".001" contype="0" conaffinity="0"/></default>
    <worldbody><geom name="fixture"/>
    <body><joint type="hinge" axis="0 0 1" armature="100"/><geom name="driver"/></body>
    <body><freejoint/><inertial pos="0 0 0" mass="{args["mass_kg"]}" fullinertia="{inertia}"/><geom name="passive"/></body>
    </worldbody></mujoco>"""
    return mj.MjModel.from_xml_string(xml)


def contacts(m, d, field, pts, world, ref, lo, h, body, c):
    coords = ((pts - lo) / h).T
    if np.any(coords < 1.1) or np.any(coords > np.array(field.shape)[:, None] - 2.1):
        raise ValueError("connector left sampled domain")

    def interp(u):
        return map_coordinates(field, u, order=1, prefilter=False)

    gaps = interp(coords)
    ids = np.flatnonzero(gaps <= 0)
    if not len(ids):
        return 0, 0.0
    # Keep spatially separated deep samples to avoid redundant constraints.
    chosen = []
    for i in ids[np.argsort(gaps[ids])]:
        if (
            chosen
            and np.min(np.sum((pts[chosen] - pts[i]) ** 2, axis=1))
            < max(0.35, 2 * h) ** 2
        ):
            continue
        chosen.append(i)
        if len(chosen) >= 16:
            break
    x = coords[:, chosen]
    normals = (
        np.array([interp(x + v[:, None]) - interp(x - v[:, None]) for v in np.eye(3)]).T
        @ ref.T
    )
    for i, n in zip(chosen, normals):
        length = np.linalg.norm(n)
        if length < 1e-9:
            raise ValueError("ambiguous surface normal")
        n /= length
        con = mj.MjContact()
        con.geom[:] = [body, 2]
        con.flex[:] = -1
        con.elem[:] = -1
        con.vert[:] = -1
        con.dim = 3
        con.dist = gaps[i] * 0.001
        con.pos[:] = (world[i] - 0.5 * gaps[i] * n) * 0.001
        con.frame[:3] = n
        tangent = np.cross(n, np.eye(3)[np.argmin(abs(n))])
        tangent /= np.linalg.norm(tangent)
        con.frame[3:6] = tangent
        con.frame[6:] = np.cross(n, tangent)
        con.friction[:] = [c["friction"], c["friction"], 0.001, 0.0001, 0.0001]
        con.solref[:] = [max(0.002, 2.2 * c["dt_s"]), 1.0]
        con.solimp[:] = [0.95, 0.99, 0.001, 0.5, 2]
        if mj.mj_addContact(m, d, con):
            raise ValueError("contact buffer full")
    return len(chosen), float(-gaps.min())


def run(a, fields, g, held=False):
    c = a["config"]["cycle"]
    dt = c["dt_s"]
    period = c["period_s"]
    h = c["grid_mm"]
    m = model(a, dt)
    d = mj.MjData(m)
    m.opt.gravity[:] = np.array(a["rotation"]) @ g
    com = np.array(a["com_mm"])
    z = np.array(a["outward"])
    pivot = np.array(a["pivot_mm"])
    lo = np.array(a["lo"])
    pts = fields["points"] - com
    d.qpos[1:4] = com * 0.001
    end = (c["cycles"] + (0.5 if a["limits"][0] else 0)) * period
    row = dict(
        gravity_m_s2=g,
        operation="stationary_control" if held else "driven_cycle",
        contact_steps=[0, 0],
        peak_penetration_mm=0.0,
        peak_outward_mm=0.0,
        peak_inward_mm=0.0,
        peak_unwind_turns=0.0,
        trace=[],
        first_crossing=None,
    )
    prev = np.eye(3)
    turn = 0.0
    spec = a["criteria"]
    stride = max(1, math.ceil(end / dt / 160))
    for k in range(math.ceil(end / dt) + 1):
        t = k * dt
        q, v = drive(t, a["limits"], period)
        if held:
            q, v = 0.0, 0.0
        D = rotation(q)
        d.qpos[0] = q
        d.qvel[0] = v
        mj.mj_step1(m, d)
        R = d.xmat[2].reshape(3, 3).copy()
        x = d.xpos[2] * 1000
        turn += (
            a["hand"]
            * float(Rotation.from_matrix(R @ prev.T).as_rotvec() @ z)
            / math.tau
        )
        prev = R
        displacement = R @ (pivot - com) + x - pivot
        dz = float(displacement @ z)
        row.update(
            seconds=t,
            final_axial_mm=dz,
            final_unwind_turns=turn,
            peak_outward_mm=max(row["peak_outward_mm"], dz),
            peak_inward_mm=max(row["peak_inward_mm"], -dz),
            peak_unwind_turns=max(row["peak_unwind_turns"], turn),
        )
        state = dict(
            t_s=t,
            angle_rad=q,
            axial_mm=dz,
            unwind_turns=turn,
            com_mm=x.tolist(),
            quat_wxyz=d.qpos[4:8].tolist(),
        )
        loss = None
        if "max_withdrawal_mm" in spec and dz > spec["max_withdrawal_mm"]:
            loss = "withdrawal"
        if "max_unwind_turns" in spec and turn > spec["max_unwind_turns"]:
            loss = "winding"
        if "bands_mm" in spec:
            b, f = spec["bands_mm"]
            overlap = max(0.0, min(b[1] + dz, f[1]) - max(b[0] + dz, f[0]))
            if overlap < spec["min_overlap_mm"]:
                loss = "projected_overlap_proxy"
        if "capture" in spec:
            cp = np.array(a["rotation"]) @ (
                np.asarray(spec["capture"]["center_mm"]) - a["world_origin_mm"]
            )
            if (
                np.linalg.norm(R @ (cp - com) + x - cp)
                > spec["capture"]["max_drift_mm"]
            ):
                loss = "capture_drift"
        if loss and row["first_crossing"] is None:
            row["first_crossing"] = dict(state, criterion=loss)
        if k % stride == 0 or t >= end:
            row["trace"].append(state)
        if t >= end:
            break
        world = pts @ R.T + x
        try:
            for b, (name, ref) in enumerate([("fixed", np.eye(3)), ("driven", D)]):
                n, depth = contacts(
                    m, d, fields[name], world @ ref, world, ref, lo, h, b, c
                )
                row["contact_steps"][b] += int(n > 0)
                row["peak_penetration_mm"] = max(row["peak_penetration_mm"], depth)
            if row["peak_penetration_mm"] > 2 * h:
                raise ValueError("excessive sample penetration")
        except ValueError as exc:
            return dict(row, outcome="inconclusive", reason=str(exc))
        # Rebuild the contact constraints after adding mesh contacts to step1.
        mj.mj_makeConstraint(m, d)
        mj.mj_projectConstraint(m, d)
        mj.mj_fwdVelocity(m, d)
        mj.mj_step2(m, d)
        if (
            np.any(d.warning.number)
            or not np.isfinite(d.qpos).all()
            or abs(d.time - t - dt) > 1e-7
        ):
            return dict(row, outcome="inconclusive", reason="solver warning")
    defined = any(
        k in spec
        for k in ["max_withdrawal_mm", "max_unwind_turns", "bands_mm", "capture"]
    )
    return dict(
        row,
        outcome="candidate_loss"
        if row["first_crossing"]
        else "no_sampled_crossing"
        if defined
        else "diagnostics_only",
    )


if __name__ == "__main__":
    args = json.load(sys.stdin)
    with np.load(sys.argv[1], allow_pickle=False) as f:
        fields = dict(f)
    trials = [run(args, fields, g) for g in args["config"]["gravity_m_s2"]]
    controls = (
        [run(args, fields, g, held=True) for g in args["config"]["gravity_m_s2"]]
        if args["config"]["cycle"]["paired_control"]
        else []
    )
    print(
        json.dumps(
            dict(
                status="unknown",
                engine="MuJoCo " + mj.__version__,
                trials=trials,
                controls=controls,
            ),
            allow_nan=False,
        )
    )
