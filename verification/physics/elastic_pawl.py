"""Local, one-pitch elastic cam/follower probe. Units mm, N and MPa."""
import json
import math

import numpy as np
import trimesh


SCOPE = (
    "Single measured STL plane. Quasistatic prescribed angle, small-deflection "
    "Euler-Bernoulli leaf, reversible linear elasticity and frictionless radial "
    "obstacles. Forward is positive about the declared axis. Peak torque is a "
    "finite difference of elastic potential. Finger load is "
    "constant, keeper stroke is imposed. No keeper installation, root notch, "
    "tangential compliance, friction, plasticity, release after printing, "
    "rated holding load, fatigue, or proof of dynamic engagement."
)


def _number(x):
    if type(x) not in (int, float) or not math.isfinite(x):
        raise ValueError("Expected a finite number")
    return float(x)


def _section(mesh, z, normal=2):
    n = np.eye(3)[normal]
    lines = trimesh.intersections.mesh_plane(mesh, n, n*z)
    if not 0 < len(lines) <= 4000:
        raise ValueError("Missing or too dense axial section")
    return lines[:, :, [i for i in range(3) if i != normal]]


def _hits(lines, y):
    """Return x intersections of line segments at ordinates y."""
    start, diff = lines[:, 0], lines[:, 1] - lines[:, 0]
    dy = np.where(abs(diff[:, 1]) > 1e-11, diff[:, 1], np.nan)
    t = (np.asarray(y).reshape(-1, 1)-start[:, 1])/dy
    return np.where((t >= -1e-10) & (t <= 1+1e-10),
                    start[:, 0]+t*diff[:, 0], np.nan)


def _measure(frame, lines, length, z, threshold):
    """Bound the rectangular shank at several locations away from the head."""
    stations = np.linspace(.28, .84, 8) * length
    cuts = _hits(lines, stations)
    sizes = []
    for s, xs in zip(stations, cuts):
        xs = np.unique(xs[xs > threshold].round(6))
        if len(xs) < 2:
            continue
        # Obtain out-of-plane depth at the radial center of this strip.
        zi = _hits(_section(frame, s, 1)[:, :, ::-1], xs[:2].mean())[0]
        left, right = zi[zi < z], zi[zi > z]
        if len(left) and len(right):
            sizes.append([xs[0], xs[1]-xs[0], min(right)-max(left)])
    if len(sizes) < 6:
        raise ValueError("No continuous leaf shank at the declared root")
    x, t, b = np.median(sizes, axis=0)
    same = np.max(np.abs(np.asarray(sizes)-[x, t, b]), axis=1) < 1e-3
    if t <= 0 or b <= 0 or same.sum() < 5:
        raise ValueError("Expected a prismatic leaf with an identifiable thickness")
    return dict(thickness_mm=float(t), width_mm=float(b), length_mm=length,
                shank_inner_mm=float(x), matching_sections=int(same.sum()))


def _flexibility(s, a, rigidity):
    """Clamped beam displacement at s per unit transverse load at a."""
    return np.minimum(s, a)**2 * (3*np.maximum(s, a)-np.minimum(s, a))/(6*rigidity)


def _equilibrium(s, gap, load_at, stroke, rigidity, keeper, tip_at=None):
    """Enforce radial nonpenetration by solving the unilateral support problem.

    Inward u = free - C R <= gap, outward R >= 0. For a fixed keeper
    displacement, eliminate the actuation force via the Schur complement.
    Energy is relative to the no-contact pressed state, including finger work.
    """
    C = _flexibility
    ca = C(s, load_at, rigidity)
    aa = C(load_at, load_at, rigidity)
    residual = ca * (stroke/aa) - gap
    active = []
    pressure = np.array([])
    for _ in range(40):
        if active:
            columns = C(s[:, None], s[active], rigidity)
            if keeper:
                columns -= np.outer(ca, ca[active])/aa
            pressure = np.linalg.solve(columns[active], residual[active])
            if pressure.min() < 0.:
                active.pop(int(pressure.argmin()))
                continue
            error = residual - columns @ pressure
        else:
            pressure = np.array([])
            error = residual
        if error.max() <= 1e-8:
            break
        active.append(int(error.argmax()))
    else:
        raise ValueError("Unresolved beam contact")
    force = (stroke + (ca[active] @ pressure if keeper else 0.))/aa
    # With point loads, the moment is piecewise linear, extremal at a load or root.
    levers = np.r_[load_at, s[active]]
    forces = np.r_[force, -pressure]
    moments = np.maximum(levers - np.r_[0., levers][:, None], 0.) @ forces
    tip = C(load_at if tip_at is None else tip_at, levers, rigidity) @ forces
    return dict(input_n=float(force), contact_n=float(pressure.sum()), tip_inward_mm=float(tip),
                moment_nmm=float(np.max(abs(moments))),
                energy_nmm=float(.5*(pressure @ residual[active])),
                contacts_mm=s[active].tolist())


def _sweep(wheel, frame, origin, axis, teeth, family, spec, profile):
    if (family not in ("indexing_gear", "ratchet") or type(teeth) is not int
            or not 3 <= teeth <= 128):
        raise ValueError("Unsupported pawl family or tooth count")
    mode = spec["mode"]
    if mode not in ("finger", "keeper", "preloaded"):
        raise ValueError("Unknown engagement protocol")
    material = profile["provisional_simulation"]
    E = _number(material["youngs_modulus_mpa"])
    limit = _number(material["screening_tensile_stress_mpa"])
    wall = _number(profile["fabrication_constraints"]["minimum_structural_wall_mm"])
    length = _number(spec["root_mm"])
    z = _number(spec["section_z_mm"])
    nose = _number(spec["nose_half_mm"])
    a = length - _number(spec.get("press_at_mm", 0))
    stroke = _number(spec.get("stroke_mm", 0))
    count = spec.get("steps", 128)
    if type(count) is not int or not 32 <= count <= 512:
        raise ValueError("Use 32 to 512 steps per pitch")
    if (min(E, wall, limit, a, nose) <= 0 or not nose < length <= 500
            or a > length+nose or not 0 <= stroke < a
            or (mode == "preloaded") != (stroke == 0)):
        raise ValueError("Invalid material, geometry or operating stroke")
    B = np.array([spec["outward"], spec["toward_root"], axis], dtype=float).T
    o = np.asarray(origin, dtype=float)
    if B.shape != (3, 3) or o.shape != (3,) or not np.isfinite(o).all() or not np.allclose(
            B.T @ B, np.eye(3), atol=1e-7, rtol=0.):
        raise ValueError("Expected an orthonormal frame and finite joint origin")

    def local(mesh):
        if not mesh.is_volume or not np.isfinite(mesh.vertices).all():
            raise ValueError("Need finite solid inputs")
        return trimesh.Trimesh((mesh.vertices-o) @ B, mesh.faces, process=False)

    stator = local(frame)
    flank = _section(stator, z)
    rotor = _section(local(wheel), z)
    threshold = float(.90 * rotor[:, :, 0].max())
    if threshold <= 0:
        raise ValueError("No wheel at the indicated side")
    beam = _measure(stator, flank, length, z, threshold)
    thickness, width = beam["thickness_mm"], beam["width_mm"]
    EI = E*width*thickness**3/12
    # Use real section vertices and fine intermediate samples. Capture shoulders
    # as well as the nose, instead of assuming first contact on the center ray.
    pitch = math.tau / teeth
    ys = np.r_[np.linspace(-nose, nose, 151), np.linspace(nose, length*.84, 81),
               flank[:, :, 1].ravel()]
    ys = ys[(ys >= -nose) & (ys <= .84*length)]
    trace = []
    handedness = np.linalg.det(B)
    for ang in np.linspace(0, pitch, count+1):
        c, h = math.cos(ang), math.sin(ang)*handedness
        rotated = rotor @ np.array([[c,h],[-h,c]])
        ends = rotated[:, :, 1].ravel()
        y = np.unique(np.r_[ys, ends[(ends >= -nose) & (ends <= .84*length)]].round(8))
        if len(y) * max(len(flank), len(rotated)) > 1000000:
            raise ValueError("Section search budget exceeded")
        x = _hits(flank, y)
        inside = np.min(np.where(x > .75*threshold, x, np.inf), axis=1)
        rim = np.fmax.reduce(_hits(rotated, y), axis=1)
        valid = np.isfinite(rim) & np.isfinite(inside) & (rim > 0)
        if not np.any(valid & (abs(y) < nose)):
            raise ValueError("No facing pawl and rotor at the selected section")
        gap = (inside-rim)[valid]
        row = _equilibrium(length-y[valid], gap, a, stroke, EI, mode=="keeper", length)
        row.update(angle_deg=math.degrees(ang), gap_mm=float(gap.min()),
                   stress_mpa=row.pop("moment_nmm")*6/(width*thickness**2))
        trace.append(row)

    energy = np.array([p["energy_nmm"] for p in trace])
    delta = np.diff(energy)
    gaps = np.array([p["gap_mm"] for p in trace])
    stress = max(p["stress_mpa"] for p in trace)
    forward = max(0., float(delta.max()))*count/pitch
    reverse = max(0., float(-delta.min()))*count/pitch
    coarse = np.diff(energy[::2])*count/(2*pitch)
    engaged = [p["angle_deg"] for p in trace if p["contact_n"] > 0]
    tip = np.array([p["tip_inward_mm"] for p in trace])
    issues = []
    if thickness < wall-1e-5:
        issues.append("shank_below_profile")
    if max(abs(tip)) > .15*length:
        issues.append("large_stroke_linearization_uncertain")
    if stress > limit:
        issues.append("stress_above_screen")
    if min(gaps[0], gaps[-1]) < -1e-5:
        issues.append("unstressed_seat_overlap_requires_assembly_evidence")
    if min(energy.max()-energy[0], energy.max()-energy[-1]) <= 1e-8:
        issues.append("no_separating_barrier")
    if abs(gaps[0]-gaps[-1]) > .01 or abs(energy[0]-energy[-1]) > 1e-4:
        issues.append("unequal_pitch_endpoints")
    if family == "ratchet" and reverse <= forward:
        issues.append("no_reverse_advantage")
    abrupt = max(abs(delta)) > .15*max(float(np.ptp(energy)), 1e-8)
    if abrupt:
        issues.append("steep_flank_peaks_step_sensitive")
    return dict(status="conditional", mode=mode, scope=SCOPE, calibrated=False,
                family=family, beam=beam, pitch_deg=360./teeth,
                angular_step_deg=360./teeth/count, peak_mpa=stress,
                forward_peak_nmm=forward, reverse_peak_nmm=reverse,
                peak_scope=("Unresolved steep step. Discrete slopes only, not a holding torque."
                            if abrupt else "Sampled elastic slopes only, not a holding torque."),
                coarser_forward_peak_nmm=max(0., float(coarse.max())),
                coarser_reverse_peak_nmm=max(0., float(-coarse.min())),
                forward_barrier_nmm=float(energy.max()-energy[0]),
                reverse_barrier_nmm=float(energy.max()-energy[-1]),
                peak_tooth_force_n=max(p["contact_n"] for p in trace),
                first_contact_deg=engaged[0] if engaged else None,
                last_contact_deg=engaged[-1] if engaged else None,
                seat_forces_n=[trace[0]["contact_n"], trace[-1]["contact_n"]],
                tip_travel_mm=float(np.ptp(tip)),
                seat_tip_return_error_mm=float(abs(tip[-1]-tip[0])),
                unstressed_overlap_mm=max(0., -float(gaps.min())),
                free_stroke_mm=float(stroke),
                seat_delta_mm=float(gaps[-1]-gaps[0]), first_touch_mm=float(gaps.min()),
                seat_gap_mm=[float(gaps[0]),float(gaps[-1])],
                no_load_clear=bool(gaps.min() >= 0),
                screening_mpa=limit, issues=issues, trace=trace)


def evaluate(wheel, frame, origin, axis, teeth, family, spec, profile):
    """Estimate a positive rotation by one declared pitch.

    Host spec coordinates in millimetres relative to origin, in an orthonormal
    (outward, toward_root, axis) frame. The axial slice section_z_mm must
    intersect both the tooth band and the straight leaf. The shank extends
    toward_root from the nominal nose center at zero to root_mm. Sample the
    finite nose over +/- nose_half_mm and the adjacent shank. At press_at_mm
    a keeper prescribes stroke_mm, or a finger applies the force that would
    generate stroke_mm on the released beam. A preloaded leaf needs neither.
    """
    try:
        with np.errstate(invalid="raise", divide="raise", over="raise"):
            result = _sweep(wheel, frame, origin, axis, teeth, family, spec, profile)
        json.dumps(result, allow_nan=False)
        return result
    except (ValueError, TypeError, AttributeError, KeyError, ArithmeticError,
            IndexError, RuntimeError, np.linalg.LinAlgError) as exc:
        return dict(status="unknown", reason=str(exc), scope=SCOPE, calibrated=False)


def validate_probe(contract, source):
    """The host fixes the material, beam frame, imposed action and sampling."""
    from synthesis.snap_fit import validate_material_profile
    probe = contract["pawl_probe"]
    if (not isinstance(probe, dict) or set(probe) != {"profile", "joint", "spec"}
            or "snap_profile" in contract or "snap_task" in contract):
        raise ValueError("Choose a single rotary probe or an axial snap study")
    validate_material_profile(probe["profile"])
    joints = source["joints"]
    if (len(joints) != 1 or joints[0]["name"] != probe["joint"]
            or joints[0]["type"] != "revolute" or probe["joint"] not in contract.get("joint_use", {})):
        raise ValueError("Pawl analysis requires a specified single revolute pair")
    s = probe["spec"]
    required = {"outward","toward_root","mode","section_z_mm","root_mm","nose_half_mm"}
    if not isinstance(s,dict) or not required <= set(s) or set(s)-required-{"press_at_mm","stroke_mm","steps"}:
        raise ValueError("Unknown or incomplete pawl measurement spec")
    for k in ("outward", "toward_root"):
        if not isinstance(s[k],list) or len(s[k]) != 3:
            raise ValueError("Expected two three-dimensional beam directions")
        for v in s[k]:
            _number(v)
    from ..solids import unit
    axes = np.asarray([s["outward"], s["toward_root"], unit(joints[0]["axis"])])
    if not np.allclose(axes@axes.T, np.eye(3), atol=1e-7, rtol=0):
        raise ValueError("Pawl frame must be orthonormal")
    _number(s["section_z_mm"])
    length, nose = _number(s["root_mm"]), _number(s["nose_half_mm"])
    press = length - _number(s.get("press_at_mm",0))
    stroke = _number(s.get("stroke_mm",0))
    steps = s.get("steps",128)
    if (not 0 < nose < length <= 500 or type(steps) is not int or not 32 <= steps <= 512
            or not 0 <= stroke < press <= length+nose
            or s["mode"] not in ("preloaded","keeper","finger")
            or (s["mode"] == "preloaded") != (stroke == 0)):
        raise ValueError("Invalid pawl dimensions, sampling or actuation")


def measured_probe(meshes, plan, source, probe, out):
    """Additional conditional evidence. Never promote the independent holding result."""
    import hashlib
    from pathlib import Path
    from ..solids import unit
    from ..joint_protocols.evidence import mesh_digest
    try:
        joint = source["joints"][0]
        proto = plan["joint_protocols"][probe["joint"]]
        frame, wheel = (proto["parts"][role] for role in ("stator", "wheel"))
        if (plan["parts"][frame] != joint["parent"] or plan["parts"][wheel] != joint["child"]
                or joint["name"] != probe["joint"]):
            raise ValueError("Stator and wheel must match source joint roles")
        result = evaluate(meshes[wheel], meshes[frame], joint["origin_mm"], unit(joint["axis"]),
                          proto["parameters"]["teeth"], proto["family"], probe["spec"], probe["profile"])
        result["mesh_sha256"] = mesh_digest(meshes)
        if out is not None and "trace" in result:
            path = Path(out)/"pawl-trace.json"
            payload = json.dumps(dict(probe=probe, result=result), allow_nan=False).encode()
            path.write_bytes(payload)
            result.pop("trace")
            result.update(trace_file=path.name, trace_sha256=hashlib.sha256(payload).hexdigest())
        return result
    except (OSError, ValueError, TypeError, KeyError, IndexError, ArithmeticError) as exc:
        return dict(status="unknown",reason=str(exc),scope=SCOPE,calibrated=False)
