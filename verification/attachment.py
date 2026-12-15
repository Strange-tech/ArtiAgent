"""Separate fastened joints. Retention observations are specific to the declared use."""

import numpy as np
from trimesh.transformations import rotation_matrix

from .connector_retention import withdraw
from .inventory import _body_parts
from .solids import SurfaceDistances, overlap, solid, unit


def _axes(insert):
    z = unit(insert)
    x = unit(np.cross(z, np.eye(3)[np.argmin(abs(z))]))
    y = np.cross(z, x)
    return [sign * v for v in (z, x, y) for sign in (1, -1)]


def _twist(name, axis, origin, obstacles, bodies):
    # One overlapping pose suffices to rule out that pure path. Absence of
    # overlap at these poses does not establish a clear rotation.
    for angle in (5, 15, 30, 60, 90):
        t = rotation_matrix(np.radians(angle), axis, origin)
        moved = bodies[name].transform(t[:3])
        for other in obstacles:
            vol = overlap(moved, bodies[other])
            if vol > 1e-7:
                return dict(state="blocked", obstacle=other, angle_deg=angle, overlap_mm3=vol)
    return dict(state="unknown")


def _release(environment, names):
    rows = environment.get("gravity", [])
    six = {"upright", "inverted", "+X", "-X", "+Y", "-Y"}
    complete = len(rows) == 6 and {r["orientation"] for r in rows} == six
    detached = []
    peaks = {}
    for r in rows:
        complete &= r.get("outcome") == "completed"
        detached += [(r["orientation"], n) for n in r.get("detached", [])]
        for name in names - {environment.get("fixture")}:
            reading = r.get("fixed_drift", {}).get(name)
            if not reading or r.get("link_projections", {}).get(name, {}).get("detached") is None:
                complete = False
                continue
            old = peaks.setdefault(name, dict(max_com_mm=0., max_angle_deg=0.))
            for k in old:
                old[k] = max(old[k], reading[k])
    return dict(status="fail" if detached else "pass" if complete else "unknown",
                orientations=len(rows), detached=detached, observed_peak=peaks,
                reason=environment.get("reason") or next((r.get("reason") for r in rows if r.get("reason")), None))


def inspect_attachment(report, meshes, plan, source, joint):
    name = joint["name"]
    family = plan.get("joint_protocols", {}).get(name, {}).get("family")
    by_step = {s["part"]: s for s in plan["assembly"]}
    threads = {k for k, v in by_step.items() if v.get("thread")}
    hardware = threads | {p["part"] for p in plan.get("pins", [])}
    issues = []
    main = _body_parts(meshes, plan, source, hardware, issues)
    if issues:
        raise ValueError("; ".join(issues))
    ends = {main[joint[k]] for k in ("parent", "child")}
    bodies = {n: solid(m) for n, m in meshes.items()}
    distances = SurfaceDistances()
    free = _release(report.get("environment", {}), set(meshes))
    evidence = dict(family=family, release=free, probes=[], status="unknown",
                    scope="Separate rigid parts, six signed pull/rotation directions per inserted "
                          "carrier, and gravity from rest. No global bound, fatigue or payload proof.")
    if len(ends) != 2 or not ends.issubset(by_step):
        return dict(evidence, reason="Missing independent assembly steps for fixed endpoints")
    installed = {c.get("part") for c in report["checks"]
                 if c["stage"] == "assembly" and c["status"] == "pass"}
    secure = {c.get("part") for c in report["checks"]
              if c["stage"] == "thread_pull" and c["status"] == "pass"} & threads & installed
    root = plan["assembly"][0]["part"]
    all_blocked = True
    for n in sorted(ends - {root}):
        step = by_step[n]
        if "insert" not in step:
            return dict(evidence, reason="Unknown installation direction")
        others = sorted(set(bodies) - {n})
        # Test the actual insertion axis and two orthogonal tangents. The
        # nominal origin of a fixed URDF is not necessarily on the connector.
        center = meshes[n].center_mass
        for i, axis in enumerate(_axes(step["insert"])):
            pull = withdraw(n, axis, others, bodies, distances)
            twist = _twist(n, axis, center, others, bodies)
            evidence["probes"].append(dict(part=n, axis=axis.tolist(), pull=pull, twist=twist))
            all_blocked &= pull["state"] == twist["state"] == "blocked"
            if i == 1:
                # Counterfactual: removal of a captured threaded pin should
                # reopen the assembly path. Nearby unrelated screws do not count.
                lock = pull.get("obstacle")
                secured = (lock in secure and by_step[lock]["thread"]["receiver"] == root)
                without = [m for m in others if m != lock]
                if secured and without:
                    unlocked = withdraw(n, axis, without, bodies, distances)
                    evidence["probes"][-1]["without_fastener"] = unlocked
                    secured &= unlocked["state"] == "clear"
                all_blocked &= secured
    if family == "conical_snap" and report.get("snap_contact"):
        model = report["snap_contact"]
        witness = model.get("geometry", {})
        valid = (witness.get("joint")==name and witness.get("plug") in installed and
                 model.get("status")=="conditional" and free["status"]=="pass" and
                 model.get("predicted_barrier_nmm",0)>0 and len(evidence["probes"])==6 and
                 all(q["pull"]["state"]==q["twist"]["state"]=="blocked" for q in evidence["probes"]))
        return dict(evidence, status="fail" if free["status"]=="fail" else "pass" if valid else "unknown",
                    evidence_kind="reduced_elastic_model", reason="Local elastic capture, six rigid pulls/twists "
                    "and six gravity releases. No service-load rating." if valid else
                    "Inspect model, installation, pull/twist and gravity evidence separately.")
    if family in ("magnetic", "conical_snap"):
        # No force law for a magnet or recovery law for a compliant barb in a
        # rigid release. Keep the gravity observation as a control only.
        return dict(evidence, reason="Need magnetic pull, shear and bond data" if family == "magnetic"
                    else "Need insertion deformation, elastic recovery and pull-out evidence",
                    evidence_kind="unsupported_material")
    if free["status"] == "fail":
        return dict(evidence, status="fail", reason="Passive separation observed under gravity")
    if not all_blocked or not evidence["probes"] or not threads:
        return dict(evidence, reason="No confirmed threaded retention and anti-rotation path")
    if (set(meshes) != ends | threads | {root} or not threads <= secure
            or not set(meshes) - {root} <= installed):
        return dict(evidence, reason="The complete attachment chain has not been verified")
    if free["status"] != "pass":
        return dict(evidence, reason=free["reason"] or "Six complete passive releases required")
    return dict(evidence, status="pass", reason="Installed cross-fasteners block withdrawal, "
                "pure twist probes blocked and six gravity releases retained the parts")
