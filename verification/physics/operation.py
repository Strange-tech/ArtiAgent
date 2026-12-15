"""Operating protocols and quasi-static holding evidence, separate from free-body trials.

All forces/torques are hypothetical until the effective axial compliance, material
friction and installed compression have been measured on a printed assembly.
"""
import math

PROTOCOLS = {
    "free_motion": ["assembled", "move", "release"],
    "release_adjust_lock": ["release", "adjust", "seat", "clamp", "hold", "release"],
    "friction_hold": ["preload", "adjust_under_drag", "hold", "readjust"],
    "positive_lock": ["disengage", "adjust", "engage", "hold"],
}

# Host scenarios probe sensitivity. They are never accepted as calibration.
DEFAULT_SCREEN = dict(
    friction=[0.15, 0.25, 0.35], stiffness_n_mm=[100., 500.],
    compression_mm=[0.01, 0.025, 0.05], loss_mm=[0., 0.01, 0.05],
)


def _number(v):
    return type(v) in (float, int) and 0 <= v < 1e9 and math.isfinite(v)


def validate_use(contract, source):
    uses = contract.get("joint_use", {})
    if not isinstance(uses, dict):
        raise ValueError("joint_use must map source joints to operating intent")
    valid = {j["name"]: j["type"] for j in source.get("joints", []) if j["type"] != "fixed"}
    for name, use in uses.items():
        if (name not in valid or not isinstance(use, dict)
                or set(use) - {"intent", "external_torque_nm"}
                or use.get("intent") not in ("free_motion", "hold_angle")
                or not _number(use.get("external_torque_nm", 0))
                or (valid[name] == "prismatic" and ("external_torque_nm" in use or
                                                   use["intent"] == "hold_angle"))):
            raise ValueError(f"Invalid joint use or torque at {name}")
    if "pawl_probe" in contract:
        from .elastic_pawl import validate_probe
        validate_probe(contract, source)
    settings = contract.get("preload_screen", {})
    if not isinstance(settings, dict) or set(settings) - set(DEFAULT_SCREEN):
        raise ValueError("Invalid host preload screen")
    for field, values in settings.items():
        if (not isinstance(values, list) or not 1 <= len(values) <= 8
                or any(not _number(x) or (x == 0 and field != "loss_mm") for x in values)):
            raise ValueError(f"Invalid sensitivity grid {field}")


def validate_plan(plan, contract):
    ops = plan.get("joint_operations", {})
    uses = contract.get("joint_use", {})
    if not isinstance(ops, dict) or set(ops) != set(uses):
        raise ValueError(f"Provide plan.joint_operations for {sorted(uses)} with protocol, operation and optional fastener")
    if "pawl_probe" in contract:
        name = contract["pawl_probe"]["joint"]
        proto = plan.get("joint_protocols", {}).get(name, {})
        if (proto.get("family") not in ("indexing_gear", "ratchet") or
                ops.get(name, {}).get("protocol") != "positive_lock"):
            raise ValueError("A frozen pawl test needs a positive_lock wheel and stator")
    for name, item in ops.items():
        if (not isinstance(item, dict) or set(item) - {"protocol", "operation", "fastener"}
                or not isinstance(item.get("protocol"), str)
                or item["protocol"] not in PROTOCOLS
                or not isinstance(item.get("operation"), str) or not item["operation"].strip()):
            raise ValueError(f"Provide {name} protocol from {list(PROTOCOLS)}, operation text and optional fastener")
        if uses[name]["intent"] == "hold_angle" and item["protocol"] == "free_motion":
            raise ValueError(f"{name} must also hold angle. Choose a holding protocol.")
        if "fastener" in item:
            f = item["fastener"]
            if not isinstance(f, str) or f not in plan["parts"] or not any(
                s.get("part") == f and s.get("thread") for s in plan["assembly"]
            ):
                raise ValueError(f"{name} fastener must identify a real threaded assembly step")


def spring_state(stiffness_n_mm, compression_mm, loss_mm, friction, radius_mm, demand_nm):
    """Unilateral spring after seating. Loss includes any axial unloading."""
    if not all(_number(x) for x in (stiffness_n_mm, compression_mm, loss_mm,
                                     friction, radius_mm, demand_nm)):
        raise ValueError("Expected non-negative finite magnitudes")
    remaining = max(0., compression_mm - loss_mm)
    force = stiffness_n_mm * remaining
    capacity = friction * force * radius_mm / 1000
    return dict(compression_mm=remaining, preload_n=force, capacity_nm=capacity,
                reserve_nm=capacity - demand_nm, state=(
                    "released" if not force else "below_demand" if capacity < demand_nm
                    else "covers_sampled_demand"))


def sensitivity(demand, radius, lead, settings):
    """One load-bearing face. No implicit doubling for the opposite seat."""
    if not all(_number(x) and x > 0 for x in (radius, lead)):
        raise ValueError("Missing positive face radius or thread lead")
    grid = {**DEFAULT_SCREEN, **settings}
    required, scenarios = [], []
    for mu in sorted(set(grid["friction"])):
        force = 1000 * demand / (mu * radius)
        required.append(dict(friction=mu, required_n=force))
        for k in sorted(set(grid["stiffness_n_mm"])):
            for delta in sorted(set(grid["compression_mm"])):
                states = []
                for loss in sorted({0., delta, *grid["loss_mm"]}):
                    states.append(dict(loss_mm=loss, equivalent_backoff_deg=360*loss/lead,
                                       **spring_state(k, delta, loss, mu, radius, demand)))
                scenarios.append(dict(
                    friction=mu, stiffness_n_mm=k, installed_compression_mm=delta,
                    minimum_compression_mm=force/k,
                    allowable_loss_mm=max(0., delta-force/k),
                    rotation_to_unload_deg=360*delta/lead,
                    sequence=states,
                ))
    return dict(required_preload=required, scenarios=scenarios,
                assumptions=grid, calibrated=False,
                scope="Hypothetical axial spring after seating, one friction face. "
                      "Equivalent backoff neglects backlash. No predicted loosening rate, "
                      "permitted tightening torque, stress, thread strength or creep.")


def _joint(meshes, plan, source, name, use, op, load, settings):
    protocol = op["protocol"]
    out = dict(joint=name, intent=use["intent"], **op, states=PROTOCOLS[protocol],
               load=load, holding_status="unknown", status="unknown")
    if protocol == "free_motion":
        return dict(out, status="not_applicable", holding_status="not_required",
                    reason="Check prescribed travel and retention independently.")
    if load["status"] != "measured" or load.get("peak_abs_nm") is None:
        return dict(out, reason=load.get("reason", "No measured rotary demand"))
    demand = load["peak_abs_nm"] + use.get("external_torque_nm", 0.)
    out.update(demand_nm=demand, external_torque_nm=use.get("external_torque_nm", 0.))
    if protocol == "positive_lock":
        return dict(out, reason="Needs engagement, lock strength and pose coverage evidence. "
                                "Indexed positions do not establish arbitrary-angle holding.")
    if protocol == "friction_hold":
        out["adjustment"] = "Check breakaway effort and continuous adjustment under the same preload."
    else:
        out["adjustment"] = "Check reachability released, re-seat, lock, hold and then unlock."
    fastener = op.get("fastener")
    if not fastener:
        return dict(out, reason="Measure breakaway torque and load path at the held pose. "
                                "No supported threaded compression path specified.",
                    required_normal_radius_n_mm=[
                        dict(friction=mu, minimum_n_mm=1000*demand/mu)
                        for mu in settings.get("friction", DEFAULT_SCREEN["friction"])])
    from .clamp_geometry import clamp_geometry
    geometry = clamp_geometry(meshes, plan, source, name, fastener)
    out["geometry"] = geometry
    if geometry["status"] != "measured":
        return dict(out, status=geometry["status"], reason=geometry["reason"])
    step = next(s for s in plan["assembly"] if s["part"] == fastener)
    lead = step["thread"]["lead_mm"]
    screen = sensitivity(demand, geometry["effective_radius_mm"], lead, settings)
    return dict(out, status="conditional", reason="Seating alone gives zero preload. "
                "Calibrate installed load, material friction and relaxation before claiming holding.",
                preload=screen, lead_mm=lead)


def evaluate_operations(meshes, plan, source, contract, *, out=None, cycles=1):
    from .gravity_load import gravity_loads
    validate_use(contract, source)
    validate_plan(plan, contract)
    if not plan.get("joint_operations"):
        return dict(status="unknown", reason="No declared operating protocols on this build", joints=[])
    loads = gravity_loads(meshes, plan, source)
    joints = []
    for name, op in plan["joint_operations"].items():
        try:
            row = _joint(meshes, plan, source, name, contract["joint_use"][name], op,
                         loads[name], contract.get("preload_screen", {}))
            if op["protocol"] == "positive_lock" and "demand_nm" in row:
                from .positive_lock import discrete_probe

                result = discrete_probe(meshes, plan, source, name, row["demand_nm"], out, cycles)
                row.update(discrete_lock=result, reason=result["reason"])
                if result["status"] == "supported":
                    row.update(status="supported", holding_status="supported")
            elif name in contract.get("joint_evidence", {}) and "demand_nm" in row:
                from ..joint_protocols import verified_evidence, holding_evidence
                record = verified_evidence(meshes, contract, name)
                joint = next(j for j in source["joints"] if j["name"] == name)
                measured = holding_evidence(record, row["demand_nm"], op["protocol"], joint.get("limits"))
                row["holding_measurement"] = measured
                if measured["status"] == "fail":
                    row.update(status="blocked", holding_status="fail",
                               reason="Measured upper torque is below sampled demand")
                elif (measured["status"] == "supported" and row["status"] != "blocked"
                      and op["protocol"] in ("friction_hold", "release_adjust_lock")):
                    row.update(status="supported", holding_status="supported",
                               reason="Measured lower bound covers sampled demand for this specimen")
        except (KeyError, TypeError, ArithmeticError, ValueError, RuntimeError, IndexError, OSError) as exc:
            row = dict(joint=name, protocol=op["protocol"], status="unknown",
                       holding_status="unknown", reason=str(exc))
        probe = contract.get("pawl_probe")
        if probe and name == probe["joint"]:
            from .elastic_pawl import measured_probe
            row["elastic_pawl"] = measured_probe(meshes, plan, source, probe, out)
        joints.append(row)
    return dict(status="measured" if all(r["status"] in ("conditional", "not_applicable", "supported") for r in joints)
                else "partial", joints=joints, scope="Static nominal loads and conditional preload. "
                "All standard MuJoCo runs are unpreloaded controls. Test retention separately. "
                "Discrete probes cover tested loads and states only. No proof of durability or printability.")


def summary(report):
    out = {k:v for k,v in report.items() if k != "joints"}
    out["joints"] = []
    for row in report.get("joints", []):
        item = {k:v for k,v in row.items() if k not in ("preload", "geometry")}
        if "elastic_pawl" in row:
            item["elastic_pawl"] = {k: v for k, v in row["elastic_pawl"].items()
                                    if k != "trace"}
        if "discrete_lock" in row:
            # The full stage sequence lives in the trace evidence, not the
            # prompt. Preserve actual tested loads and measured stroke.
            item["discrete_lock"] = {k: v for k, v in row["discrete_lock"].items()
                                     if k not in ("phases", "trace", "axial")}
        if "geometry" in row:
            g = row["geometry"]
            item["geometry"] = {k:v for k,v in g.items() if not isinstance(v, (list, dict))}
        if "preload" in row:
            screen = row["preload"]
            item["required_preload"] = screen["required_preload"]
            cases = screen["scenarios"]
            sample = cases[len(cases)//2]
            item["uncalibrated_example"] = sample
            # Show a feasible operating point if one exists. The middle of
            # the grid alone can be below demand even for a feasible clamp.
            supporting = [c for c in cases
                          if c["sequence"][0]["state"] == "covers_sampled_demand"]
            item["initial_conditions"] = dict(
                tested=len(cases), supporting=len(supporting),
                example=min(supporting, key=lambda c: c["friction"], default=None),
                calibrated=False,
            )
        out["joints"].append(item)
    return out
