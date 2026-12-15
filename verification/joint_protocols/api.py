"""Route C1 family templates to conditional C2 engineering screens."""

from synthesis.joint_catalog import FAMILIES, OPTIONS
from synthesis.joint_catalog import parameters as dimensions

from .evidence import _verified_record, mesh_digest, number


def _dimensions(family, supplied):
    if not isinstance(family, str) or family not in FAMILIES:
        raise ValueError("Unknown mechanism family")
    if not isinstance(supplied, dict) or not all(number(v) for v in supplied.values()):
        raise ValueError("Expected finite nominal dimensions")
    options = {"scale_mm", "clearance_mm", *OPTIONS[family]}
    p = dimensions(family, **{k: supplied[k] for k in options & supplied.keys()})
    # Support both builder arguments and the exact expanded catalog record. A
    # report cannot override the derived features or introduce a pass flag.
    if any(k not in p or p[k] != v for k, v in supplied.items()):
        raise ValueError(f"Use the catalog parameters for {family}: {sorted(options)}")
    return p


def describe(family=None):
    """Return role names, template dimensions and required specimen observations."""
    from .models import PENDING

    if family is None:
        return {name: describe(name) for name in FAMILIES}
    p = _dimensions(family, {})
    return dict(
        family=family,
        **FAMILIES[family],
        parameters=p,
        inputs=["scale_mm", "clearance_mm", *OPTIONS[family]],
        specimen_pending=list(PENDING[family]),
    )


def _roles(entry):
    names = FAMILIES[entry["family"]]["parts"]
    return entry.get("parts", {role: role for role in names})


def validate_plan(plan, contract=None, source=None):
    """Validate editable declaration only. Host evidence never enters the plan."""
    protocols = plan.get("joint_protocols", {})
    if not isinstance(protocols, dict):
        raise ValueError("Expected joint_protocols keyed by joint name")
    joints = None if source is None else {j["name"]: j for j in source["joints"]}
    for name, entry in protocols.items():
        if (
            not isinstance(name, str)
            or not name
            or not isinstance(entry, dict)
            or set(entry) - {"family", "parameters", "parts"}
            or (joints is not None and name not in joints)
        ):
            raise ValueError(f"Invalid joint protocol for {name}")
        family = entry.get("family")
        _dimensions(family, entry.get("parameters", {}))
        roles = _roles(entry)
        expected = FAMILIES[family]["parts"]
        if (
            not isinstance(roles, dict)
            or set(roles) != set(expected)
            or any(not isinstance(v, str) or not v for v in roles.values())
            or len(set(roles.values())) != len(roles)
            or ("parts" in plan and set(roles.values()) - set(plan["parts"]))
        ):
            raise ValueError(f"Map {family} roles {expected} to distinct parts")


def _screen(family, p, meshes, joint, record, mismatch=False):
    from .models import PENDING, predictions

    checks = predictions(family, p, joint, record)
    pending = set(PENDING[family])
    target = FAMILIES[family]["target"]
    kind = joint.get("type")
    if kind == "continuous":
        kind = "revolute"
    if kind and kind != target:
        checks.append(
            dict(
                check="target_alignment",
                basis="source",
                status="unknown",
                source_type=kind,
                catalog_target=target,
                reason="Review additional constraints or compliant behavior separately.",
            )
        )
    missing = set(FAMILIES[family]["parts"]) - set(meshes or {})
    if missing:
        checks.append(
            dict(check="role_meshes", basis="mesh", status="unknown", missing=sorted(missing))
        )
    else:
        from .geometry import measure

        checks.extend(measure(family, p, meshes, joint, record))
    if mismatch:
        checks.append(
            dict(
                check="specimen_binding",
                basis="host",
                status="unknown",
                reason="Mesh digest changed. Ignored all specimen observations.",
            )
        )
    blockers = sorted({c["check"] for c in checks if c.get("blocker")})
    # Only actual mesh contradictions or host observations may veto the digital model.
    # A conditional estimate can flag a design risk, never certify or veto a drawing.
    status = "fail" if blockers else ("unknown" if missing else "conditional")
    return dict(
        family=family,
        status=status,
        checks=checks,
        digital_blockers=blockers,
        specimen_pending=sorted(pending),
        specimen_id=record.get("specimen_id"),
        scope="Template estimates and local geometry only. Evaluate motion, "
        "assembly, use and manufacturing independently.",
    )


def screen(family, parameters, *, meshes=None, evidence=None, joint=None):
    """Screen a standalone C1 template. Use evaluate() for an assembled project."""
    p = _dimensions(family, parameters)
    digest = mesh_digest(meshes) if meshes else None
    contract = {"joint_evidence": {"local": evidence}} if evidence else {}
    record = _verified_record(contract, "local", digest)
    result = _screen(family, p, meshes, joint or {}, record, bool(evidence and not record))
    return dict(result, mesh_sha256=digest)


def evaluate(meshes, plan, source, contract):
    """Bind each role to compiled parts and each observation to the full assembly."""
    validate_plan(plan, contract, source)
    protocols = plan.get("joint_protocols", {})
    reports, blockers, pending = {}, [], []
    digest = mesh_digest(meshes) if protocols and meshes else None
    joints = {j["name"]: j for j in source["joints"]}
    for name, entry in protocols.items():
        family = entry["family"]
        parts = _roles(entry)
        subset = {k: meshes[v] for k, v in parts.items() if v in meshes}
        p = _dimensions(family, entry.get("parameters", {}))
        record = _verified_record(contract, name, digest)
        stale = name in contract.get("joint_evidence", {}) and not record
        local = joints[name]
        if family == "conical_snap":
            step = next((s for s in plan.get("assembly",[]) if s.get("part")==parts["plug"]),{})
            if "insert" in step:
                local = dict(local, axis=step["insert"])
        result = _screen(family, p, subset, local, record, stale)
        if family in ("snap_ball","conical_snap") and "snap_profile" in contract:
            # A possibly reshaped final part must never inherit nominal splay values.
            old = result["checks"]
            result["checks"] = [c for c in old if c.get("basis")!="nominal"]
            result["catalog_note"] = "Read snap_contact for registered dimensions and load estimates."
        reports[name] = dict(result, parts=parts)
        blockers.extend(f"{name}/{k}" for k in result["digital_blockers"])
        pending.extend(f"{name}/{k}" for k in result["specimen_pending"])
    status = "conditional" if protocols else "not_requested"
    if any(r["status"] == "unknown" for r in reports.values()):
        status = "unknown"
    return dict(
        status="fail" if blockers else status,
        mesh_sha256=digest,
        joints=reports,
        digital_blockers=sorted(blockers),
        specimen_pending=sorted(pending),
    )
