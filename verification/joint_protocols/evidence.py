"""Host observations bound to an exact, named, assembly-space triangle set."""

import hashlib
import math
import re
import struct

import numpy as np


def mesh_digest(meshes):
    """Hash sorted parts and triangle coordinates, independent of indexing and winding."""
    if not meshes:
        raise ValueError("Expected a nonempty assembly")
    digest = hashlib.sha256(b"ArtiAgent/joint-evidence/1\0")
    for name, mesh in sorted(meshes.items()):
        key = name.encode("utf8")
        triangles = np.array(mesh.triangles, dtype="<f8", copy=True)
        if not triangles.size or not np.isfinite(triangles).all():
            raise ValueError(f"Expected finite nonempty mesh for {name}")
        triangles[triangles == 0] = 0.0  # normalize negative zero
        order = np.lexsort(triangles.transpose(2, 0, 1)[::-1], axis=-1)
        rows = np.take_along_axis(triangles, order[:, :, None], axis=1).reshape(-1, 9)
        digest.update(struct.pack("<QQ", len(key), len(rows)))
        digest.update(key)
        digest.update(rows[np.lexsort(rows.T[::-1])].tobytes())
    return digest.hexdigest()


def number(x):
    return type(x) in (float, int) and -1e9 < x < 1e9 and math.isfinite(x)


def _limits(v):
    return (
        isinstance(v, (list, tuple)) and len(v) == 2 and all(number(x) for x in v) and v[0] < v[1]
    )


def _validate_holding(item):
    keys = {"protocol", "lower_torque_nm", "upper_torque_nm", "limits_rad", "continuous"}
    if (
        not isinstance(item, dict)
        or set(item) - keys
        or item.get("protocol") not in ("friction_hold", "release_adjust_lock")
        or type(item.get("continuous")) is not bool
        or not _limits(item.get("limits_rad"))
    ):
        raise ValueError("Expected a holding protocol, continuous flag and ordered limits_rad")
    lo = item.get("lower_torque_nm")
    hi = item.get("upper_torque_nm", lo)
    if not number(lo) or not number(hi) or not 0 <= lo <= hi:
        raise ValueError("Expected ordered nonnegative holding torque bounds in Nm")


# Domain evidence comes only from the frozen host. It is never taken from plan parameters.
SCALARS = {
    "allowable_strain",
    "pull_capacity_n",
    "service_pull_n",
    "service_shear_n",
    "friction",
    "wire_radius_mm",
    "release_stroke_mm",
    "service_torque_nm",
    "effective_radius_mm",
    "normal_force_n",
    "position_tolerance_deg",
    "measured_set_mm",
    "required_gap_mm",
}


def validate_evidence(contract, source=None):
    records = contract.get("joint_evidence", {})
    if not isinstance(records, dict):
        raise ValueError("joint_evidence must map joints to measurements")
    names = None if source is None else {j["name"] for j in source["joints"]}
    for name, row in records.items():
        if (
            not isinstance(name, str)
            or not name
            or (names is not None and name not in names)
            or not isinstance(row, dict)
            or set(row) - SCALARS - {"mesh_sha256", "specimen_id", "holding", "positions_deg"}
            or not isinstance(row.get("specimen_id"), str)
            or not row["specimen_id"].strip()
            or not isinstance(row.get("mesh_sha256"), str)
            or re.fullmatch("[0-9a-f]{64}", row["mesh_sha256"]) is None
        ):
            raise ValueError(f"Invalid host evidence for joint {name}")
        if "holding" in row:
            _validate_holding(row["holding"])
        for key in SCALARS & row.keys():
            if not number(row[key]) or row[key] < 0:
                raise ValueError(f"Expected nonnegative finite {key}")
        if "positions_deg" in row:
            angles = row["positions_deg"]
            if (
                not isinstance(angles, list)
                or not 1 <= len(angles) <= 512
                or not all(number(a) for a in angles)
            ):
                raise ValueError("Expected a nonempty, bounded list of angles in degrees")


def verified_evidence(meshes, contract, name):
    """Never silently apply a coupon or torque record to a different geometry."""
    if name not in contract.get("joint_evidence", {}) or not meshes:
        return {}
    return _verified_record(contract, name, mesh_digest(meshes))


def _verified_record(contract, name, digest):
    row = contract.get("joint_evidence", {}).get(name)
    if row is None or not digest:
        return {}
    validate_evidence({"joint_evidence": {name: row}})
    return row if row["mesh_sha256"] == digest else {}


def holding_evidence(evidence, demand_nm, protocol, limits=None):
    """Read only a geometry-verified host record. No interpolation between spot tests."""
    item = evidence.get("holding")
    unknown = dict(status="unknown", demand_nm=demand_nm)
    if not item or not evidence.get("specimen_id"):
        return dict(unknown, reason="No matching specimen holding bounds")
    _validate_holding(item)
    if not number(demand_nm) or demand_nm < 0 or not _limits(limits):
        return dict(unknown, reason="No finite rotary demand or scalar travel range")
    a, b = item["limits_rad"]
    if item["protocol"] != protocol or not item["continuous"] or a > limits[0] or b < limits[1]:
        return dict(unknown, reason="Protocol or continuous position coverage mismatch")
    lo, hi = item["lower_torque_nm"], item.get("upper_torque_nm")
    if lo >= demand_nm:
        status = "supported"
    elif hi is not None and hi < demand_nm:
        status = "fail"
    else:
        status = "unknown"
    return dict(
        status=status,
        demand_nm=demand_nm,
        lower_torque_nm=lo,
        upper_torque_nm=hi,
        margin_lower_nm=lo - demand_nm,
        protocol=protocol,
        specimen_id=evidence["specimen_id"],
        scope="Host torque bounds for this specimen and operating range only",
    )
