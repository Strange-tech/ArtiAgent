"""Bounded motion charts shared by source preparation and geometric verification."""

import json
from pathlib import Path

import numpy as np

# Ordered coordinates. Positive angles obey the right hand rule.
MULTI = {
    "universal": ("rad", "rad"),
    "spherical": ("rad", "rad", "rad"),
    "cylindrical": ("mm", "rad"),
    "planar": ("mm", "mm", "rad"),
}


def read_spec(value, joints):
    if value is None:
        return {}
    if isinstance(value, (str, Path)):
        value = json.loads(Path(value).read_bytes())
    names = [j.attrib["name"] for j in joints]
    if len(set(names)) != len(names):
        raise ValueError("Ambiguous URDF joint names")
    if not isinstance(value, dict) or set(value) - set(names):
        raise ValueError("Expected a motion specification keyed by existing URDF joint names")
    return value


def _array(value, shape, label):
    array = np.asarray(value, dtype=object)
    if array.shape != shape or any(type(x) not in (float, int) for x in array.flat):
        raise ValueError(f"Expected {label} of shape {shape} and numeric entries")
    array = array.astype(float)
    if not np.isfinite(array).all():
        raise ValueError(f"Nonfinite {label}")
    return array


def validate_chart(joint):
    """Reject underdetermined, skewed and degenerate descriptions at the host boundary."""
    kind = joint["type"]
    units = list(MULTI[kind])
    if joint.get("coordinate_units") != units:
        raise ValueError(f"{kind} requires coordinate units {units}")
    n = len(units)
    bounds = _array(joint.get("limits"), (n, 2), "limits")
    if np.any(bounds[:, 0] > 0) or np.any(bounds[:, 1] < 0) or np.any(bounds[:, 1] <= bounds[:, 0]):
        raise ValueError("Every motion interval must be nonempty and include zero")
    directions = _array(joint.get("axes"), (n, 3), "axes")
    expected = np.ones((2, 2)) if kind == "cylindrical" else np.eye(n)
    if not np.allclose(directions @ directions.T, expected, atol=1e-9, rtol=0):
        raise ValueError("Use orthogonal unit axes, or identical unit axes for cylindrical motion")
    if n == 3 and np.linalg.det(directions) < 0:
        raise ValueError("Expected a right-handed basis")
    _array(joint.get("origin_mm"), (3,), "joint origin")
    return directions, bounds


def chart(spec, urdf_type, axis, frame, pivot):
    """Map authored joint-local axes to the world frame used by Blender and C2."""
    if not isinstance(spec, dict) or set(spec) - {"type", "axes", "limits"}:
        raise ValueError("Expected type, limits and optional axes for each motion")
    kind = spec.get("type")
    if not isinstance(kind, str) or kind not in MULTI:
        raise ValueError(f"Expected a bounded chart of type {sorted(MULTI)}")
    if urdf_type not in ("fixed", "floating", kind):
        raise ValueError(f"Cannot replace URDF {urdf_type} with {kind}")
    units = list(MULTI[kind])
    if "axes" in spec:
        axes = _array(spec["axes"], (len(units), 3), "axes")
    elif kind in ("planar", "cylindrical"):
        z = np.array([0.0, 0.0, 1.0]) if axis is None else axis / np.linalg.norm(axis)
        x = np.eye(3)[np.argmin(abs(z))]
        x -= z * np.dot(z, x)
        x /= np.linalg.norm(x)
        axes = np.array([z, z] if kind == "cylindrical" else [x, np.cross(z, x), z])
    else:
        axes = np.eye(3)[: len(units)]
    if (
        axis is not None
        and urdf_type in ("planar", "cylindrical")
        and not np.allclose(axes[-1], axis / np.linalg.norm(axis), atol=1e-9, rtol=0)
    ):
        raise ValueError("Coordinate basis conflicts with the declared URDF axis")
    world = axes @ frame.T
    row = dict(
        type=kind,
        coordinate_units=units,
        axes=world.tolist(),
        limits=spec.get("limits"),
        origin_mm=pivot,
        axis=world[-1].tolist(),
    )
    validate_chart(row)
    return row


def screen_chart(data, *, translation_mm, rotation_deg):
    """Probe twists complementary to the requested span at rest, in the measured frame."""
    from itertools import product

    from verification.dof import samples, transform
    from verification.path_probe import sweep
    from verification.solids import SurfaceDistances

    from .existing_constraints import partition
    from .local_geometry import checked

    joint = data.joint
    axes, _ = validate_chart(joint)
    moving, fixed = partition(data)
    pairs = list(product(moving, fixed))
    result = dict(
        **data.metadata(),
        state="unknown",
        moving=moving,
        stationary=fixed,
        probes=[],
        needs=[],
        target_obstructions=[],
        untested_or_unknown=[],
        scope="Required poses sampled at rest, corners and axis extrema. Additional probes "
        "sweep translations and rotations orthogonal to the requested tangent space at rest. "
        "Their lengths are probe scales. They are not acceptance limits.",
    )
    if data.invalid_links or not pairs:
        return dict(result, reason="Missing or invalid source geometry")
    frame = data.local_to_world
    inverse = np.linalg.inv(frame)
    requested = samples(joint)
    result["target_samples"] = len(requested)
    for q in requested:
        local = inverse @ transform(joint, q) @ frame
        for a, b in pairs:
            cut = checked(checked(data.bodies[a].transform(local[:3])) ^ data.bodies[b])
            if cut.volume() > 1e-7:
                result["target_obstructions"].append(
                    dict(
                        parts=[a, b],
                        coordinates=q,
                        overlap_mm3=float(cut.volume()),
                        local_bounds_mm=np.reshape(cut.bounding_box(), (2, 3)).tolist(),
                    )
                )
                break
        if not any(q) and result["target_obstructions"]:
            return dict(result, reason="Resolve rest intersection before probing constraints")
    distances = SurfaceDistances()
    # Complete the orthogonal basis separately for linear and angular motion.
    for unit, scale, field, kind in (
        ("mm", translation_mm, "translation_mm", "translation"),
        ("rad", rotation_deg, "rotation_deg", "rotation"),
    ):
        targets = axes[np.asarray(joint["coordinate_units"]) == unit] @ frame[:3, :3]
        normals = np.linalg.svd(targets, full_matrices=True)[2][len(targets) :]
        for k, normal in enumerate(normals):
            for sign in (-1, 1):
                name = f"{kind}_{k}_{sign:+d}"
                path = dict(
                    id=name,
                    role="off_target",
                    translation_mm=[0.0, 0.0, 0.0],
                    rotation_deg=[0.0, 0.0, 0.0],
                )
                path[field] = (sign * scale * normal).tolist()
                probe = sweep(data.bodies, pairs, distances, path, budget=128)
                result["probes"].append(probe)
                if probe["state"] == "clear":
                    result["needs"].append(
                        dict(
                            kind=kind + "_restraint",
                            directions=[(sign * normal).tolist()],
                            evidence=[name],
                        )
                    )
                if probe["state"] == "unknown":
                    result["untested_or_unknown"].append(name)
    return dict(result, state="screened")


def guide(row, data, radius, wall, gap):
    """Use local stock and clear approaches to inform, never certify, C1 layouts."""
    from .available_space import corridors
    from .joint_catalog import FAMILIES

    j = data.joint
    row["travel"] = dict(
        mode="multi_dof",
        required=j["limits"],
        axes_world=j["axes"],
        coordinate_units=j["coordinate_units"],
        composition="intrinsic",
    )
    row["motion"] = screen_chart(data, translation_mm=1.0, rotation_deg=3.0)
    probes = corridors(data, radius_mm=radius, probe_radius_mm=wall / 2 + float(gap[0]))
    row["placement"] = dict(
        sites=[], probe_radius_mm=probes["probe_radius_mm"], corridors=probes["corridors"]
    )
    advice = {
        "spherical": "Retain the ball while clearing the stem at simultaneous tilt and spin.",
        "universal": "Keep both pivot axes intersecting. Give the cross its own intermediate motion.",
        "cylindrical": "Keep a circular guide engaged during the whole stroke and preserve axial spin.",
        "planar": "Use parallel retention faces and clear the in-plane footprint at all angles.",
    }
    row["guidance"] = dict(
        condition=advice[j["type"]],
        families=[n for n, f in FAMILIES.items() if f["target"] == j["type"]],
        editable_stock_mm3={
            k: row["material"].get(k, {}).get("editable_stock_mm3")
            for k in (j["parent"], j["child"])
        },
        clear_approach_mm={k: r["clear_length_mm"] for k, r in probes["corridors"].items()},
        verified=False,
    )
    row["state"] = (
        "target_obstructed" if row["motion"]["target_obstructions"] else row["motion"]["state"]
    )
    return row
