"""Read-only C2 diagnosis of remaining stock in a rejected assembly-frame STL."""

from pathlib import Path

import manifold3d as md
import numpy as np
import trimesh

from modeling.sandbox import IDENT

from .material import material_components, validate_volume_bound
from .solids import load_volume, solid


def _source(work, part, plan, source):
    if work is None:
        raise ValueError("Original workspace revision unavailable or changed")
    owners = plan["parts"]
    owner = owners[part]
    hardware = {p["part"] for p in plan.get("pins", [])}
    hardware.update(s["part"] for s in plan.get("assembly", []) if "thread" in s)
    if part in hardware:
        raise ValueError("The part is declared separate hardware")
    if {n for n, link in owners.items() if link == owner} - hardware != {part}:
        raise ValueError("Multiple possible main parts share this source link")
    links = [owner] + [n for n, p in plan.get("fused", {}).items() if p == part]
    before = md.Manifold()
    for link in links:
        visuals = source["links"][link]["visuals"]
        if not visuals:
            raise ValueError("Missing original link geometry")
        for visual in visuals:
            name = visual["module"]
            if not IDENT.fullmatch(name):
                raise ValueError("Invalid source module")
            mesh = load_volume(Path(work) / "inputs" / (name + ".stl"))[0]
            validate_volume_bound(mesh)
            body = solid(mesh)
            material_components(body)
            before = before + body
    if before.status() != md.Error.NoError or before.is_empty() or before.volume() <= 0:
        raise ValueError("Cannot measure original material")
    return before


def _remnants(mesh, row):
    # Split on manifold face adjacency. Never fill holes, delete duplicated
    # faces from a solid, flip a shell, or re-export diagnostic geometry.
    groups = trimesh.graph.connected_components(
        mesh.face_adjacency, nodes=np.arange(len(mesh.faces)), min_len=1
    )
    row["component_count"] = len(groups)
    if len(groups) > 256:
        raise ValueError("Too many fragments to resolve shell nesting")
    shells = []
    unresolved = 0
    for indices in groups:
        if len(indices) < 4:
            # A paired zero-thickness sheet cannot carry any material.
            if len(indices) != 2 or not np.array_equal(
                *np.sort(mesh.faces[indices], axis=1)
            ):
                unresolved += len(indices)
            continue
        shell = mesh.submesh([indices], append=True, repair=False)
        if shell.is_watertight and shell.is_winding_consistent and shell.volume != 0:
            shells.append(shell)
        else:
            unresolved += len(indices)
    row["unresolved_faces"] = unresolved
    row["excluded_faces"] = len(mesh.faces) - sum(len(s.faces) for s in shells)
    if not shells:
        row["valid_solids"] = 0
        raise ValueError("No closed, consistently oriented material remains")
    # Keep inward shells with their owners so cavities stay empty.
    combined = trimesh.util.concatenate(shells)
    validate_volume_bound(combined)
    body = solid(combined)
    parts = material_components(body)
    largest = max(parts, key=lambda p: p["signed_volume_mm3"])
    bounds = np.asarray(largest["bounds_mm"]).reshape(2, 3)
    row.update(
        valid_solids=len(parts),
        solid_span_mm=float(np.max(bounds[1] - bounds[0])),
        largest_solid_bounds_mm=bounds.tolist(),
        largest_solid_volume_mm3=float(largest["signed_volume_mm3"]),
    )
    return body


def _radial_envelope(body, owner, source):
    """Distance evidence only. Do not label remnants as shafts from names."""
    joints = [
        j
        for j in source.get("joints", [])
        if j.get("type") in ("continuous", "revolute")
        and owner in (j.get("parent"), j.get("child"))
    ]
    if len(joints) != 1:
        return None
    joint = joints[0]
    axis = np.asarray(joint.get("axis"), float)
    origin = np.asarray(joint.get("origin_mm"), float)
    if (
        axis.shape != (3,)
        or origin.shape != (3,)
        or not np.isfinite([origin, axis]).all()
        or not np.linalg.norm(axis)
    ):
        return None
    offset = body.to_mesh64().vert_properties[:, :3] - origin
    radii = np.linalg.norm(np.cross(offset, axis / np.linalg.norm(axis)), axis=1)
    return dict(joint=joint.get("name", "rotation"), radius_mm=float(radii.max()))


def diagnose(work, part, plan, source, mesh):
    """Compare closed remnants to the original solid. Never certify a rejected STL."""
    row = dict(
        source_span_mm=None,
        solid_span_mm=None,
        largest_solid_bounds_mm=None,
        retained_fraction=None,
        valid_solids=None,
        duplicate_faces=int((~mesh.unique_faces()).sum()),
        suggestion="Check Boolean operand order, coplanar faces and whether joined bodies share actual volume.",
    )
    notes, issues = [], []
    before = None
    try:
        before = _source(work, part, plan, source)
        bounds = np.array(before.bounding_box()).reshape(2, 3)
        row["source_span_mm"] = float(np.max(bounds[1] - bounds[0]))
        notes.append(f"Original span {row['source_span_mm']:.5g} mm")
    except (ValueError, RuntimeError, KeyError, OSError, TypeError) as exc:
        issues.append(str(exc))
    try:
        after = _remnants(mesh, row)
        notes.append(f"Largest closed solid span {row['solid_span_mm']:.5g} mm")
        if row["unresolved_faces"]:
            raise ValueError(
                "Open or inconsistent fragments prevent reliable volume comparison"
            )
        if before is not None:
            cut = before ^ after
            retained = cut.volume() / before.volume()
            if cut.status() != md.Error.NoError or not 0 <= retained <= 1 + 1e-8:
                raise ValueError("Unreliable solid intersection")
            row["retained_fraction"] = min(1.0, float(retained))
            if retained == 0:
                notes.append("No original material remains in the closed solids")
                axis = _radial_envelope(after, plan["parts"][part], source)
                if axis:
                    row["axis_envelope"] = axis
                    notes.append(
                        f"The remnant lies within {axis['radius_mm']:.5g} mm of the {axis['joint']} axis"
                    )
                row["suggestion"] = (
                    "Recover the original body before retrying. " + row["suggestion"]
                )
            else:
                notes.append(
                    f"Closed solids retain {retained:.4%} of the original material"
                )
    except (ValueError, RuntimeError, IndexError, TypeError) as exc:
        issues.append(str(exc))
    if row["duplicate_faces"]:
        notes.append(f"{row['duplicate_faces']} duplicate triangles")
    if issues:
        row["reason"] = ". ".join(issues)
    row["message"] = f"Part {part}. " + ". ".join(notes + issues) + "."
    return row
