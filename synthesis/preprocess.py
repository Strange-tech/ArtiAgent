"""Conservative seam repair for prepared millimetre meshes, with original evidence."""

import hashlib
import json
import shutil
import tempfile
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree

from modeling.export import save
from verification.material import material_components, validate_volume_bound
from verification.solids import load_volume, solid

SEAM_MM = 0.003


def boundary(mesh):
    return mesh.edges_unique[np.bincount(mesh.edges_unique_inverse) == 1]


def stitch(mesh, tol=SEAM_MM):
    """Only snap nearby boundary vertices and split edges at matching T junctions."""
    v = mesh.vertices.copy()
    ids = np.unique(boundary(mesh))
    parents = np.arange(len(v))
    for a, b in sorted(cKDTree(v[ids]).query_pairs(tol)):
        x, y = parents[ids[a]], parents[ids[b]]
        if x != y:
            parents[parents == y] = x
    shift = float(np.linalg.norm(v - v[parents], axis=1).max())
    if shift > tol:
        raise ValueError("Chained weld exceeds displacement limit")
    m = trimesh.Trimesh(v, parents[mesh.faces], process=False)
    m.update_faces(m.nondegenerate_faces() & m.unique_faces())
    m.remove_unreferenced_vertices()
    splits = 0
    # A long boundary edge may face two shorter edges. Require both shorter
    # edges, so a nearby unrelated vertex cannot bridge an intentional opening.
    while len(boundary(m)):
        adj = {}
        for a, b in boundary(m):
            adj.setdefault(a, set()).add(b)
            adj.setdefault(b, set()).add(a)
        changed = False
        for a, b in boundary(m):
            p, q = m.vertices[[a, b]]
            for k in sorted(adj[a] & adj[b]):
                t = np.dot(m.vertices[k] - p, q - p) / np.dot(q - p, q - p)
                d = float(np.linalg.norm(m.vertices[k] - (p + t * (q - p))))
                if not 0 < t < 1 or d + shift > tol:
                    continue
                idx = np.flatnonzero(
                    np.any(m.faces == a, axis=1) & np.any(m.faces == b, axis=1)
                )[0]
                f = m.faces[idx]
                i = int(np.flatnonzero(f == a)[0])
                u, w, z = np.roll(f, -i)
                if w != b:
                    u, w, z = z, u, w
                m.faces = np.vstack(
                    (np.delete(m.faces, idx, axis=0), [u, k, z], [k, w, z])
                )
                shift += d
                splits += 1
                changed = True
                break
            if changed:
                break
        if not changed:
            break
    if not m.is_winding_consistent:
        trimesh.repair.fix_winding(m)
    if m.is_watertight and m.volume < 0:
        m.invert()
    if not m.is_volume:
        raise ValueError("Unresolved topology after bounded seam repair")
    material_components(solid(m))
    return m, dict(
        welded_vertices=int(np.sum(parents != np.arange(len(v)))),
        edge_splits=splits,
        displacement_bound_mm=shift,
        limit_mm=tol,
    )


def validate(path):
    mesh, _ = load_volume(path)
    validate_volume_bound(mesh)
    material_components(solid(mesh))
    return mesh


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def normalize(work):
    """Host only. Call on newly staged copies, never on an archived candidate."""
    work = Path(work)
    src = json.loads((work / "source.json").read_text())
    rows = []
    for link, info in src["links"].items():
        for visual in info["visuals"]:
            path = work / "inputs" / (visual["module"] + ".stl")
            original = work / "source_original" / path.name
            row = dict(
                link=link,
                module=visual["module"],
                input_sha256=sha(original if original.exists() else path),
            )
            try:
                m = validate(path)
                row["state"] = "valid"
                if original.exists():
                    prior = json.loads(original.with_suffix(".json").read_text())
                    if prior["output_sha256"] != sha(path) or prior[
                        "input_sha256"
                    ] != sha(original):
                        raise ValueError("Repair provenance mismatch")
                    row.update(prior)
                    visual.update(triangles=len(m.faces), bounds_mm=m.bounds.tolist())
            except (ValueError, RuntimeError) as exc:
                row["input_error"] = str(exc)
                try:
                    if original.exists():
                        raise ValueError("Changed repaired input")
                    raw = trimesh.load(path, force="mesh")
                    repaired, stats = stitch(raw)
                    with tempfile.TemporaryDirectory(dir=work) as tmp:
                        candidate = Path(tmp) / path.name
                        repaired.export(candidate)
                        m = validate(candidate)
                        original.parent.mkdir(exist_ok=True)
                        shutil.copyfile(path, original)
                        row.update(
                            state="repaired_review",
                            output_sha256=sha(candidate),
                            before_faces=len(raw.faces),
                            after_faces=len(m.faces),
                            bounds_delta_mm=(m.bounds - raw.bounds).tolist(),
                            **stats,
                        )
                        save(original.with_suffix(".json"), row)
                        candidate.replace(path)
                    visual.update(triangles=len(m.faces), bounds_mm=m.bounds.tolist())
                except (ValueError, RuntimeError, IndexError) as err:
                    row.update(state="invalid", reason=str(err))
            rows.append(row)
    if any(x["state"] == "repaired_review" for x in rows):
        save(work / "source.json", src)
    save(work / "source_quality.json", rows)
    return rows
