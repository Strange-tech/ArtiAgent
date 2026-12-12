"""Optional sensitivity test on a seated assembly. Never a proof of strength.

Split a screw inside its own shank for a single axial elastic degree of freedom.
No constraint joins any two manufactured parts. Both reaction faces, thread
flanks and all lateral contacts have to carry the loads through mesh contact.
"""
import json
import math
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import trimesh

from modeling.export import save
from ..solids import solid, unit
from .free import describe


def _split(mesh, axis):
    # Cut 0.5 mm into the shank past the largest forward-facing planar annulus.
    areas = {}
    for i in np.flatnonzero((mesh.face_normals @ axis) > 1 - 1e-8):
        d = round(float(mesh.triangles_center[i] @ axis), 4)
        areas[d] = areas.get(d, 0.) + mesh.area_faces[i]
    if not areas:
        raise ValueError("No planar screw head")
    at = max(areas, key=areas.get)
    if at >= (mesh.vertices @ axis).max() - 1:
        raise ValueError("Ambiguous shank cut")
    result = []
    for side in solid(mesh).split_by_plane(axis, at + .5):
        fragment = side.to_mesh64()
        body = trimesh.Trimesh(np.asarray(fragment.vert_properties[:, :3]),
                               np.asarray(fragment.tri_verts))
        if not body.is_volume or body.body_count != 1:
            raise ValueError("Shank cut must produce two closed bodies")
        result.append(body)
    if abs(sum(p.volume for p in result)-mesh.volume) > mesh.volume * 1e-5:
        raise ValueError("Material changed during split")
    return result


def prepare(meshes, plan, source, operation, fine):
    spec, _ = describe(meshes, plan, source, fine)
    steps = {s["part"]:s for s in plan["assembly"]}
    measured = {x["joint"]:x for x in operation.get("joints", [])}
    offsets, connections, springs = {spec["fixture"]:np.zeros(3)}, [], {}
    bodies = dict(meshes)
    for target in spec["targets"]:
        item = measured.get(target["name"], {})
        geo = item.get("geometry", {})
        if geo.get("status") != "measured" or len(geo["stack"]) != 3:
            raise ValueError("Requires measured direct screw stacks on every joint")
        name, moving, receiver = geo["stack"]
        domain = {target["parent"], target["child"]}
        if (domain != {moving, receiver} or name in springs or
                set(target["monitors"]) - set(meshes)):
            raise ValueError("Unsupported clamp ownership")
        step = steps[name]
        g = step["thread"]
        axis = unit(step["insert"])
        connections.append((moving, receiver, axis * geo["faces"][-1]["gap_mm"]))
        head = "elastic_head_" + str(len(springs))
        if head in bodies:
            raise ValueError("Name collision")
        bodies[name], bodies[head] = _split(bodies[name], axis)
        # Use clear side of the angular contact bracket. This avoids
        # introducing an arbitrary numerical interference as a preload.
        lead = float(g["lead_mm"])
        angle = geo["face_gap_mm"]*360/lead+geo["seating"]["receiver_contact_bracket_deg"][0]
        springs[name] = dict(head=head, axis=axis.tolist(), origin=g["origin_mm"],
                             receiver=receiver, moving=moving,
                             hand=1 if g["hand"]=="right" else -1,
                             lead=lead, angle=angle, advance=geo["face_gap_mm"])
    for _ in connections:
        for a,b,t in connections:
            if a in offsets:
                offsets[b] = offsets[a]-t
            elif b in offsets:
                offsets[a] = offsets[b]+t
    if (set(meshes) != set(offsets) | set(springs)
            or any(abs(offsets[a]-offsets[b]-t).max()>1e-6 for a,b,t in connections)):
        raise ValueError("Inconsistent or unsupported coupled axial closure")
    spec.update(springs=springs, shifts={n:x.tolist() for n,x in offsets.items()})
    # Keep samples in material coordinates so paired probes share the same points.
    buf = {}
    for idx, (name, mesh) in enumerate(bodies.items()):
        center = mesh.center_mass
        density = spec["density_kg_m3"]
        samples = trimesh.sample.sample_surface(mesh,6500 if fine else 2500,seed=710+idx)[0]
        spec["bodies"][name] = dict(mass_kg=float(mesh.volume*density*1e-9),
            inertia=(mesh.moment_inertia*density*1e-15).tolist(), com_mm=center.tolist(),
            radius_mm=float(np.linalg.norm(mesh.vertices-center,axis=1).max()))
        buf[f"v{idx}"] = mesh.vertices-center
        buf[f"f{idx}"] = mesh.faces
        buf[f"p{idx}"] = np.vstack((mesh.vertices,samples))-center
    return spec, buf


def screen(meshes, plan, source, operation, out, *, fine=False, duration_s=.06,
           stiffness_n_mm=500., compressions_mm=(0.,.01,.05)):
    if not operation.get("joints"):
        raise ValueError("No measured clamp geometry. Run a design with declared operating protocols.")
    spec, samples = prepare(meshes, plan, source, operation, fine)
    if not (0 < duration_s <= .5 and 0 < stiffness_n_mm <= 1000.
            and 1 <= len(compressions_mm) <= 8 and all(0 <= d <= .1 for d in compressions_mm)):
        raise ValueError("Invalid load screen inputs")
    # Resolve the fastest internal mode. A fixed 40 us step can destabilize
    # small screws even when the same contact settings work on a larger part.
    # Keep the original penetration guard and halve the step again for fine.
    step = 0.00004
    for name, item in spec["springs"].items():
        m1, m2 = [spec["bodies"][x]["mass_kg"] for x in (name, item["head"])]
        reduced_mass = m1*m2/(m1+m2)
        step = min(step, math.sqrt(reduced_mass/(1000*stiffness_n_mm)))
    if step <= 0 or not math.isfinite(step):
        raise ValueError("Invalid time step for screw elasticity")
    step = duration_s / max(1, math.ceil(duration_s/step-1e-10))
    spec.update(dt_s=step/2 if fine else step, duration_s=duration_s,
                compressions_mm=list(compressions_mm), stiffness_n_mm=stiffness_n_mm)
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    save(out / "inputs.json", spec)
    np.savez(out / "mesh_samples.npz", **samples)
    sibling = Path(sys.executable).resolve().parents[2] / "mujoco/bin/python"
    python = os.environ.get("ARTIAGENT_MUJOCO_PYTHON") or (
        str(sibling) if sibling.is_file() else sys.executable)
    result = subprocess.run([python, "-I", str(Path(__file__).with_name("loaded_trial.py")), str(out)],
                            text=True, capture_output=True, timeout=1200)
    (out/"worker.log").write_text(result.stdout+result.stderr)
    if result.returncode:
        raise RuntimeError(result.stderr[-900:])
    return json.loads((out/"trials.json").read_text())
