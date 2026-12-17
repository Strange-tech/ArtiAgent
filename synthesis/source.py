"""Bake URDF rest transforms into millimetre, Z-up inputs for Blender."""

import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

from modeling.export import save
from .dof import chart, read_spec

ROOT = Path(__file__).resolve().parents[1]
UP = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], dtype=float)


def vector(node, key, default="0 0 0"):
    v = np.array(list(map(float, node.get(key, default).split())))
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError(f"Invalid {key}")
    return v


def origin(node):
    el = node.find("origin")
    if el is None:
        return np.eye(4)
    t = trimesh.transformations.euler_matrix(*vector(el, "rpy"), axes="sxyz")
    t[:3, 3] = vector(el, "xyz")
    return t


def visual_mesh(visual, root):
    geometry = visual.find("geometry")
    if geometry is None or len(geometry) != 1:
        raise ValueError("Expected one visual geometry")
    spec = geometry[0]
    if spec.tag == "mesh":
        path = root / spec.attrib["filename"]
        mesh = trimesh.load(
            path,
            force="mesh",
            **({"skip_materials": True} if path.suffix.lower() == ".obj" else {}),
        )
        return mesh.apply_scale(vector(spec, "scale", "1 1 1"))
    if spec.tag == "box":
        size = vector(spec, "size")
        if np.all(size > 0):
            return trimesh.creation.box(extents=size)
    if spec.tag in ("sphere", "cylinder"):
        r = float(spec.attrib["radius"])
        if 0 < r < np.inf:
            if spec.tag == "sphere":
                return trimesh.creation.icosphere(subdivisions=3, radius=r)
            length = float(spec.attrib["length"])
            if 0 < length < np.inf:
                return trimesh.creation.cylinder(radius=r, height=length, sections=128)
    raise ValueError(f"Invalid or unsupported visual geometry: {spec.tag}")


def prepare(urdf, workspace, *, motion_spec=None):
    urdf, work = Path(urdf).resolve(), Path(workspace)
    robot = ET.parse(urdf).getroot()
    links = {link.attrib["name"]: link for link in robot.findall("link")}
    pending = list(robot.findall("joint"))
    if motion_spec is None and robot.get("artiagent_motion_spec"):
        if robot.get("artiagent_motion_spec") != "motion.json":
            raise ValueError("Unexpected URDF motion reference. Supply --motion-spec explicitly.")
        motion_spec = urdf.with_name("motion.json")
    motions = read_spec(motion_spec, pending)
    roots = set(links) - {j.find("child").attrib["link"] for j in pending}
    if len(roots) != 1:
        raise ValueError("Expected one URDF root")
    poses = {roots.pop(): np.eye(4)}
    joints = []
    while pending:
        j = next((x for x in pending if x.find("parent").get("link") in poses), None)
        if j is None:
            raise ValueError("Disconnected or cyclic URDF")
        pending.remove(j)
        parent, child = [j.find(k).get("link") for k in ("parent", "child")]
        if child not in links or child in poses:
            raise ValueError("Invalid URDF child")
        t = poses[child] = poses[parent] @ origin(j)
        kind = j.attrib["type"]
        axis_node = j.find("axis")
        axis = (
            vector(axis_node, "xyz", "1 0 0")
            if axis_node is not None
            else np.array([1.0, 0.0, 0.0])
        )
        if not np.linalg.norm(axis):
            raise ValueError("Zero joint axis")
        name = j.attrib["name"]
        if name in motions:
            motion = chart(motions[name], kind, axis if axis_node is not None else None,
                           UP @ t[:3, :3], (1000 * UP @ t[:3, 3]).tolist())
            joints.append(dict(name=name, parent=parent, child=child, **motion))
            continue
        if kind not in ("fixed", "revolute", "continuous", "prismatic"):
            raise ValueError(f"Unsupported joint {kind} without a bounded --motion-spec")
        limits = [0, 0]
        if kind == "continuous":
            limits = [-np.pi, np.pi]
        elif kind != "fixed":
            scale = 1000 if kind == "prismatic" else 1
            limits = [
                scale * float(j.find("limit").attrib[k]) for k in ("lower", "upper")
            ]
            if not np.isfinite(limits).all() or limits[0] > limits[1]:
                raise ValueError("Invalid joint limits")
        joints.append(
            dict(
                name=j.attrib["name"],
                parent=parent,
                child=child,
                type=kind,
                origin_mm=(1000 * UP @ t[:3, 3]).tolist(),
                axis=(UP @ t[:3, :3] @ axis / np.linalg.norm(axis)).tolist(),
                limits=limits,
            )
        )
    inputs = work / "inputs"
    inputs.mkdir(parents=True, exist_ok=True)
    parts, info = {}, {}
    digest = hashlib.sha256(urdf.read_bytes())
    if motions:
        digest.update(json.dumps(motions, sort_keys=True, allow_nan=False).encode())
    for link in links.values():
        for spec in link.findall("visual/geometry/mesh"):
            digest.update(
                hashlib.sha256(
                    (urdf.parent / spec.attrib["filename"]).read_bytes()
                ).digest()
            )
    meta_path = work / "source.json"
    if (
        meta_path.exists()
        and json.loads(meta_path.read_text())["digest"] != digest.hexdigest()
    ):
        raise ValueError("Inputs changed. Use a fresh --work directory.")
    for i, (name, link) in enumerate(links.items()):
        visuals = []
        for k, visual in enumerate(link.findall("visual")):
            mesh = visual_mesh(visual, urdf.parent)
            mesh.apply_transform(poses[name] @ origin(visual))
            mesh.vertices = (mesh.vertices @ UP.T) * 1000
            key = f"body_{i}_{k}"
            filename = inputs / (key + ".stl")
            if not (work / "source_original" / filename.name).exists():
                mesh.export(filename)
            visuals.append(
                dict(
                    module=key,
                    name=visual.get("name"),
                    triangles=len(mesh.faces),
                    bounds_mm=mesh.bounds.tolist(),
                )
            )
        if not visuals:
            raise ValueError(f"{name}: missing visual geometry")
        key = f"body_{i}"
        info[name] = dict(module=key, visuals=visuals)
        parts[key] = name
    meta = dict(source=str(urdf), digest=digest.hexdigest(), links=info, joints=joints)
    save(meta_path, meta)
    design = work / "design.py"
    if not design.exists():
        groups = {
            link["module"]: [v["module"] for v in link["visuals"]]
            for link in info.values()
        }
        design.write_text(
            "VISUALS = " + repr(groups) + "\n" + SOURCE_BUILD, encoding="utf-8", newline="\n"
        )
    if not (work / "plan.json").exists():
        save(
            work / "plan.json",
            dict(
                parts=parts,
                interfaces=[],
                assembly=[],
                process=dict(
                    method="FDM", material="unspecified polymer", external_hardware=[]
                ),
            ),
        )
    from .preprocess import normalize

    normalize(work)
    return json.loads(meta_path.read_text())


# Ordinary editable source for the isolated Blender worker. Asset names are
# host-generated identifiers. Multiple visuals in one link need a solid union.
SOURCE_BUILD = """
import bpy

def build(part):
    names = VISUALS[part]
    body = asset(names[0])
    for name in names[1:]:
        other = asset(name)
        modifier = body.modifiers.new("Merge visual", "BOOLEAN")
        modifier.operation = "UNION"
        modifier.solver = "EXACT"
        modifier.object = other
        bpy.context.view_layer.objects.active = body
        body.select_set(True)
        if "FINISHED" not in bpy.ops.object.modifier_apply(modifier=modifier.name):
            raise ValueError("Could not merge source visuals")
        bpy.data.objects.remove(other, do_unlink=True)
    return body
"""
