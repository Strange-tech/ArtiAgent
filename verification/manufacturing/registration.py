"""Register assembled prints to the sliced 3MF. No alignment inferred from paths."""

import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree

from ..solids import load_volume, solid


def _matrix(node):
    if "transform" not in node.attrib:
        return np.eye(4)
    values = np.fromstring(node.attrib["transform"], sep=" ").reshape(4, 3)
    m = np.eye(4)
    m[:3] = values.T
    return m


def _embedded(path):
    """Bambu exports one or more transformed components per build item."""
    with zipfile.ZipFile(path) as z:
        root = ET.fromstring(z.read("3D/3dmodel.model"))
        if root.get("unit", "millimeter") != "millimeter":
            raise ValueError("Unsupported 3MF unit")
        objects = {o.get("id"): o for o in root.findall(".//{*}object")}
        for item in root.findall(".//{*}item"):
            vertices = []
            for component in objects[item.get("objectid")].findall(".//{*}component"):
                address = next(
                    (v for k, v in component.attrib.items() if k.endswith("}path")), ""
                )
                if not address:
                    raise ValueError("Missing external component in sliced 3MF")
                model = ET.fromstring(z.read(address.lstrip("/")))
                obj = next(
                    (
                        o
                        for o in model.findall(".//{*}object")
                        if o.get("id") == component.get("objectid")
                    ),
                    None,
                )
                if obj is None:
                    raise ValueError("Missing sliced object")
                xyz = [
                    [float(point.get(a)) for a in "xyz"]
                    for point in obj.findall(".//{*}vertex")
                ]
                vertices.append(
                    trimesh.transform_points(xyz, _matrix(item) @ _matrix(component))
                )
            if not vertices:
                raise ValueError("No embedded model for toolpath registration")
            yield np.vstack(vertices)


def plate_parts(build, items, path):
    """Reproduce the common print-unit pose, including optional 90 degree bed yaw."""
    embedded = list(_embedded(path))
    parts = {}
    for item in items:
        yaw = item["yaw_deg"]
        if yaw not in (0, 90):
            raise ValueError("Unexpected bed yaw")
        members = item.get("members", [item["part"]])
        if not members or any(Path(n).name != n or n in parts for n in members):
            raise ValueError("Invalid plate membership")
        meshes = [load_volume(build / (n + ".stl"))[0] for n in members]
        transform = trimesh.transformations.euler_matrix(
            *np.deg2rad(item["rotation_xyz_deg"]), axes="sxyz"
        )
        if yaw:
            transform = (
                trimesh.transformations.rotation_matrix(np.pi / 2, (0, 0, 1))
                @ transform
            )
        xyz = np.vstack([m.vertices for m in meshes]) @ transform[:3, :3].T
        transform[:3, 3] = np.r_[item["xy_mm"], 0.0] - xyz.min(0)
        xyz += transform[:3, 3]
        # Match by geometry, independent of item order. Both directions reject stale geometry.
        for i, actual in enumerate(embedded):
            if not np.allclose(
                [xyz.min(0), xyz.max(0)],
                [actual.min(0), actual.max(0)],
                atol=0.002,
                rtol=0,
            ):
                continue
            if all(
                cKDTree(a).query(b)[0].max() <= 0.002
                for a, b in ((xyz, actual), (actual, xyz))
            ):
                embedded.pop(i)
                break
        else:
            raise ValueError(f"Embedded mesh or placement differs from {item['part']}")
        for name, mesh in zip(members, meshes):
            parts[name] = (
                solid(mesh.apply_transform(transform)),
                transform,
                item["part"],
            )
    if embedded or not parts:
        raise ValueError("Unmatched plate inventory")
    return parts
