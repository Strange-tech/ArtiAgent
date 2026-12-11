"""Serialize host data and convert assembled millimetre meshes to URDF link frames."""

import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np


def save(path, data):
    Path(path).write_text(
        json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )


def write_urdf(root, meshes, joints):
    """Inverse of synthesis.source.prepare for rest frames with parallel axes."""
    from synthesis.source import UP
    from verification.explore import vec
    from verification.solids import unit

    def xyz(v):
        return " ".join(map(str, UP.T @ v))

    robot = ET.Element("robot", name="virtual")
    origins = {n: np.zeros(3) for n in meshes}
    for j in joints:
        if j["parent"] not in meshes or j["child"] not in meshes:
            raise ValueError("Unknown joint parent or child")
        origins[j["child"]] = vec(j["origin_mm"])

    for name, mesh in meshes.items():
        local = mesh.copy()
        local.vertices = (mesh.vertices - origins[name]) @ UP / 1000
        file = root / ("urdf-local_" + name + ".stl")
        local.export(file)
        link = ET.SubElement(robot, "link", name=name)
        for tag in ("visual", "collision"):
            geometry = ET.SubElement(ET.SubElement(link, tag), "geometry")
            ET.SubElement(geometry, "mesh", filename=file.name)

    for j in joints:
        joint = ET.SubElement(robot, "joint", name=j["name"], type=j["type"])
        for k in ("parent", "child"):
            ET.SubElement(joint, k, link=j[k])
        ET.SubElement(
            joint,
            "origin",
            xyz=xyz((origins[j["child"]] - origins[j["parent"]]) / 1000),
        )
        if j["type"] != "fixed":
            ET.SubElement(joint, "axis", xyz=xyz(unit(vec(j["axis"]))))
            if j["type"] != "continuous":
                scale = 0.001 if j["type"] == "prismatic" else 1.0
                lo, hi = j["limits"]
                ET.SubElement(
                    joint,
                    "limit",
                    lower=str(lo * scale),
                    upper=str(hi * scale),
                    effort="0",
                    velocity="0",
                )
    path = root / "model.urdf"
    ET.ElementTree(robot).write(path)
    return path
