"""Import only URDF visual geometry from local Articraft archives."""

import hashlib
import json
import tarfile
import xml.etree.ElementTree as ET
from pathlib import PurePosixPath

import manifold3d as md
import trimesh

from synthesis.source import prepare
from modeling.export import save

from ..solids import load_volume, solid
from .sliding import box_bounds


def relative(name):
    p = PurePosixPath(name)
    if p.is_absolute() or ".." in p.parts or not p.parts:
        raise ValueError(f"Unsafe archive path {name}")
    return p


def unpack(archive, target):
    with tarfile.open(archive, "r:gz") as tar:
        files = {}
        for member in tar:
            path = relative(member.name)
            if member.isdir():
                continue
            if not member.isfile() or path in files:
                raise ValueError(f"Unsupported archive member {path}")
            files[path] = member
        models = [p for p in files if p.name == "model.urdf"]
        if len(models) != 1 or files[models[0]].size > 16_000_000:
            raise ValueError("Expected one model.urdf")
        model = models[0]
        robot = ET.fromstring(tar.extractfile(files[model]).read())
        paths = {model}
        for spec in robot.findall("link/visual/geometry/mesh"):
            p = relative(spec.attrib["filename"])
            if p.suffix.lower() != ".obj":
                raise ValueError("Only local OBJ references supported")
            paths.add(model.parent / p)
        if sum(files[p].size for p in paths) > 512_000_000:
            raise ValueError("Model too large")
        target.mkdir(parents=True, exist_ok=False)
        for p in sorted(paths):
            dest = target / p
            dest.parent.mkdir(parents=True, exist_ok=True)
            with dest.open("xb") as f:
                f.write(tar.extractfile(files[p]).read())
        return target / model


def prepared_hash(work):
    h = hashlib.sha256()
    for path in [work / "source.json", *sorted((work / "inputs").glob("*.stl"))]:
        h.update(path.name.encode())
        h.update(hashlib.sha256(path.read_bytes()).digest())
    return h.hexdigest()


def import_asset(archive, folder):
    archive_hash = hashlib.sha256(archive.read_bytes()).hexdigest()
    stamp = folder / "import.json"
    if stamp.exists():
        if json.loads(stamp.read_text())["sha256"] != archive_hash:
            raise ValueError("Archive changed, choose a fresh output directory")
        if json.loads(stamp.read_text()).get("prepared_sha256") != prepared_hash(
            folder / "prepared"
        ):
            raise ValueError(
                "Prepared geometry changed or lacks a fingerprint. Choose a fresh output directory."
            )
        return json.loads((folder / "prepared/source.json").read_text())
    path = unpack(archive, folder / "raw")
    source = prepare(path, folder / "prepared")
    save(
        stamp,
        dict(
            archive=str(archive),
            sha256=archive_hash,
            prepared_sha256=prepared_hash(folder / "prepared"),
        ),
    )
    return source


def link_meshes(work, source):
    meshes, errors = {}, {}
    for name, info in source["links"].items():
        try:
            bodies, boxes = [], []
            for visual in info["visuals"]:
                m, _ = load_volume(work / "inputs" / (visual["module"] + ".stl"))
                bodies.append(solid(m))
                boxes.append(box_bounds(m))
            u = md.Manifold.batch_boolean(bodies, md.OpType.Add)
            if u.status() != md.Error.NoError or u.is_empty():
                raise ValueError(f"Link union failed: {u.status()}")
            buf = u.to_mesh64()
            m = trimesh.Trimesh(
                buf.vert_properties[:, :3], buf.tri_verts, process=False
            )
            if not m.is_volume:
                raise ValueError("Link union has invalid volume")
            if all(boxes):
                m.metadata["source_boxes_mm"] = boxes
            meshes[name] = m
        except (ValueError, RuntimeError) as exc:
            errors[name] = str(exc)
    return meshes, errors
