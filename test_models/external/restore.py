"""Build local virtual inputs from the exact original archives, without network access."""
import argparse
import hashlib
import json
from pathlib import Path, PurePosixPath
import sys
import tarfile
import tempfile


HERE = Path(__file__).resolve().parent
DATA = json.loads((HERE / "manifest.json").read_text(encoding="utf-8"))
REMOVE = {
    "BM01": ({"hinge_pin"}, ("knuckle", "stop_bar", "stop_tab")),
    "BM45": (set(), ("hinge_", "top_hinge_strap")),
    "BM47": ({"desk"}, ()),
    "BM49": (set(), ("arm_knuckle", "hinge_lug", "hinge_pin")),
}


def verify(data, digest, name):
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f"SHA-256 mismatch: {name}")


def read_member(tar, key):
    info = tar.getmember(key)
    if not info.isfile() or info.size > 64_000_000:
        raise ValueError(f"Invalid member: {key}")
    return tar.extractfile(info).read()


def articraft(source, root):
    for item in DATA["articraft"]["archives"]:
        src = source / item["file"]
        verify(src.read_bytes(), item["sha256"], src.name)
        stem = src.name.removesuffix(".tar.gz")
        with tarfile.open(src, "r:gz") as archive:
            for rel, expected in item["files"].items():
                path = PurePosixPath(rel)
                if path.is_absolute() or ".." in path.parts or "\\" in rel or ":" in rel:
                    raise ValueError(rel)
                data = read_member(archive, stem + "/" + rel)
                verify(data, expected, rel)
                dest = root / stem / rel
                dest.parent.mkdir(parents=True, exist_ok=True)
                dest.write_bytes(data)
        print(f"Verified {stem} ({len(item['files'])} files)")


def components(path):
    import cadquery as cq
    from cadquery.occ_impl.importers.assembly import _get_name
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDF import TDF_Label, TDF_LabelSequence
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    doc = TDocStd_Document(TCollection_ExtendedString("source"))
    if reader.ReadFile(str(path)) != IFSelect_RetDone or not reader.Transfer(doc):
        raise ValueError(f"Could not read STEP: {path.name}")
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots, children = TDF_LabelSequence(), TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    if roots.Length() != 1:
        raise ValueError(f"Unexpected STEP root count: {path.name}")
    tool.GetComponents_s(roots.Value(1), children)
    for i in range(1, children.Length() + 1):
        item, target = children.Value(i), TDF_Label()
        if not tool.GetReferredShape_s(item, target):
            raise ValueError("Missing STEP shape")
        yield _get_name(target), cq.Shape.cast(tool.GetShape_s(item)).Solids()


def derive(tar, spec, dest):
    import trimesh
    from modeling.export import write_urdf

    family = spec["family"]
    prefix = f"submission-muse-wonder-1.0-high/tasks/task-{spec['task_position']}/design/"
    scene = json.loads(read_member(tar, prefix + "scene.json"))
    joint = next(j for j in scene["joints"] if j["type"] == "revolute")
    parent, child = spec["parent"], spec["child"]
    if scene["units"] != "mm" or {parent, child} != {joint["body_a"], joint["body_b"]}:
        raise ValueError(f"Unexpected joint in {family}")
    skip, markers = REMOVE[family]
    groups = {parent: [], child: []}
    with tempfile.TemporaryDirectory() as temp:
        for body in scene["bodies"]:
            link, name = body["id"], body["source"]
            raw = read_member(tar, prefix + name)
            verify(raw, spec["step_sha256"][name], name)
            if link in skip:
                continue
            path = Path(temp) / Path(name).name
            path.write_bytes(raw)
            for feature, solids in components(path):
                for solid in solids:
                    # BM47 groups a central backing plate with the trunnions.
                    if feature == "mirror_back_trunnions_knob":
                        box = solid.BoundingBox()
                        if not box.xmin < 0 < box.xmax:
                            continue
                    elif any(marker in feature for marker in markers):
                        continue
                    groups[link].append(solid)
    meshes = {}
    for link, stock in groups.items():
        if not stock:
            raise ValueError(f"No material retained for {link}")
        shape = stock[0].fuse(*stock[1:]).clean() if len(stock) > 1 else stock[0]
        if not shape.isValid():
            raise ValueError(f"Invalid solid: {link}")
        vertices, faces = shape.tessellate(0.05, 0.1)
        meshes[link] = trimesh.Trimesh([v.toTuple() for v in vertices], faces, process=True)
    if family == "BM01":
        settings = json.loads(read_member(tar, prefix + "template_adjustment.json"))
        high = settings["parameters"]["target_open_rad"]
    else:
        high = max(t["value"] for t in scene["tests"][0]["inputs"] if t["joint"] == joint["id"])
    dest.mkdir()
    write_urdf(dest, meshes, [dict(name=joint["id"], type="revolute",
                                  parent=parent, child=child, limits=[0.0, high],
                                  axis=joint["axis"], origin_mm=joint["anchor"])])
    for filename, expected in spec["files"].items():
        verify((dest / filename).read_bytes(), expected, f"{family}/{filename}")
    print(f"Verified {family} (URDF and both meshes)")


def funcad(source, root):
    sys.path.insert(0, str(HERE.parents[1]))
    verify(source.read_bytes(), DATA["funcad"]["sha256"], source.name)
    with tarfile.open(source, "r:gz") as tar:
        for spec in DATA["funcad"]["cases"]:
            derive(tar, spec, root / spec["family"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", choices=("articraft", "funcad"))
    parser.add_argument("source", type=Path, help="Directory of ten archives, or one FunCAD submission file")
    parser.add_argument("target", type=Path, help="New directory for the verified URDF inputs")
    args = parser.parse_args()
    if args.target.exists() or args.target.is_symlink():
        parser.error("Choose a fresh target directory")
    args.target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.target.parent) as temporary:
        stage = Path(temporary) / "models"
        stage.mkdir()
        (articraft if args.dataset == "articraft" else funcad)(args.source, stage)
        stage.rename(args.target)


if __name__ == "__main__":
    main()
