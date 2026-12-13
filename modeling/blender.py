"""Native bpy is the single authoring language for virtual links and physical parts."""

import os
import shutil
import subprocess
from itertools import combinations
from pathlib import Path

from . import sandbox
from .export import write_urdf
from .visualization import html


def executable():
    binary = (
        os.environ.get("BLENDER_BIN")
        or shutil.which("blender")
        or "/Applications/Blender.app/Contents/MacOS/Blender"
    )
    path = shutil.which(binary)
    if not path:
        raise FileNotFoundError("Blender unavailable. Set BLENDER_BIN on the host.")
    return str(Path(path).resolve())


def _scene(root, names):
    # Keep executable authoring text outside the .blend file. Only validated
    # meshes cross the boundary into the trusted process.
    worker = Path(__file__).with_name("_scene.py").resolve()
    result = subprocess.run(
        [
            executable(),
            "--background",
            "--factory-startup",
            "--disable-autoexec",
            "--offline-mode",
            "--python-exit-code",
            "1",
            "--python",
            str(worker),
            "--",
            *names,
        ],
        cwd=root,
        stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        errors="replace",
        timeout=240,
    )
    (root / "blender.log").write_text(result.stdout)
    if result.returncode or not (root / "model.blend").is_file():
        raise ValueError("Blender scene export failed: " + result.stdout[-1800:])
    return (root / "blender-version.txt").read_text().strip()


def render_part(work, out, part, *, draft=True):
    """Run the frozen design once for this part with source meshes in assembled mm."""
    from verification.solids import load_volume

    assets = {p.stem: p for p in (work / "inputs").glob("*.stl")}
    from .joint_assets import extend_assets
    extend_assets(work, out, assets)
    target = out / (part + ".stl")
    sandbox.run_part((work / "design.py").read_text(), part, assets, target, draft=draft)
    return load_volume(target)


def build(root, design, spec, backend="bpy"):
    """Render all virtual links and check the resulting kinematic assembly."""
    from synthesis.source import prepare
    from verification.geometry import query
    from verification.motion_coverage import check_motion
    from verification.solids import SurfaceDistances, load_volume, overlap, solid

    sandbox.inspect_design(design, backend)
    names = spec["links"]
    joints = spec["joints"]
    if (
        not isinstance(names, list)
        or not 1 <= len(names) <= 64
        or not all(isinstance(n, str) and sandbox.IDENT.fullmatch(n) for n in names)
        or len({n.casefold() for n in names}) != len(names)
    ):
        raise ValueError("Expected distinct link identifiers")
    if len({j["name"] for j in joints}) != len(joints):
        raise ValueError("Duplicate joint")
    root = Path(root).resolve()
    root.mkdir()
    (root / "model.py").write_text(design)
    meshes = {}
    for name in names:
        path = root / (name + ".stl")
        sandbox.run_part(design, name, {}, path)
        mesh, _ = load_volume(path)
        if mesh.body_count != 1:
            raise ValueError(
                f"{name}: disconnected geometry. Join components with real stock."
            )
        meshes[name] = mesh

    path = write_urdf(root, meshes, joints)
    source = prepare(path, root / "prepared")
    version = _scene(root, names)
    solids = {n: solid(m) for n, m in meshes.items()}
    owners = {n: n for n in names}
    intersections = [
        [a, b]
        for a, b in combinations(names, 2)
        if overlap(solids[a], solids[b]) > 1e-7
    ]
    sweeps = check_motion(meshes, owners, source, solids, SurfaceDistances())
    view = root / "assembly.html"
    view.write_text(html(meshes, {"parts": owners}, source))
    image = query(root / "prepared", {"domain": "source", "op": "render_assembly"})[
        "image"
    ]
    return dict(
        backend=backend,
        blend=str(root / "model.blend"),
        recipe=str(root / "model.py"),
        blender_version=version,
        urdf=str(path),
        **({"motion_spec": str(root / "motion.json")} if (root / "motion.json").exists() else {}),
        intersections=intersections,
        motion=sweeps,
        view=str(view),
        image=image,
        prepared=str(root / "prepared"),
        scope="Kinematic asset. No mass or actuator specification.",
    )
