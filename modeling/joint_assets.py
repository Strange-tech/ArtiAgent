"""C1 local primitives in mm. Only serialized meshes cross into the bpy sandbox."""

import json
from pathlib import Path

from synthesis.joint_catalog import FAMILIES, OPTIONS, parameters


def definition(family, options=None):
    from verification.joint_protocols import describe

    if (
        not isinstance(family, str)
        or family not in FAMILIES
        or not isinstance(options, (dict, type(None)))
    ):
        raise ValueError("Expected a catalog family and numeric drawing options")
    return dict(describe(family), parameters=parameters(family, **(options or {})))


def build(family, options):
    from .joint_builders import build_joint

    if not isinstance(options, dict):
        raise ValueError("Expected an object of drawing parameters")
    allowed = {"scale_mm", "clearance_mm", *OPTIONS[family]}
    args = {k: v for k, v in options.items() if k in allowed}
    dims = parameters(family, **args)
    if any(k not in dims or dims[k] != v for k, v in options.items()):
        raise ValueError("Unexpected or inconsistent catalog dimensions")
    return build_joint(family, **args)


def extend_assets(work, out, assets):
    """Stable zero-based indices are ordered by source joint name, then role."""
    path = work / "plan.json"
    protocols = json.loads(path.read_text()).get("joint_protocols", {}) if path.exists() else {}
    if not protocols:
        return
    from verification.joint_protocols import validate_plan
    from verification.solids import load_volume

    validate_plan(
        json.loads(path.read_text()), source=json.loads((work / "source.json").read_text())
    )
    folder = out / "joint_assets"
    folder.mkdir(exist_ok=True)
    for i, (_, spec) in enumerate(sorted(protocols.items())):
        family = spec["family"]
        names = {role: "joint_" + str(i) + "_" + role for role in FAMILIES[family]["parts"]}
        if set(names.values()) & set(assets):
            raise ValueError("Generated asset collides with source mesh name")
        if not all((folder / (alias + ".stl")).is_file() for alias in names.values()):
            shapes = build(family, spec.get("parameters", {}))
            for role, alias in names.items():
                dst = folder / (alias + ".stl")
                shapes[role].export(dst)
                load_volume(dst)
        assets.update({alias: folder / (alias + ".stl") for alias in names.values()})


def export_template(family, options, out):
    """Standalone design example, with actual STL round-trip and C2 observations."""
    from verification.joint_protocols import screen
    from verification.solids import load_volume

    from .export import save

    info = definition(family, options)
    shapes = build(family, options)
    out = Path(out)
    out.mkdir(exist_ok=False, parents=True)
    solids = {}
    for role, shape in shapes.items():
        dest = out / (role + ".stl")
        shape.export(dest)
        solids[role] = load_volume(dest)[0]
    report = dict(
        **info,
        units="mm",
        print_ready=False,
        c2=screen(family, info["parameters"], meshes=solids),
        meshes={
            role: dict(
                triangles=len(m.faces), volume_mm3=float(m.volume), bounds_mm=m.bounds.tolist()
            )
            for role, m in solids.items()
        },
    )
    save(out / "joint.json", report)
    return report
