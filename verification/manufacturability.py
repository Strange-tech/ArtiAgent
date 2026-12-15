"""C2 print screening and export in bed coordinates.

Assembly meshes stay in world coordinates. The final float32 export, placement
and optional slicer are independent checks. Unsupported profiles remain unknown.
"""

import os

from .manufacturing.plates import layout
from .manufacturing.plates import orientations as orientations
from .manufacturing.printing import print_mesh, slice_plates
from .manufacturing.screening import print_checks as print_checks
from .solids import load_volume


def export_plates(out, meshes, plan):
    """Check the actual float32 files after changing the coordinate frame."""
    plates = out / "print"
    plates.mkdir(exist_ok=True)
    checks = []
    for name, mesh in meshes.items():
        angles = plan.get("print_rotation_deg", {}).get(name, [0, 0, 0])
        path = plates / (name + ".stl")
        print_mesh(mesh, angles).export(path)
        final, removed = load_volume(path)
        if removed:
            final.export(path)
            final, remaining = load_volume(path)
            if remaining:
                raise ValueError(f"{name}: degenerate triangles after print export")
        if abs(final.bounds[0, 2]) > 1e-4:
            raise ValueError(f"{name}: print mesh is off the bed")
        checks.append(
            {
                "stage": "print_export",
                "status": "pass",
                "part": name,
                "zero_area_faces_removed": removed,
                "triangles": len(final.faces),
            }
        )
    return plates, checks


def plate_checks(plates, meshes, plan, checks, partial, progress, *, snap_profile=None):
    printable = {n: load_volume(plates / (n + ".stl"))[0] for n in meshes}
    packed = layout(plates, printable, plan)
    checks.append(packed)
    # A host-requested A1 slice is independent evidence. Keep all design,
    # placement and provisional-bed findings in the manufacturing route.
    ready = packed["status"] == "pass" and not any(c["status"] == "fail" for c in checks)
    diagnostic = ((os.getenv("ARTIAGENT_BAMBU_PRESET") == "a1-pla" or snap_profile is not None)
                  and packed["bed_mm"] == [256, 256, 256] and packed["plates"]
                  and not packed["unplaced_size_mm"] and not packed["missing"])
    if not partial and (ready or diagnostic):
        stage = "slice"
        progress(stage)
        checks.extend(slice_plates(plates, [p["file"] for p in packed["plates"]],
                                   snap_profile=snap_profile))
    else:
        checks.append(
            {
                "stage": "slice",
                "status": "unknown",
                "reason": "Preview only. Resolve failed checks, missing parts, bed dimensions or placement before slicing.",
            }
        )
