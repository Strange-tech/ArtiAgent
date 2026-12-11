from ..solids import solid
from .printing import print_mesh, screen


def print_checks(meshes, plan):
    from .plates import fits, settings

    checks = []

    def add(stage, status, **details):
        checks.append(dict(stage=stage, status=status, **details))

    bed, margin, _, provisional = settings(plan)
    rotations = plan.get("print_rotation_deg", {})
    for name, original in meshes.items():
        angles = rotations.get(name, [0, 0, 0])
        m = print_mesh(original, angles)
        add(
            "build_volume",
            "unknown"
            if provisional
            else ("pass" if fits(m.extents, bed, margin) else "fail"),
            part=name,
            dimensions_mm=m.extents.tolist(),
            orientation="print/ STL, plate yaw may add 90 degrees",
            rotation_xyz_deg=angles,
        )
        checks.append(dict(part=name, **screen(m, solid(m), plan.get("min_wall_mm"))))
    add(
        "printability",
        "unknown",
        reason="Support removal, material strength and printer calibration remain unverified",
    )
    return checks
