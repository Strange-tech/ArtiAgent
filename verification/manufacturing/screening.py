import numpy as np

from .printing import print_mesh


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
        down = m.face_normals[:, 2] < -np.sqrt(0.5)
        above_bed = m.triangles_center[:, 2] > m.bounds[0, 2] + 1e-5
        add(
            "build_volume",
            "unknown"
            if provisional
            else ("pass" if fits(m.extents, bed, margin) else "fail"),
            part=name,
            dimensions_mm=m.extents.tolist(),
            orientation="print/ STL, plate yaw may add 90 degrees",
            rotation_xyz_deg=angles,
            downward_area_over_45_deg_mm2=float(m.area_faces[down & above_bed].sum()),
        )
    add(
        "printability",
        "unknown",
        reason="Support removal, material strength and printer calibration remain unverified",
    )
    return checks
