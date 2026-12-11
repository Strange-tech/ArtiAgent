"""FDM screening in the selected print pose, plus optional local Bambu Studio slicing."""

import os
import subprocess
import zipfile
from pathlib import Path

import numpy as np
import trimesh


def print_mesh(mesh, angles):
    """Extrinsic XYZ degrees, then centre XY and rest on the bed."""
    angles = np.asarray(angles, dtype=float)
    if angles.shape != (3,) or not np.isfinite(angles).all():
        raise ValueError("print_rotation_deg needs three finite XYZ angles per part")
    rotated = mesh.copy().apply_transform(
        trimesh.transformations.euler_matrix(*np.deg2rad(angles), axes="sxyz")
    )
    offset = -rotated.bounds.mean(axis=0)
    offset[2] = -rotated.bounds[0, 2]
    return rotated.apply_translation(offset)


def screen(mesh, solid, minimum):
    # Triangle centres are a deterministic sample, not an exact thickness bound.
    indices = np.linspace(0, len(mesh.faces) - 1, min(len(mesh.faces), 2048), dtype=int)
    span = float(np.linalg.norm(mesh.extents)) + 1
    measured = []
    for i in indices:
        p, n = mesh.triangles_center[i], mesh.face_normals[i]
        hits = solid.ray_cast(p - n * 1e-6, p - n * span)
        if hits and np.dot(hits[0].normal, n) < 0:
            measured.append((float(np.linalg.norm(hits[0].position - p)), int(i)))
    thickness, face = min(measured, default=(None, None))
    down = mesh.face_normals[:, 2] < -np.sqrt(0.5)
    above_bed = mesh.triangles_center[:, 2] > mesh.bounds[0, 2] + 1e-5
    status = "unknown"
    if minimum is not None:
        if not np.isfinite(minimum) or minimum <= 0:
            raise ValueError("min_wall_mm must be positive")
        if thickness is not None and thickness < minimum:
            status = "fail"
        elif len(measured) == len(indices):
            status = "pass"
    return {
        "stage": "wall_samples",
        "status": status,
        "required_mm": minimum,
        "sampled_min_mm": thickness,
        "location_mm": None if face is None else mesh.triangles_center[face].tolist(),
        "rays": len(indices),
        "resolved": len(measured),
        "downward_area_over_45_deg_mm2": float(mesh.area_faces[down & above_bed].sum()),
    }


def slice_plates(out, files):
    keys = (
        "BAMBU_STUDIO_BIN",
        "BAMBU_MACHINE_JSON",
        "BAMBU_PROCESS_JSON",
        "BAMBU_FILAMENT_JSON",
    )
    if not all(os.getenv(k) for k in keys):
        return [
            {
                "stage": "slice",
                "status": "unknown",
                "reason": "Local Bambu Studio executable and profiles not configured",
            }
        ]
    exe, machine, process, filament = [
        str(Path(os.environ[k]).expanduser().resolve()) for k in keys
    ]
    results = []
    for file in files:
        name = Path(file).stem
        target = out / (name + ".sliced.3mf")
        try:
            proc = subprocess.run(
                [
                    exe,
                    "--arrange",
                    "0",
                    "--load-settings",
                    machine + ";" + process,
                    "--load-filaments",
                    filament,
                    "--slice",
                    "0",
                    "--export-3mf",
                    str(target),
                    str(out / file),
                ],
                cwd=out,
                timeout=240,
                text=True,
                errors="replace",
                check=False,
                capture_output=True,
            )
            log = proc.stdout + proc.stderr
            (out / (name + ".slice.log")).write_text(log)
            if proc.returncode:
                raise ValueError(log[-600:] or f"Slicer exited {proc.returncode}")
            with zipfile.ZipFile(target) as z:
                if not any(
                    i.filename.endswith(".gcode") and i.file_size for i in z.infolist()
                ):
                    raise ValueError("No nonempty G-code in sliced archive")
            results.append(
                {"stage": "slice", "plate": name, "status": "pass", "file": target.name}
            )
        except (
            OSError,
            ValueError,
            subprocess.TimeoutExpired,
            zipfile.BadZipFile,
        ) as exc:
            results.append(
                {"stage": "slice", "plate": name, "status": "fail", "error": str(exc)}
            )
    return results
