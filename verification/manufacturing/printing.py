"""FDM screening in the selected print pose, plus optional local Bambu Studio slicing."""

import hashlib
import json
import os
import re
import subprocess
import xml.etree.ElementTree as ET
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


def inspect_slice(path, *, expected_units=None):
    """Read the actual plate commands and effective profiles without launching a slicer."""
    with zipfile.ZipFile(path) as archive:
        jobs = [i for i in archive.infolist() if i.filename.endswith(".gcode")]
        if len(jobs) != 1:
            raise ValueError("Expected one plate toolpath in the sliced archive")
        digest = hashlib.sha256()
        deposited = False
        features = set()
        with archive.open(jobs[0]) as stream:
            for line in stream:
                digest.update(line)
                if line.startswith((b"; FEATURE:", b";TYPE:")):
                    features.add(
                        line.split(b":", 1)[1].strip().decode(errors="replace")
                    )
                cmd = line.split(b";", 1)[0].strip()
                if (
                    not deposited
                    and re.match(rb"G[123]\s", cmd)
                    and re.search(rb"\s[XY][-+.\d]", cmd)
                ):
                    amount = re.search(rb"\sE([-+]?(?:\d+(?:\.\d*)?|\.\d+))", cmd)
                    deposited = bool(amount and float(amount[1]) > 0)
        if not deposited:
            raise ValueError("No extrusion move in sliced toolpath")
        settings = archive.read("Metadata/project_settings.config")
        digest.update(settings)
        profile = json.loads(settings)
        audit = {}
        if expected_units is not None:
            # A positive extrusion in the purge sequence alone is not model evidence.
            info = ET.fromstring(archive.read("Metadata/slice_info.config"))
            plate = info.find("plate")
            stats = {m.get("key"): m.get("value") for m in plate.findall("metadata")}
            manifest = json.loads(archive.read("Metadata/plate_1.json"))
            names = sorted(o["name"] for o in manifest["bbox_objects"])
            if sorted(expected_units) != names:
                raise ValueError(
                    f"First layer inventory: expected {sorted(expected_units)}, found {names}"
                )
            if stats.get("outside") != "false" or float(stats["weight"]) <= 0:
                raise ValueError("Empty or out-of-bounds sliced plate")
            if not features.intersection({"Inner wall", "Outer wall"}):
                raise ValueError("No model walls in sliced output")
            audit = dict(
                units=names,
                time_s=int(stats["prediction"]),
                mass_g=float(stats["weight"]),
                support_used=stats.get("support_used"),
                warnings=[dict(w.attrib) for w in plate.findall("warning")],
            )
        return dict(
            **audit,
            toolpath_sha256=digest.hexdigest(),
            features=sorted(features),
            profile={
                k: profile.get(k)
                for k in (
                    "printer_model",
                    "nozzle_diameter",
                    "print_settings_id",
                    "filament_settings_id",
                    "layer_height",
                    "curr_bed_type",
                    "enable_support",
                    "sparse_infill_density",
                    "filament_density",
                )
            },
        )


def slice_plates(out, files, *, preset=None):
    from .bambu_profile import resolve_a1, validate_a1

    preset = preset or os.getenv("ARTIAGENT_BAMBU_PRESET")
    if preset and preset != "a1-pla":
        return [
            dict(stage="slice", status="unknown", reason=f"Unknown preset {preset}")
        ]
    if os.getenv("ARTIAGENT_SKIP_SLICING") == "1":
        return [
            dict(stage="slice", status="unknown", reason="Slicing disabled by the host")
        ]
    keys = (
        "BAMBU_STUDIO_BIN",
        "BAMBU_MACHINE_JSON",
        "BAMBU_PROCESS_JSON",
        "BAMBU_FILAMENT_JSON",
    )
    executable = (
        os.getenv(keys[0]) or "/Applications/BambuStudio.app/Contents/MacOS/BambuStudio"
    )
    if preset:
        try:
            settings = resolve_a1(out / "profiles")
        except (OSError, ValueError, KeyError, IndexError) as exc:
            return [dict(stage="slice", status="unknown", reason=str(exc))]
    elif all(os.getenv(k) for k in keys[1:]) and (
        os.getenv(keys[0]) or Path(executable).is_file()
    ):
        settings = [os.environ[k] for k in keys[1:]]
    else:
        return [
            {
                "stage": "slice",
                "status": "unknown",
                "reason": "Local Bambu Studio executable and profiles not configured",
            }
        ]
    exe, machine, process, filament = [
        str(Path(v).expanduser().resolve()) for v in [executable, *settings]
    ]
    results = []
    for index, file in enumerate(files):
        name = Path(file).stem
        target = out / (name + ".sliced.3mf")
        try:
            if target.exists():
                raise ValueError("Require a fresh output directory for slicing")
            proc = subprocess.run(
                [
                    exe,
                    "--arrange",
                    "0",
                    "--orient",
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
            if proc.returncode < 0:
                results.append(
                    dict(
                        stage="slice",
                        plate=name,
                        status="fail",
                        error=f"Bambu Studio terminated by signal {-proc.returncode}. Inspect the OS crash report.",
                    )
                )
                results.extend(
                    dict(
                        stage="slice",
                        plate=Path(other).stem,
                        status="unknown",
                        reason="Skipped after slicer process crashed",
                    )
                    for other in files[index + 1 :]
                )
                break
            if proc.returncode:
                raise ValueError(log[-600:] or f"Slicer exited {proc.returncode}")
            expected = None
            if preset:
                with zipfile.ZipFile(out / file) as plate:
                    root = ET.fromstring(plate.read("3D/3dmodel.model"))
                expected = [
                    node.attrib["name"] for node in root.findall(".//{*}object")
                ]
                if not expected:
                    raise ValueError("No input print units")
            evidence = inspect_slice(target, expected_units=expected)
            if preset:
                validate_a1(evidence["profile"])
            results.append(
                dict(
                    stage="slice",
                    plate=name,
                    status="pass",
                    file=target.name,
                    **evidence,
                )
            )
        except (
            OSError,
            ValueError,
            subprocess.TimeoutExpired,
            zipfile.BadZipFile,
            ET.ParseError,
            AttributeError,
            TypeError,
            KeyError,
        ) as exc:
            results.append(
                {"stage": "slice", "plate": name, "status": "fail", "error": str(exc)}
            )
    return results
