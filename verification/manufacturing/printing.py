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


def inspect_slice(path, *, expected_units=None, snap_profile=None):
    """Read the actual plate commands and effective profiles without launching a slicer."""
    with zipfile.ZipFile(path) as archive:
        jobs = [i for i in archive.infolist() if i.filename.endswith(".gcode")]
        if len(jobs) != 1:
            raise ValueError("Expected one plate toolpath in the sliced archive")
        digest = hashlib.sha256()
        deposited = False
        features = set()
        temperatures, wall_targets = [None, None], set()
        with archive.open(jobs[0]) as stream:
            for line in stream:
                digest.update(line)
                if line.startswith((b"; FEATURE:", b";TYPE:")):
                    feature = line.split(b":", 1)[1].strip().decode(errors="replace")
                    features.add(feature)
                    if snap_profile is not None and feature in ("Inner wall", "Outer wall"):
                        wall_targets.add(tuple(temperatures))
                cmd = line.split(b";", 1)[0].strip()
                if snap_profile is not None and cmd.startswith(b"M1"):
                    target = re.match(rb"M(104|109|140|190)\s+.*?S([\d.]+)", cmd)
                    if target:
                        temperatures[int(target[1] in (b"140", b"190"))] = float(target[2])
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
        extra = ()
        if snap_profile is not None:
            from .bambu_profile import snap_settings, validate_snap_a1
            validate_snap_a1(profile, snap_profile)
            job = snap_profile["manufacturing"]
            requested = job["nozzle_temperature_c"], job["bed_temperature_c"]
            if wall_targets != {requested}:
                raise ValueError(f"Snap wall temperatures: expected {requested}, got {wall_targets}")
            extra = tuple(k for settings in snap_settings(snap_profile).values() for k in settings)
            audit["snap_settings"] = dict(
                status="verified", infill_scope="whole_plate", joint_infill_ratio=job["joint_infill_ratio"],
                wall_setpoints_c=dict(nozzle=requested[0], bed=requested[1]),
                scope="3MF effective settings and wall command setpoints. Joint fill applies "
                      "to all parts. Actual temperatures, local wall count and density are unmeasured.",
            )
        return dict(
            **audit,
            toolpath_sha256=digest.hexdigest(),
            features=sorted(features),
            initial_layer_height_mm=profile.get("initial_layer_print_height"),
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
                    *extra,
                )
            },
        )


def support_warning(message):
    """Recognize support diagnostics, independently of the slicer's exit code."""
    text = message.casefold().replace("_", " ")
    for kind, pattern in (
        ("floating_regions", r"floating (?:regions?|parts?|objects?|islands?)|悬空区域|悬空部分"),
        ("cantilever", r"(?:floating )?cantilevers?|悬臂"),
        ("overhang", r"(?:large|severe|unsupported) overhangs?|悬垂"),
        ("needs_support", r"enable support generation|needs? supports?\b|需要支撑|开启支撑"),
    ):
        if re.search(pattern, text):
            item = re.search(r"\bobject\s+([\w.-]+)\s+has\b", message, re.I)
            return dict(kind=kind, **({"print_unit": item[1]} if item else {}))
    return {}


def slice_diagnostics(path):
    """Read the per-invocation Bambu sidecar, even on nonzero CLI exits."""
    if not path.is_file():
        return {}
    try:
        data = json.loads(path.read_bytes())
        if not isinstance(data, dict):
            raise ValueError("Expected a result object")
    except (OSError, ValueError) as exc:
        return {"parse_error": str(exc)}
    messages = []
    plates = data.get("sliced_plates") or []
    if not isinstance(plates, list):
        return {"parse_error": "Expected sliced_plates array"}
    for plate in plates:
        if not isinstance(plate, dict):
            continue
        for key in ("error_string", "error_message", "warning_message"):
            msg = str(plate.get(key) or "").strip()
            if not msg:
                continue
            finding = dict(message=msg, field=key, plate=plate.get("id"))
            part = re.search(r"(?im)^\s*Object:\s*([^\r\n]+)", msg)
            finding.update(support_warning(msg))
            height = re.search(r"empty layer between\s+([0-9.]+)\s+and\s+([0-9]+(?:\.[0-9]+)?)", msg, re.I)
            if part:
                finding["print_unit"] = part[1].strip()
            if height:
                try:
                    low, high = map(float, height.groups())
                    if 0 <= low < high < 1e6:
                        finding.update(kind="empty_layer", z_mm=[low, high], frame="build_plate")
                except ValueError:
                    pass
            messages.append(finding)
    return dict(file=path.name, return_code=data.get("return_code"),
                reason=data.get("error_string"), messages=messages)


def slice_plates(out, files, *, preset=None, snap_profile=None):
    from .bambu_profile import DEFAULT_BIN, resolve_a1, validate_a1

    preset = preset or os.getenv("ARTIAGENT_BAMBU_PRESET")
    if snap_profile is not None and not preset:
        preset = "a1-pla"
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
    executable = os.getenv(keys[0]) or DEFAULT_BIN
    if preset:
        try:
            settings = resolve_a1(out / "profiles", snap_profile=snap_profile)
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
        diag = {}
        sidecar = out / "result.json"
        archive = out / (name + ".slice.json")
        try:
            if target.exists() or archive.exists():
                raise ValueError("Require a fresh output directory for slicing")
            if sidecar.exists():
                raise ValueError("Unattributed slicer result.json in plate directory")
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
                stdin=subprocess.DEVNULL,
                timeout=240,
                text=True,
                errors="replace",
                check=False,
                capture_output=True,
            )
            log = proc.stdout + proc.stderr
            (out / (name + ".slice.log")).write_text(log, encoding="utf-8")
            if sidecar.is_file():
                sidecar.replace(archive)
                diag = slice_diagnostics(archive)
            if proc.returncode < 0:
                results.append(
                    dict(
                        stage="slice",
                        plate=name,
                        status="fail",
                        diagnostics=diag, error=f"Bambu Studio terminated by signal {-proc.returncode}. Inspect the OS crash report.",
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
            if proc.returncode or diag.get("return_code") not in (None, 0, "0"):
                details = [r["message"] for r in diag.get("messages", [])]
                details.extend([diag.get("reason"), log[-600:]])
                raise ValueError(" | ".join(x for x in details if x) or f"Slicer exited {proc.returncode}")
            expected = None
            if preset:
                with zipfile.ZipFile(out / file) as plate:
                    root = ET.fromstring(plate.read("3D/3dmodel.model"))
                expected = [
                    node.attrib["name"] for node in root.findall(".//{*}object")
                ]
                if not expected:
                    raise ValueError("No input print units")
            evidence = inspect_slice(target, expected_units=expected, snap_profile=snap_profile)
            if preset:
                validate_a1(evidence["profile"])
            results.append(
                dict(
                    stage="slice",
                    plate=name,
                    status="pass",
                    file=target.name, diagnostics=diag,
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
                {"stage": "slice", "plate": name, "status": "fail", "error": str(exc), "diagnostics": diag}
            )
    # Keep Bambu's original name for existing single-plate report viewers.
    if len(files) == 1 and results and results[0].get("diagnostics", {}).get("file"):
        sidecar.write_bytes(archive.read_bytes())
    return results
