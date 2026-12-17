"""Resolve stock A1 presets from the installed Bambu Studio bundle for local CLI use."""

import json
import os
from pathlib import Path

MACHINE = "Bambu Lab A1 0.4 nozzle"
PROCESS = "0.20mm Standard @BBL A1"
FILAMENT = "Bambu PLA Basic @BBL A1"
BED = "Textured PEI Plate"
DEFAULT_BIN = (
    str(Path(os.environ.get("ProgramFiles", r"C:\Program Files")) / "Bambu Studio/bambu-studio.exe")
    if os.name == "nt" else "/Applications/BambuStudio.app/Contents/MacOS/BambuStudio"
)


def _resolve(folder, name, stack=()):
    """Apply parent settings, then included G-code templates, then local overrides."""
    if (
        not isinstance(name, str)
        or not name
        or Path(name).name != name
        or name in stack
    ):
        raise ValueError(f"Invalid or cyclic Bambu preset reference: {name!r}")
    node = json.loads((folder / (name + ".json")).read_text(encoding="utf8"))
    if node.get("name") != name:
        raise ValueError(f"Bambu preset name mismatch: {name}")
    parent = node.pop("inherits", "")
    stack = (*stack, name)
    values = _resolve(folder, parent, stack) if parent else {}
    for ref in node.pop("include", []):
        values.update(_resolve(folder, ref, stack))
    values.update(node)
    return values


def _one(x):
    return x[0] if isinstance(x, list) and len(x) == 1 else x


def validate_a1(profile):
    """Reject fallback presets, other nozzle variants and mixed-material output."""
    expected = {
        "printer_model": "Bambu Lab A1",
        "nozzle_diameter": 0.4,
        "print_settings_id": PROCESS,
        "filament_settings_id": FILAMENT,
        "layer_height": 0.2,
        "curr_bed_type": BED,
    }
    for key, value in expected.items():
        actual = _one(profile.get(key))
        if isinstance(value, float):
            try:
                actual = float(actual)
            except (TypeError, ValueError):
                pass
        if actual != value:
            raise ValueError(f"A1 {key}: expected {value!r}, got {actual!r}")


def snap_settings(profile):
    """Translate only the frozen manufacturing fields, never arbitrary slicer keys."""
    job = profile.get("manufacturing") if isinstance(profile, dict) else None
    if not isinstance(job, dict):
        raise ValueError("Missing snap_profile.manufacturing")
    for field, expected in dict(process="FDM", printer="Bambu Lab A1",
                                material="Bambu PLA Basic", nozzle_diameter_mm=.4,
                                layer_height_mm=.2, annealed=False).items():
        if job.get(field) != expected:
            raise ValueError(f"Unsupported snap manufacturing {field}: {job.get(field)!r}")
    def integer(field):
        value = job.get(field)
        if type(value) not in (int, float) or not 0 < value or not float(value).is_integer():
            raise ValueError(f"Expected a positive integer for {field}")
        return str(int(value))
    nozzle = integer("nozzle_temperature_c")
    bed = integer("bed_temperature_c")
    loops = integer("wall_loops")
    ratio = job.get("joint_infill_ratio")
    if type(ratio) not in (int, float) or not 0 < ratio <= 1:
        raise ValueError("Expected joint_infill_ratio in (0,1]")
    reference = profile.get("material_reference")
    density = reference.get("density_kg_m3") if isinstance(reference, dict) else None
    if type(density) not in (int, float) or not 0 < density < float("inf"):
        raise ValueError("Missing or invalid snap material density_kg_m3")
    # Without per-volume modifiers the requested fill extends to every printed part.
    # Grid is incompatible with solid fill. Use Bambu's solid-capable zig-zag.
    return dict(
        process=dict(wall_loops=loops, sparse_infill_density=f"{100*ratio:g}%",
                     sparse_infill_pattern="zig-zag", initial_layer_print_height="0.2"),
        filament=dict(filament_density=[f"{density/1000:g}"],
                      nozzle_temperature=[nozzle], nozzle_temperature_initial_layer=[nozzle],
                      textured_plate_temp=[bed], textured_plate_temp_initial_layer=[bed]),
    )


def validate_snap_a1(effective, profile):
    """Reject silent profile fallback in the sliced archive."""
    validate_a1(effective)
    for settings in snap_settings(profile).values():
        for key, value in settings.items():
            actual, wanted = _one(effective.get(key)), _one(value)
            if actual != wanted:
                raise ValueError(f"Snap A1 {key}: expected {wanted!r}, got {actual!r}")


def resolve_a1(out: Path, *, profiles=None, snap_profile=None) -> tuple[Path, Path, Path]:
    """Write standalone machine/process/filament presets, leaving the app untouched."""
    if profiles is None:
        executable = Path(os.getenv("BAMBU_STUDIO_BIN") or DEFAULT_BIN).expanduser().resolve()
        if executable.suffix.lower() == ".exe":
            profiles = executable.parent / "resources/profiles"
        else:
            profiles = executable.parents[1] / "Resources/profiles"
    root = Path(profiles)
    vendor = json.loads((root / "BBL.json").read_text(encoding="utf8"))
    presets = {"machine": MACHINE, "process": PROCESS, "filament": FILAMENT}
    data = {}
    for kind, name in presets.items():
        settings = _resolve(root / "BBL" / kind, name)
        if settings.get("type") != kind or settings.get("instantiation") != "true":
            raise ValueError(f"Invalid {kind} preset: {name}")
        if kind != "machine" and MACHINE not in settings.get("compatible_printers", []):
            raise ValueError(f"Incompatible A1 preset: {name}")
        settings["version"] = vendor["version"]
        data[kind] = settings

    data["machine"]["printer_settings_id"] = MACHINE
    data["process"]["print_settings_id"] = PROCESS
    # The CLI otherwise falls back to Cool Plate instead of the A1 model default.
    data["process"]["curr_bed_type"] = BED
    data["filament"]["filament_settings_id"] = [FILAMENT]
    if snap_profile is not None:
        for kind, overrides in snap_settings(snap_profile).items():
            data[kind].update(overrides)
        validate_snap_a1({**data["machine"], **data["process"], **data["filament"]}, snap_profile)
    validate_a1({**data["machine"], **data["process"], **data["filament"]})
    required = ("machine_start_gcode", "machine_end_gcode")
    if not all(data["machine"].get(k) for k in required):
        raise ValueError("A1 G-code templates missing")
    out = Path(out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    paths = []
    for kind, settings in data.items():
        path = out / (kind + ".json")
        path.write_text(
            json.dumps(settings, indent=2, sort_keys=True) + "\n", encoding="utf8"
        )
        paths.append(path)
    return tuple(paths)
