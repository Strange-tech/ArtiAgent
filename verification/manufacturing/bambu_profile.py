"""Resolve stock A1 presets from the installed Bambu Studio bundle for local CLI use."""

import json
import os
from pathlib import Path

MACHINE = "Bambu Lab A1 0.4 nozzle"
PROCESS = "0.20mm Standard @BBL A1"
FILAMENT = "Bambu PLA Basic @BBL A1"
BED = "Textured PEI Plate"
DEFAULT_BIN = "/Applications/BambuStudio.app/Contents/MacOS/BambuStudio"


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


def resolve_a1(out: Path, *, profiles=None) -> tuple[Path, Path, Path]:
    """Write standalone machine/process/filament presets, leaving the app untouched."""
    if profiles is None:
        executable = os.getenv("BAMBU_STUDIO_BIN") or DEFAULT_BIN
        profiles = (
            Path(executable).expanduser().resolve().parents[1] / "Resources/profiles"
        )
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
