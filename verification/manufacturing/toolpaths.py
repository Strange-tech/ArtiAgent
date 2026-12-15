"""Read Bambu Studio model extrusion paths in the plate coordinate system.

Each deposited XY segment carries the slicer's commanded full bead width,
a nominal value that may differ from the deposited bead. Travel, auxiliary material,
startup and wiping motions must not be counted as part material.
"""

import hashlib
import json
import math
import re
import zipfile
from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class Layer:
    number: int
    z_mm: float
    height_mm: float
    segments: np.ndarray  # N x (x0, y0, x1, y1, full width), mm
    features: tuple[str, ...]
    warnings: tuple[str, ...]


_MODEL = {
    "Outer wall",
    "Inner wall",
    "Overhang wall",
    "Sparse infill",
    "Internal solid infill",
    "Gap infill",
    "Floating vertical shell",
    "Top surface",
    "Bottom surface",
    "Bridge",
    "Internal bridge",
    "Ironing",
    "Perimeter",
    "External perimeter",
    "Overhang perimeter",
    "Solid infill",
    "Top solid infill",
    "Gap fill",
    "Bridge infill",
    "Internal infill",
}
_AUX = (
    "support",
    "skirt",
    "brim",
    "custom",
    "wipe",
    "purge",
    "prime",
    "raft",
    "flush",
    "travel",
)
_PARAMS = re.compile(r"([XYEIJPR])([-+]?(?:\d+\.?\d*|\.\d+))")
_LAYERS = re.compile(r"(?m)^;[ \t]*(?:CHANGE_LAYER|LAYER_CHANGE)[ \t]*\r?$")
_CHORD_ERROR_MM = 0.002


def _arc(x, y, u, v, params, ccw, width):
    """Tessellate XY I/J arcs including major and full-circle moves."""
    if "R" in params or params.get("P", 1) != 1 or not ("I" in params or "J" in params):
        raise ValueError("Expected a single-turn I/J extrusion arc")
    cx, cy = x + params.get("I", 0), y + params.get("J", 0)
    radius = math.hypot(x - cx, y - cy)
    if (
        not math.isfinite(radius)
        or radius <= 0
        or abs(math.hypot(u - cx, v - cy) - radius) > 0.01
    ):
        raise ValueError("Inconsistent extrusion arc radius")
    a = math.atan2(y - cy, x - cx)
    b = math.atan2(v - cy, u - cx)
    sign = 1 if ccw else -1
    sweep = sign * ((sign * (b - a)) % math.tau or math.tau)
    # Sagitta <= r * step^2 / 8. Keep at least eight chords per circle.
    step = min(math.pi / 4, math.sqrt(8 * _CHORD_ERROR_MM / radius))
    n = math.ceil(abs(sweep) / step)
    if n > 100000:
        raise ValueError("Excessive extrusion arc length")
    for j in range(1, n):
        theta = a + sweep * (j / n)
        x1, y1 = cx + radius * math.cos(theta), cy + radius * math.sin(theta)
        yield x, y, x1, y1, width
        x, y = x1, y1
    yield x, y, u, v, width


def _decode(gcode, profile):
    blocks = _LAYERS.split(gcode)
    if len(blocks) < 2:
        raise ValueError("No Bambu layer changes")
    declared = re.search(r"(?m)^; total layer number:\s*(\d+)", blocks[0])
    if declared and int(declared[1]) != len(blocks) - 1:
        raise ValueError("Layer count does not match the sliced header")
    x = y = math.nan
    offset_x = offset_y = 0.0
    e = 0.0
    relative = False
    relative_e = profile.get("use_relative_e_distances") in ("1", 1, True)
    mode_known = "use_relative_e_distances" in profile
    width = None
    previous_z = 0.0
    feature = ""
    plane = "G17"
    any_model = False
    for number, block in enumerate(blocks):
        segments, features, issues = [], [], set()
        z = height = None
        wiping = False
        for raw in block.splitlines():
            raw = raw.lstrip()
            if raw.startswith(";"):
                if raw.startswith(("; FEATURE:", ";TYPE:")):
                    feature = raw.split(":", 1)[1].strip()
                elif raw.startswith(("; LINE_WIDTH:", ";WIDTH:")):
                    width = float(raw.split(":", 1)[1])
                elif raw.startswith(("; Z_HEIGHT:", ";Z:")) and z is None:
                    z = float(raw.split(":", 1)[1])
                elif raw.startswith(("; LAYER_HEIGHT:", ";HEIGHT:")) and height is None:
                    # Later annotations may describe bridge beads, not Z pitch.
                    height = float(raw.split(":", 1)[1])
                elif raw.startswith("; WIPE_START"):
                    wiping = True
                elif raw.startswith("; WIPE_END"):
                    wiping = False
                continue
            if not raw.startswith(("G", "M82", "M83")):
                continue
            cmd = raw.split(";", 1)[0].strip()
            op = cmd.split(maxsplit=1)[0]
            if op in ("M82", "M83"):
                relative_e = op == "M83"
                mode_known = True
                continue
            if op in ("G90", "G91"):
                relative = op == "G91"
                continue
            if op in ("G17", "G18", "G19"):
                plane = op
                continue
            if op in ("G20", "G90.1"):
                raise ValueError(
                    "Require metric coordinates and relative I/J arc centers"
                )
            if op not in ("G0", "G1", "G2", "G3", "G92"):
                continue
            d = {k: float(val) for k, val in _PARAMS.findall(cmd)}
            if op == "G92":
                # A coordinate reset never moves the nozzle on the plate.
                if "X" in d:
                    if math.isnan(x):
                        x = d["X"]
                    offset_x = x - d["X"]
                if "Y" in d:
                    if math.isnan(y):
                        y = d["Y"]
                    offset_y = y - d["Y"]
                e = d.get("E", e)
                continue
            a, b = x, y
            if relative:
                x += d.get("X", 0)
                y += d.get("Y", 0)
            else:
                if "X" in d:
                    x = d["X"] + offset_x
                if "Y" in d:
                    y = d["Y"] + offset_y
            if "E" not in d:
                continue
            delta = d["E"] if relative_e else d["E"] - e
            e = e + delta if relative_e else d["E"]
            if not number or wiping or delta <= 0:
                continue
            arc = op in ("G2", "G3")
            if not arc and (("X" not in d and "Y" not in d) or (a == x and b == y)):
                continue
            if feature not in _MODEL:
                if not feature.lower().startswith(_AUX):
                    issues.add(
                        "Unclassified extrusion feature: " + (feature or "missing")
                    )
                continue
            if not mode_known:
                issues.add("Missing extrusion mode, assuming absolute E")
            if "Z" in cmd:
                issues.add("Extrusion with Z motion projected onto layer")
            if not all(map(math.isfinite, (a, b, x, y, delta))):
                raise ValueError("Missing or invalid extrusion coordinates")
            w = width
            if w is None:
                issues.add("Unannotated width, using nominal profile")
                w = float(str(profile.get("line_width", 0)))
            if not math.isfinite(w) or w <= 0:
                raise ValueError("Missing or invalid extrusion width")
            if arc:
                if plane != "G17":
                    raise ValueError("Only XY extrusion arcs are supported")
                segments.extend(_arc(a, b, x, y, d, op == "G3", w))
                features.extend([feature] * (len(segments) - len(features)))
            else:
                segments.append((a, b, x, y, w))
                features.append(feature)
        if not number:
            # Start gcode sets coordinate modes. It cannot provide model paths.
            width = None
            feature = ""
            continue
        if z is None or not math.isfinite(z) or z <= previous_z:
            raise ValueError("Missing or non-monotonic nozzle layer height")
        if height is None:
            height = z - previous_z
            issues.add("Unannotated layer height inferred from Z pitch")
        if not math.isfinite(height) or height <= 0:
            raise ValueError("Invalid layer thickness")
        if abs(z - previous_z - height) > 0.001:
            issues.add("Layer annotation differs from Z pitch")
        previous_z = z
        if not segments:
            issues.add("No model extrusion in layer")
        else:
            any_model = True
        yield Layer(
            number,
            z,
            height,
            np.asarray(segments, dtype=float).reshape(-1, 5),
            tuple(features),
            tuple(sorted(issues)),
        )
    if not any_model:
        raise ValueError("No model extrusion in the sliced archive")


def read_layers(archive: Path, *, expected_sha256=None):
    """Yield model layers in order. Consume fully to validate the entire plate.

    Verify the same G-code + settings digest as printing.inspect_slice before
    yielding any geometry. Missing metadata or unsupported commands cannot
    establish local path coverage. Surface warnings and reject invalid paths.
    """
    try:
        with zipfile.ZipFile(archive) as job:
            commands = [f for f in job.infolist() if f.filename.endswith(".gcode")]
            if len(commands) != 1:
                raise ValueError("Expected one plate toolpath in the sliced archive")
            gcode = job.read(commands[0])
            settings = job.read("Metadata/project_settings.config")
    except (zipfile.BadZipFile, KeyError, OSError) as exc:
        raise ValueError(f"Unreadable sliced archive: {exc}") from exc
    digest = hashlib.sha256(gcode)
    digest.update(settings)
    if expected_sha256 is not None and digest.hexdigest() != expected_sha256:
        raise ValueError("Toolpath SHA256 does not match the slice report")
    profile = json.loads(settings)
    if not isinstance(profile, dict):
        raise ValueError("Missing Bambu project settings")  # noqa: TRY004 - malformed archive
    yield from _decode(gcode.decode("utf-8", errors="replace"), profile)
