"""Silent, fixed-camera replay of archived C2 MuJoCo trials. No simulation runs here."""

import ctypes as ct
import json
import shutil
import subprocess
import sys
import tempfile
from contextlib import contextmanager
from functools import lru_cache
from pathlib import Path

import numpy as np
from PIL import Image, ImageColor, ImageDraw, ImageFont

from modeling.presentation import COLORS
from modeling.sandbox import HERE, IDENT, triangles
from ..mechanism_trace import _poses

FPS = 24
WIDTH, HEIGHT = 1280, 720
VIEW = 806


@contextmanager
def _raster():
    """Build only the shipped renderer, outside the candidate's workspace."""
    with tempfile.TemporaryDirectory(prefix="artiagent-replay-") as folder:
        windows = sys.platform == "win32"
        libpath = Path(folder) / ("raster.dll" if windows else "raster.so")
        flags = ["-shared", "-static"] if windows else [
            "-fPIC", "-dynamiclib" if sys.platform == "darwin" else "-shared"
        ]
        proc = subprocess.run(
            ["c++", "-std=c++17", "-O3", *flags, str(HERE / "_replay_raster.cpp"), "-o", str(libpath)],
            cwd=folder, stdin=subprocess.DEVNULL, capture_output=True, timeout=90,
        )
        if proc.returncode:
            raise RuntimeError("Replay renderer build failed " + proc.stderr.decode(errors="replace")[-800:])
        lib = ct.CDLL(str(libpath))
        draw = lib.draw_part
        draw.restype = None
        ptr = ct.c_void_p
        draw.argtypes = [ct.c_int, ct.c_int, ptr, ptr, ct.c_int, ptr, ptr, ptr]
        try:
            yield draw
        finally:
            if windows:
                from _ctypes import FreeLibrary
                FreeLibrary(lib._handle)


def _samples(trial, names):
    """Use complete recorded frames nearest the video clock, including both endpoints."""
    trace = trial["trace"]
    times = np.asarray([frame["t"] for frame in trace], float)
    if len(times) < 2 or times.ndim != 1 or not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
        raise ValueError("Expected at least two poses with increasing simulation times")
    if any(frame["poses"].keys() != names for frame in trace):
        raise ValueError("Incomplete body set in simulation trace")
    count = max(2, round((times[-1] - times[0]) * FPS))
    clock = np.linspace(times[0], times[-1], count)
    indices = np.searchsorted((times[:-1] + times[1:]) / 2, clock)
    matrices = {}
    for name in names:
        # Free trials store [t_xyz_mm, quaternion_wxyz]. The translation already
        # accounts for the center of mass, including on the fixed body.
        shifts, rotations = _poses(trace, name)
        matrices[name] = np.concatenate((rotations[indices].as_matrix(), shifts[indices, :, None]), axis=2)
    return [trace[i] for i in indices], matrices


def _camera(meshes, clips):
    """Fit all recorded directions to the same orthographic projection."""
    eye = np.array([.68, -1., .48])
    eye /= np.linalg.norm(eye)
    right = np.cross([0, 0, 1], eye)
    right /= np.linalg.norm(right)
    basis = np.stack((right, np.cross(right, eye), eye))
    bounds = []
    for name, mesh in meshes.items():
        corners = np.array(np.meshgrid(*zip(mesh.min(0), mesh.max(0)))).reshape(3, -1)
        for _, poses in clips:
            projected = basis @ poses[name] @ np.vstack((corners, np.ones(8)))
            bounds.extend((projected.min(axis=(0, 2)), projected.max(axis=(0, 2))))
    limits = np.array(bounds)
    center = (limits.min(0) + limits.max(0)) / 2
    scale = 1.80 / max(np.ptp(limits[:, 0]) / VIEW, np.ptp(limits[:, 1]) / HEIGHT, 1e-9)
    return basis * scale, np.array([VIEW, HEIGHT, 0]) - center * scale


@lru_cache(maxsize=16)
def _font(size, bold=False):
    for face in (("segoeuib.ttf", "DejaVuSans-Bold.ttf") if bold else ("segoeui.ttf", "DejaVuSans.ttf")):
        try:
            return ImageFont.truetype(face, size)
        except OSError:
            pass
    return ImageFont.load_default(size=size)


def _panel(trial, index, total, frames):
    """Timeline and recorded driver reading. Each trial has a fresh clock."""
    bg = Image.new("RGB", (WIDTH - VIEW, HEIGHT), "white")
    pen = ImageDraw.Draw(bg)
    ink, muted, accent = "#13344A", "#526A7D", "#087E72"
    pen.rectangle((44, 60, 49, 82), fill=accent)
    pen.text((64, 55), "C2   /   MuJoCo replay", fill=ink, font=_font(21, True))
    pen.text((44, 125), f"TRIAL  {index:02d}  /  {total:02d}", fill=muted, font=_font(17, True))
    pen.text((42, 151), trial["joint"][:19], fill=ink, font=_font(36, True))
    pen.text((44, 207), "Initial direction    " + trial["direction"][:18], fill=muted, font=_font(20))
    pen.text((44, 277), "SIMULATION TIME", fill=muted, font=_font(16, True))
    start, end = frames[0]["t"], frames[-1]["t"]
    pen.rectangle((44, 374, 424, 379), fill="#DCE6EB")
    pen.text((44, 417), "DRIVER POSITION", fill=muted, font=_font(16, True))
    pen.line((44, 535, 424, 535), fill="#DCE6EB", width=2)
    pen.text((44, 561), "TRIAL OUTCOME", fill=muted, font=_font(16, True))
    state = trial["outcome"].capitalize()
    if (trial.get("termination") or {}).get("kind") == "timeout":
        state += "  /  Time limit"
    pen.text((44, 588), state, fill=accent if state == "Traversed" else "#AD580C", font=_font(23, True))
    cycles = f"{trial['cycles_completed']} of {trial['cycles_requested']} cycles completed"
    pen.text((44, 632), cycles, fill=muted, font=_font(19))

    def at(frame):
        image = bg.copy()
        draw = ImageDraw.Draw(image)
        t = frame["t"]
        draw.text((42, 300), f"{t:.2f}  /  {end:.2f} s", fill=ink, font=_font(32, True))
        x = round(44 + 380 * (t-start) / (end-start))
        draw.rectangle((44, 374, x, 379), fill=accent)
        draw.ellipse((x-6, 370, x+6, 382), fill=accent)
        values = np.atleast_1d(frame["q"])
        units = trial.get("units") or [trial["unit"]]
        reading = "   ".join(f"{q:+.1f} {unit}" for q, unit in zip(values, units, strict=True))
        draw.text((42, 446), reading, fill=ink, font=_font(min(32, max(12, 590//len(reading))), True))
        return image
    return at


def _render(draw, meshes, clips, trials):
    basis, offset = _camera(meshes, clips)
    colors = [np.array(ImageColor.getrgb(COLORS[i % len(COLORS)]), np.uint8) for i in range(len(meshes))]
    background = np.full((2*HEIGHT, 2*VIEW, 3), (243, 247, 250), np.uint8)
    pixels = np.empty_like(background)
    depth = np.empty(pixels.shape[:2], np.float32)
    canvas = Image.new("RGB", (WIDTH, HEIGHT))
    for index, (trial, (frames, poses)) in enumerate(zip(trials, clips), 1):
        panel = _panel(trial, index, len(clips), frames)
        for k, frame in enumerate(frames):
            np.copyto(pixels, background)
            depth.fill(-np.inf)
            for (name, vertices), color in zip(meshes.items(), colors):
                matrix = basis @ poses[name][k]
                matrix[:, 3] += offset
                draw(2*VIEW, 2*HEIGHT, pixels.ctypes.data, depth.ctypes.data, len(vertices)//3,
                     vertices.ctypes.data, matrix.ctypes.data, color.ctypes.data)
            canvas.paste(Image.fromarray(pixels).resize((VIEW, HEIGHT), Image.Resampling.BOX))
            canvas.paste(panel(frame), (VIEW, 0))
            yield canvas.tobytes()


def write_video(build: Path, output: Path) -> dict:
    """Encode saved poses in a new file in the host's staging directory."""
    def read(path):
        return json.loads((build / path).read_text(encoding="utf-8"))

    spec = read("dynamics/inputs.json")
    record = read("dynamics/trials.json")
    names = read("plan.json")["parts"].keys()
    trials = record["trials"]
    if (not trials or spec["bodies"].keys() != names or spec["fixture"] not in names
            or record["fixture"] != spec["fixture"]):
        raise ValueError("Missing simulation trials or inconsistent assembly")
    meshes = {}
    for name in names:
        if not IDENT.fullmatch(name):
            raise ValueError("Invalid replay part name")
        raw = triangles(build / (name + ".stl"))
        faces = np.frombuffer(raw, dtype=[("normal", "<3f"), ("xyz", "<f4", (3, 3)), ("tag", "<u2")], offset=84)
        meshes[name] = np.ascontiguousarray(faces["xyz"].reshape(-1, 3), dtype=np.float32)
    clips = [_samples(t, names) for t in trials]
    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        raise FileNotFoundError("Install FFmpeg with libx264 and add ffmpeg to PATH")
    cmd = [ffmpeg, "-nostdin", "-hide_banner", "-loglevel", "error", "-n",
           "-f", "rawvideo", "-pixel_format", "rgb24", "-video_size", f"{WIDTH}x{HEIGHT}",
           "-framerate", str(FPS), "-i", "pipe:0", "-an", "-c:v", "libx264", "-preset", "veryfast",
           "-crf", "17", "-pix_fmt", "yuv420p", "-movflags", "+faststart", "-f", "mp4", str(output.resolve())]
    if output.exists():
        raise FileExistsError(output)
    with _raster() as draw, tempfile.TemporaryFile() as errors:
        with subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=errors) as pipe:
            try:
                for frame in _render(draw, meshes, clips, trials):
                    pipe.stdin.write(frame)
            except BrokenPipeError:
                # Wait for the encoder so we can surface the actionable diagnostic.
                pass
        if pipe.returncode:
            errors.seek(0)
            raise RuntimeError("FFmpeg failed " + errors.read().decode(errors="replace")[-800:])
    return dict(engine=record["engine"], fps=FPS, frames=sum(len(frames) for frames, _ in clips),
                trials=[dict(joint=t["joint"], direction=t["direction"], outcome=t["outcome"],
                             reason=t.get("reason"), duration_s=t["trace"][-1]["t"]-t["trace"][0]["t"])
                        for t in trials])
