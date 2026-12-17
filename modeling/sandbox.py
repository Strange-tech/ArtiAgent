"""Host boundary for model-only native Blender. Never import a candidate here."""

import ast
import json
import re
import shutil
import stat
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent

IDENT = re.compile(r"[A-Za-z_][A-Za-z_0-9]{0,60}")
MAX_BYTES = 32 * 1024**2


def inspect_design(code, mode="bpy"):
    """Contract lint for useful errors. OS isolation is mandatory even after lint."""
    if mode != "bpy" or not isinstance(code, str) or len(code.encode()) > 500000:
        raise ValueError("Expected native modeling source under 500 KB")
    try:
        tree = ast.parse(code)
    except SyntaxError as e:
        raise ValueError(str(e)) from e
    allowed = {
        "bpy",
        "bmesh",
        "math",
        "mathutils",
        "itertools",
        "functools",
        "collections",
    }
    blocked = set(
        "open exec eval compile input globals locals vars getattr setattr delattr breakpoint "
        "handlers drivers driver_add load save_as_mainfile libraries scripts wm preferences "
        "verify validate_design run_tests simulate audit subprocess BOSL".split()
    )
    for n in ast.walk(tree):
        if isinstance(n, (ast.Import, ast.ImportFrom)):
            names = (
                [n.module]
                if isinstance(n, ast.ImportFrom)
                else [a.name for a in n.names]
            )
            if getattr(n, "level", 0) or any(
                not s or s.split(".")[0] not in allowed for s in names
            ):
                raise ValueError(f"Model imports only: {sorted(allowed)}")
        name = (
            n.id
            if isinstance(n, ast.Name)
            else n.attr
            if isinstance(n, ast.Attribute)
            else n.name
            if isinstance(n, (ast.FunctionDef, ast.alias))
            else ""
        )
        if name.startswith("__") or name in blocked:
            raise ValueError(f"Not a modeling operation: {name}")
    if not any(isinstance(n, ast.FunctionDef) and n.name == "build" for n in tree.body):
        raise ValueError("Define build(part) returning a Blender mesh object")


def policy(root, binary):
    # No default permissions, network, process fork, general IPC, user files,
    # arbitrary device access or directory writes. Output inode already exists.
    q = lambda p: json.dumps(str(p))
    app = Path(binary).resolve().parents[1]
    if app.name != "Contents" or app.parent.suffix != ".app":
        raise RuntimeError("Native mode requires a trusted Blender macOS app bundle")
    return f"""(version 1)
(deny default)
(allow process-exec (literal {q(binary)}))
(allow sysctl-read iokit-open)
(allow mach-lookup (global-name "com.apple.MTLCompilerService")
 (global-name "com.apple.cfprefsd.daemon") (global-name "com.apple.system.logger"))
(allow file-read* file-map-executable
 (subpath "/System/Library") (subpath "/usr/lib") (subpath {q(app.parent)}))
(allow file-read* (literal "/") (literal "/dev/null") (literal "/dev/random")
 (literal "/dev/urandom") (subpath {q(root)}))
(allow file-write-data (literal {q(root / "result.stl")}))
"""


def supported():
    return sys.platform == "win32" or (
        sys.platform == "darwin" and Path("/usr/bin/sandbox-exec").is_file()
    )


def isolated(root, timeout=180, *, events=None):
    if not supported():
        raise RuntimeError(
            "No supported native sandbox. Refusing unconfined execution."
        )
    root = root.resolve()
    from .blender import executable

    binary = executable()
    result = root / "result.stl"
    result.touch(exist_ok=False)
    cmd = [
        binary,
        "-b",
        "--factory-startup",
        "--disable-autoexec",
        "--offline-mode",
        "-t",
        "2",
        "--python-exit-code",
        "1",
        "--python",
        str(root / "worker.py"),
    ]
    env = dict(
        HOME=str(root),
        TMPDIR=str(root),
        PATH="/usr/bin:/bin",
        LANG="en_US.UTF-8",
        PYTHONDONTWRITEBYTECODE="1",
        OPENBLAS_NUM_THREADS="1",
    )
    with tempfile.TemporaryFile() as log:
        if sys.platform == "win32":
            from ._windows import run

            try:
                returncode = run(cmd, root, log, timeout, MAX_BYTES)
            except (OSError, subprocess.CalledProcessError) as exc:
                raise RuntimeError(
                    "Windows Blender isolation failed. Check AppContainer support, "
                    "NTFS temporary directory permissions and the Blender installation. "
                    f"Refusing unconfined execution. {exc}"
                ) from exc
        else:
            returncode = subprocess.run(
                ["/usr/bin/sandbox-exec", "-p", policy(root, binary), *cmd],
                cwd=root,
                env=env,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
                close_fds=True,
                timeout=timeout,
            ).returncode
        if events is not None:
            from synthesis.boolean_trace import collect

            events.extend(collect(log))
        log.seek(0, 2)
        log.seek(max(0, log.tell() - 3500))
        tail = log.read().decode("utf8", "replace")
    if returncode:
        raise RuntimeError(f"Isolated Blender exit {returncode}: {tail}")
    return tail


def triangles(path):
    """Admit bounded binary triangle coordinates only. Discard all other metadata."""
    st = path.lstat()
    if (
        not stat.S_ISREG(st.st_mode)
        or st.st_nlink != 1
        or not 134 <= st.st_size <= MAX_BYTES
    ):
        raise ValueError("No regular bounded binary mesh returned")
    raw = path.read_bytes()
    (n,) = struct.unpack_from("<I", raw, 80)
    if len(raw) != 84 + n * 50:
        raise ValueError("Invalid binary STL length")
    import numpy as np

    a = np.frombuffer(
        raw, dtype=[("xyz", "<f4", (4, 3)), ("extra", "<u2")], offset=84
    ).copy()
    if not np.all(np.abs(a["xyz"][:, 1:]) <= 100000):
        raise ValueError("Invalid or unbounded geometry")
    a["xyz"][:, 0] = 0
    a["extra"] = 0
    return bytes(80) + struct.pack("<I", n) + a.tobytes()


def run_part(code, name, assets, target, *, draft=False):
    """Compile the candidate only inside OS isolation. Admit sanitized triangles."""
    if not isinstance(name, str) or not IDENT.fullmatch(name):
        raise ValueError("Invalid part name")
    inspect_design(code)
    with tempfile.TemporaryDirectory(prefix="aa-native-") as d:
        root = Path(d).resolve()
        inputs = root / "inputs"
        inputs.mkdir()
        for key, path in assets.items():
            if not isinstance(key, str) or not IDENT.fullmatch(key):
                raise ValueError("Invalid asset name")
            shutil.copyfile(path, inputs / (key + ".stl"))
        shutil.copyfile(HERE / "_worker.py", root / "worker.py")
        shutil.copyfile(
            HERE.parent / "synthesis/_boolean_probe.py", root / "_boolean_probe.py"
        )
        (root / "candidate.py").write_text(code, encoding="utf-8", newline="\n")
        (root / "part.txt").write_text(name)
        if draft:
            (root / "draft").touch()
        events = []
        try:
            log = isolated(root, events=events)
        except RuntimeError as exc:
            if events and events[-1].get("stopped"):
                raise ValueError("C1 stopped at a source UNION which left empty or planar geometry") from exc
            raise
        finally:
            if events:
                target.with_suffix(".booleans.json").write_text(
                    json.dumps(events, allow_nan=False, indent=2) + "\n"
                )
        target.with_suffix(".native.log").write_text(log, encoding="utf-8")
        target.write_bytes(triangles(root / "result.stl"))
