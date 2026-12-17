"""Separate optional dynamics evidence from geometric acceptance."""

import importlib.util
import json
import os
import subprocess
import sys
from pathlib import Path


def physical_evidence():
    return dict(
        status="unknown",
        reason="No free-body trial. Use full verify or c2-evaluate --dynamics on a complete assembly.",
    )


def mujoco_python(*, available_only=False):
    """Prefer the configured worker, then a sibling environment, then this Python."""
    configured = os.getenv("ARTIAGENT_MUJOCO_PYTHON")
    if configured:
        return configured
    executable = "python.exe" if sys.platform == "win32" else "bin/python"
    sibling = Path(sys.prefix).parent / "mujoco" / executable
    if sibling.is_file():
        return str(sibling)
    if available_only and importlib.util.find_spec("mujoco") is None:
        return None
    return sys.executable


def trial(spec):
    python = mujoco_python()
    proc = subprocess.run(
        [python, "-I", str(Path(__file__).with_name("trial.py"))],
        input=json.dumps(spec, allow_nan=False),
        text=True,
        capture_output=True,
        timeout=180,
    )
    if proc.returncode:
        raise RuntimeError(
            "MuJoCo trial unavailable or invalid. Check ARTIAGENT_MUJOCO_PYTHON. "
            + proc.stderr[-900:]
        )
    return json.loads(proc.stdout)


def full_evidence(meshes, plan, source, out, previous, *, mechanisms=()):
    """Summary for the full C2 report. Traces remain in the build, not the prompt."""
    mode = os.getenv("ARTIAGENT_FREE_DYNAMICS", "1")
    if mode == "0" or not any(j["type"] != "fixed" for j in source["joints"]):
        return previous
    from .free import screen

    try:
        if mode == "adaptive":
            from .local_screen import adaptive_screen
            result = adaptive_screen(meshes, plan, source, out / "adaptive", mechanisms=mechanisms)
            if "screens" in previous:
                result["screens"] = previous["screens"]
            return result
        if mode not in ("1", "fine"):
            raise ValueError("ARTIAGENT_FREE_DYNAMICS must be 1, fine, adaptive or 0")
        cycles = int(os.getenv("ARTIAGENT_DYNAMICS_CYCLES", "3"))
        if cycles < 1:
            raise ValueError("ARTIAGENT_DYNAMICS_CYCLES must be positive")
        result = screen(
            meshes, plan, source, out / "dynamics", fine=mode == "fine",
            cycles=cycles, bidirectional=True,
            **({"mechanisms":mechanisms} if mechanisms else {}),
        )
        result["trials"] = [
            {k: v for k, v in t.items() if k != "trace"} for t in result["trials"]
        ]
        result["evidence"] = "dynamics/trials.json"
    except (
        OSError,
        ImportError,
        ValueError,
        KeyError,
        TypeError,
        RuntimeError,
        IndexError,
    ) as exc:
        result = dict(status="unknown", reason=str(exc))
    if "screens" in previous:
        result["screens"] = previous["screens"]
    return result
