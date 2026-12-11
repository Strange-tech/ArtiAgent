"""Separate optional dynamics evidence from geometric acceptance."""

import json
import os
import subprocess
import sys
from pathlib import Path


def physical_evidence():
    return dict(
        status="unknown",
        reason="No dynamics trial in this build. Run simulate separately with explicit collision proxies and loads.",
    )


def trial(spec):
    sibling = Path(sys.executable).resolve().parents[2] / "mujoco/bin/python"
    python = os.environ.get(
        "ARTIAGENT_MUJOCO_PYTHON", str(sibling) if sibling.is_file() else sys.executable
    )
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
