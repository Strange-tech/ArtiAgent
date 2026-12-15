"""Optional passive C2 screenings. Never modifies the assembly or pass criteria."""
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np

from modeling.export import save
from .free import describe


def screen_environment(meshes, plan, source, out, *, fine=False,
                       inversion=True, holding=True):
    if not inversion and not holding:
        raise ValueError("Select inversion or load holding")
    spec, samples = describe(meshes, plan, source, fine, fixed_release=True)
    # At 0.24 s a dropped part can move at >2 m/s. Resolve this within
    # the existing 0.55 mm contact-band guard even in the standard pass.
    spec["dt_s"] *= 0.5
    spec.update(inversion=inversion, holding=holding,
                gravity_duration_s=0.24, hold_duration_s=0.30,
                external_torque_nm=0.001, external_force_n=0.1,
                owners={n: f["reference"] for j in spec["targets"]
                        for n, f in j["monitors"].items()})
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    save(out / "inputs.json", spec)
    np.savez(out / "mesh_samples.npz", **samples)
    sibling = Path(sys.executable).resolve().parents[2] / "mujoco/bin/python"
    python = os.environ.get("ARTIAGENT_MUJOCO_PYTHON") or (
        str(sibling) if sibling.is_file() else sys.executable)
    worker = Path(__file__).with_name("environment_trial.py")
    try:
        result = subprocess.run([python, "-I", str(worker), str(out)],
                                text=True, capture_output=True, timeout=1200)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError("Passive C2 worker timed out") from exc
    (out / "worker.log").write_text(result.stdout + result.stderr)
    if result.returncode:
        raise RuntimeError("Passive C2 worker error: " + result.stderr[-900:])
    return json.loads((out / "trials.json").read_text())
