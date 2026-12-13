"""Build a free-body contact experiment from a complete C2 assembly, in mm."""

import json
import os
import subprocess
import sys
from itertools import combinations
from pathlib import Path

import numpy as np
import trimesh

from modeling.export import save
from modeling.sandbox import IDENT

from ..fixed import groups
from ..inventory import _body_parts
from ..material import material_components
from ..solids import SurfaceDistances, overlap, solid
from ..solids import unit as direction
from .cycles import monitor_specs


def describe(meshes, plan, source, fine=False):
    if not meshes or set(meshes) != set(plan["parts"]):
        raise ValueError("All assembly solids are required")
    # Association with a source link does not weld a connector to that link.
    if any(not IDENT.fullmatch(n) for n in meshes):
        raise ValueError("Invalid solid name")
    fasteners = {step["part"] for step in plan["assembly"] if "thread" in step}
    fasteners.update(pin["part"] for pin in plan.get("pins", []))
    by_link = {}
    main = None
    for link, aliases in groups(source, plan).items():
        names = [
            n
            for n, owner in plan["parts"].items()
            if owner == link and n not in fasteners
        ]
        if len(names) > 1:
            # Use the same envelope match as C2's connector inventory. Never
            # drive the largest solid by default, or weld the other candidates.
            if not any(
                "bounds_mm" in visual
                for alias in aliases
                for visual in source["links"][alias].get("visuals", [])
            ):
                raise ValueError(f"Ambiguous physical body for {link}: no source bounds")
            if main is None:
                issues = []
                main = _body_parts(meshes, plan, source, fasteners, issues)
                if issues:
                    raise ValueError("Ambiguous physical body: " + "; ".join(issues))
            names = [main[link]]
        if len(names) != 1:
            raise ValueError(f"Ambiguous physical body for {link}: {names}")
        by_link.update(dict.fromkeys(aliases, names[0]))
    roots = set(source["links"]) - {j["child"] for j in source["joints"]}
    if len(roots) != 1:
        raise ValueError("Expected a single fixed base")
    root = by_link[roots.pop()]
    targets = []
    for joint in source["joints"]:
        kind = joint["type"]
        parent, child = (by_link[joint[k]] for k in ("parent", "child"))
        if kind == "fixed" and parent == child:
            continue
        if (
            np.asarray(joint["origin_mm"]).shape != (3,)
            or not np.isfinite(joint["origin_mm"]).all()
        ):
            raise ValueError("Expected a finite pivot")
        if kind not in ("revolute", "continuous", "prismatic") or parent == child:
            raise ValueError(f"Unsupported physical mapping: {joint['name']}")
        low, high = joint["limits"]
        if kind == "continuous":
            low, high = 0.0, np.pi * 2
        if not (np.isfinite([low, high]).all() and low <= 0 <= high and low < high):
            raise ValueError("Expected a nonempty target including the input pose")
        targets.append(
            dict(
                name=joint["name"],
                parent=parent,
                child=child,
                axis=direction(joint["axis"]).tolist(),
                origin_mm=joint["origin_mm"],
                limits=[low, high],
                type=kind,
            )
        )
    reached = {root}
    for _ in targets:
        reached.update(j["child"] for j in targets if j["parent"] in reached)
    if reached != set(by_link.values()) or len(targets) + 1 != len(reached):
        raise ValueError("Expected a rooted tree of source links")
    if not targets:
        raise ValueError("No movable joints")
    bodies, samples, solids = {}, {}, {}
    # Effective bulk density is uncertain. Use a documented solid PLA reference.
    density = 1260.0
    for index, (name, mesh) in enumerate(meshes.items()):
        if not mesh.is_volume:
            raise ValueError(f"{name} is not a closed oriented solid")
        solids[name] = solid(mesh)
        if len(material_components(solids[name])) != 1:
            raise ValueError(f"{name} has disconnected solids")
        com = mesh.center_mass
        # mm^3 -> m^3 and mm^5 -> m^5.
        inertia = mesh.moment_inertia * (density * 1e-15)
        random = trimesh.sample.sample_surface(
            mesh, 6500 if fine else 2500, seed=710 + index
        )[0]
        points = np.vstack((mesh.vertices, random))
        samples[f"v{index}"] = mesh.vertices - com
        samples[f"f{index}"] = mesh.faces
        samples[f"p{index}"] = points - com
        bodies[name] = dict(
            com_mm=com.tolist(),
            mass_kg=float(mesh.volume * 1e-9 * density),
            inertia=inertia.tolist(),
            samples=len(points),
            radius_mm=float(np.linalg.norm(mesh.vertices - com, axis=1).max()),
        )
    for target in targets:
        target["monitors"] = monitor_specs(plan, by_link, target, bodies)
    distance = SurfaceDistances()
    gaps = []
    for a, b in combinations(meshes, 2):
        if overlap(solids[a], solids[b]) > 1e-7:
            raise ValueError(f"Initial penetration between {a} and {b}")
        gaps.append(distance.gap(solids[a], solids[b]))
    if min(gaps) <= 1e-7:
        raise ValueError(
            "Initial touching or intersecting mesh surfaces require a contact fit model"
        )
    # Narrow clearances need shorter steps. Keep the penetration guard unchanged.
    dt = (0.0002 if fine else 0.0004) * (0.5 if min(gaps) < 0.05 else 1.0)
    spec = dict(
        fixture=root,
        bodies=bodies,
        targets=targets,
        density_kg_m3=density,
        friction=0.25,
        gravity_m_s2=[0, 0, -9.81],
        dt_s=dt,
        min_initial_gap_mm=min(gaps),
        fine=fine,
    )
    return spec, samples


def screen(meshes, plan, source, out, *, fine=False, drive_past_s=0.0,
           cycles=1, bidirectional=False):
    if type(cycles) is not int or cycles < 1 or type(bidirectional) is not bool:
        raise ValueError("Expected a positive integer cycle count and a boolean direction flag")
    if not 0 <= drive_past_s <= 1:
        raise ValueError("Continuation time must lie in [0,1] seconds")
    spec, samples = describe(meshes, plan, source, fine)
    spec["drive_past_s"] = drive_past_s
    spec.update(cycles=cycles, bidirectional=bidirectional)
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    save(out / "inputs.json", spec)
    np.savez(out / "mesh_samples.npz", **samples)
    sibling = Path(sys.executable).resolve().parents[2] / "mujoco/bin/python"
    python = os.getenv("ARTIAGENT_MUJOCO_PYTHON") or (
        str(sibling) if sibling.is_file() else sys.executable
    )
    try:
        run = subprocess.run(
            [python, "-I", str(Path(__file__).with_name("free_trial.py")), str(out)],
            capture_output=True,
            text=True,
            timeout=max(1, int(os.getenv("ARTIAGENT_DRIVE_TIMEOUT_S", "900"))),
        )
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError("Free-body simulation timed out") from exc
    (out / "worker.log").write_text(run.stdout + run.stderr)
    if run.returncode:
        raise RuntimeError(
            f"MuJoCo worker exited {run.returncode}: {run.stderr[-800:]}"
        )
    return json.loads((out / "trials.json").read_text())
