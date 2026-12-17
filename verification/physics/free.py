"""Build a free-body contact experiment from a complete C2 assembly, in mm."""

import json
import os
import subprocess
from itertools import combinations
from pathlib import Path

import numpy as np
import trimesh

from modeling.export import save
from synthesis.dof import MULTI, validate_chart
from modeling.sandbox import IDENT

from ..fixed import groups
from ..inventory import _body_parts
from ..material import material_components
from ..solids import SurfaceDistances, overlap, solid
from ..solids import unit as direction
from . import mujoco_python
from .cycles import monitor_specs
from .material_profile import DEFAULT_DENSITY_KG_M3, DEFAULT_FRICTION


def _edge_probes(mesh, pitch_mm):
    """Cover exposed ridges such as a slot lip between its STL vertices.

    Area sampling almost never lands on an edge. A narrow contact against
    a tilted shaft can therefore be invisible along an entire straight lip.
    Subdivide convex creases, excluding coplanar triangulation diagonals.
    """
    ridges = mesh.face_adjacency_convex & (mesh.face_adjacency_angles >= np.pi / 6)
    start, end = mesh.vertices[mesh.face_adjacency_edges[ridges]].transpose(1, 0, 2)
    delta = end - start
    spans = np.ceil(np.linalg.norm(delta, axis=1) / pitch_mm)
    if not np.isfinite(spans).all() or spans.sum() > 2_000_000:
        raise ValueError("Mesh exceeds the contact edge sampling budget")
    counts = np.maximum(0, spans.astype(np.int64) - 1)
    edges = np.repeat(np.arange(len(counts)), counts)
    last = np.cumsum(counts)
    # Vertices are already included. Generate only the interior points.
    position = np.arange(len(edges)) + 1 - (last - counts)[edges]
    return start[edges] + delta[edges] * (position / spans[edges])[:, None]


def describe(meshes, plan, source, fine=False, *, fixed_release=False):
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
    # A fixed-only release uses a single fixture and *no* dynamic joint.
    # All remaining solids (including connector hardware) have six DOFs.
    passive = bool(fixed_release and source["joints"] and
                   all(j["type"] == "fixed" for j in source["joints"]))
    targets = []
    for joint in source["joints"]:
        kind = joint["type"]
        parent, child = (by_link[joint[k]] for k in ("parent", "child"))
        if kind == "fixed" and (parent == child or passive):
            continue
        if (
            np.asarray(joint["origin_mm"]).shape != (3,)
            or not np.isfinite(joint["origin_mm"]).all()
        ):
            raise ValueError("Expected a finite pivot")
        if kind in MULTI and parent != child:
            axes, limits = validate_chart(joint)
            targets.append(dict(
                name=joint["name"], parent=parent, child=child, type=kind,
                origin_mm=joint["origin_mm"], axis=axes[-1].tolist(),
                axes=axes.tolist(), coordinate_units=joint["coordinate_units"],
                limits=limits.tolist(), stages=plan.get("joint_stages", {}).get(joint["name"], {}),
            ))
            continue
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
    if not passive and (reached != set(by_link.values()) or len(targets) + 1 != len(reached)):
        raise ValueError("Expected a rooted tree of source links")
    if not targets and not passive:
        raise ValueError("No movable joints")
    bodies, samples, solids = {}, {}, {}
    edge_pitch = 0.1 if fine else 0.2
    # Effective bulk density is uncertain. Use a documented solid PLA reference.
    material = plan.get("_snap_material", {})
    density = material.get("density_kg_m3", DEFAULT_DENSITY_KG_M3)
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
        edges = _edge_probes(mesh, edge_pitch)
        points = np.vstack((mesh.vertices, random, edges))
        samples[f"v{index}"] = mesh.vertices - com
        samples[f"f{index}"] = mesh.faces
        samples[f"p{index}"] = points - com
        bodies[name] = dict(
            com_mm=com.tolist(),
            mass_kg=float(mesh.volume * 1e-9 * density),
            inertia=inertia.tolist(),
            samples=len(points),
            edge_samples=len(edges),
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
        friction=material.get("friction", DEFAULT_FRICTION),
        gravity_m_s2=[0, 0, -9.81],
        dt_s=dt,
        min_initial_gap_mm=min(gaps),
        edge_pitch_mm=edge_pitch,
        fine=fine,
    )
    if material:
        spec["snap_material"] = material
    return spec, samples


def screen(meshes, plan, source, out, *, fine=False, drive_past_s=0.0,
           cycles=1, bidirectional=False, mechanisms=()):
    if type(cycles) is not int or cycles < 1 or type(bidirectional) is not bool:
        raise ValueError("Expected a positive integer cycle count and a boolean direction flag")
    if not 0 <= drive_past_s <= 1:
        raise ValueError("Continuation time must lie in [0,1] seconds")
    spec, samples = describe(meshes, plan, source, fine)
    spec["drive_past_s"] = drive_past_s
    spec.update(cycles=cycles, bidirectional=bidirectional)
    timeout_s = max(1, int(os.getenv("ARTIAGENT_DRIVE_TIMEOUT_S", "900")))
    if mechanisms:
        from ..mechanism import drive_settings
        spec.update(drive_settings(mechanisms, source, bidirectional=bidirectional, timeout_s=timeout_s))
    out = Path(out)
    result = run_worker(out, spec, samples, timeout_s)
    if mechanisms:
        from ..mechanism_trace import compare_trajectories
        result["drive_targets"] = spec["drive_targets"]
        result["mechanism_tracking"] = {
            g["name"]: compare_trajectories(source, g, spec, result["trials"]) for g in mechanisms
        }
        save(out / "tracking.json", result["mechanism_tracking"])
    if any("axes" in j for j in spec["targets"]):
        from .multi_trace import audit_crossings

        audit = audit_crossings(spec, result)
        save(out / "crossings.json", audit)
        result["crossings"] = audit
    return result


def run_worker(out, spec, samples, timeout_s):
    """Run the same isolated contact solver for full traversals and local probes."""
    out.mkdir(parents=True, exist_ok=False)
    save(out / "inputs.json", spec)
    np.savez(out / "mesh_samples.npz", **samples)
    python = mujoco_python()
    try:
        run = subprocess.run(
            [python, "-I", str(Path(__file__).with_name("free_trial.py")), str(out)],
            # The stdio MCP server owns its input pipe. A Windows worker that
            # inherits a pending read can block during Python initialization.
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=timeout_s,
        )
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError("Free-body simulation timed out") from exc
    (out / "worker.log").write_text(run.stdout + run.stderr)
    if run.returncode:
        raise RuntimeError(
            f"MuJoCo worker exited {run.returncode}: {run.stderr[-800:]}"
        )
    return json.loads((out / "trials.json").read_text())
