"""C2 clearance sensitivity of the actual solids on the prescribed paths.

An outward normal error e on *both* parts consumes 2e of Euclidean
separation. For disjoint solids this is the exact first intersection of
their isotropic dilations. Sampling gives an upper bound on the smallest
error that closes a gap somewhere, never a certified working tolerance.
"""

import math
from itertools import combinations

import fcl
import numpy as np
from trimesh import transformations as tf

from .finite_motion.search import group
from .manufacturing.route import groups
from .material import material_components
from .routes import segment
from .solids import SurfaceDistances, solid, unit
from .thread_motion import screw_path


_EPS_MM = 1e-6  # Numerical tie band for an offset touching a triangle.


def _poses(transform, count):
    for k in range(count + 1):
        fraction = k / count
        yield transform(fraction), fraction


class _Measurements:
    def __init__(self, meshes):
        self.meshes = meshes
        self.solids = {}
        for name, mesh in meshes.items():
            if not mesh.is_volume:
                raise ValueError(f"Expected closed solid for {name}")
            body = solid(mesh)
            if len(material_components(body)) != 1:
                raise ValueError(f"Disconnected material in {name}")
            self.solids[name] = body
        self.tree = SurfaceDistances()
        self.static = {
            n: fcl.CollisionObject(self.tree.model(body))
            for n, body in self.solids.items()
        }
        self.results = {stage: {} for stage in ("rest", "motion", "assembly")}

    def measure(self, stage, moving, fixed, pose, **sample):
        rotation, shift = pose[:3, :3].copy(), pose[:3, 3].copy()
        transform = fcl.Transform(rotation, shift)
        for a in sorted(moving):
            obj = fcl.CollisionObject(self.tree.model(self.solids[a]), transform)
            v = self.meshes[a].vertices.view(np.ndarray) @ rotation.T + shift
            lo, hi = v.min(axis=0), v.max(axis=0)
            for b in sorted(fixed):
                answer = fcl.DistanceResult()
                gap = fcl.distance(
                    obj, self.static[b], fcl.DistanceRequest(enable_nearest_points=True), answer
                )
                if not math.isfinite(gap) or gap >= np.finfo(float).max:
                    raise ValueError(f"Invalid distance between {a} and {b}")
                # Disjoint boundaries do not imply disjoint materials. For
                # connected solids with separated surfaces, intersection
                # requires one outer boundary to enclose the other.
                bl, bh = self.meshes[b].bounds
                nested = ((np.all(lo >= bl - _EPS_MM) and np.all(hi <= bh + _EPS_MM))
                          or (np.all(bl >= lo - _EPS_MM) and np.all(bh <= hi + _EPS_MM)))
                volume = 0.0
                if gap <= _EPS_MM or nested:
                    cut = self.solids[a].transform(pose[:3]) ^ self.solids[b]
                    volume = float(cut.volume())
                    if cut.status().name != "NoError" or not math.isfinite(volume):
                        raise ValueError(f"Invalid material intersection for {a} and {b}")
                overlap = volume > 1e-7
                distance = 0.0 if overlap else max(0.0, float(gap))
                rows = self.results[stage]
                key = (sample.get("joint"), sample.get("step"), sample.get("path"), a, b)
                previous = rows.get(key)
                if previous:
                    previous["samples"] += 1
                    if (distance, -volume) >= (previous["gap_mm"], -previous["overlap_mm3"]):
                        continue
                points = np.asarray(answer.nearest_points)
                witness = None
                if (not overlap and gap >= 0 and points.shape == (2, 3)
                        and np.isfinite(points).all()
                        and abs(np.linalg.norm(points[0] - points[1]) - gap) < _EPS_MM):
                    witness = points.tolist()
                rows[key] = dict(
                    stage=stage, parts=[a, b], gap_mm=distance, nearest_points_mm=witness,
                    overlap_mm3=max(0.0, volume), pose=pose.tolist(),
                    samples=previous["samples"] if previous else 1, **sample,
                )

    def motion(self, plan, source):
        for j in source["joints"]:
            if j["type"] == "fixed":
                continue
            if j["type"] not in ("prismatic", "revolute", "continuous"):
                raise ValueError(f"Unsupported motion {j['type']}")
            moving = group(plan, source, j, None)
            fixed = set(self.solids) - moving
            pivot, axis = np.asarray(j["origin_mm"]), unit(j["axis"])
            linear = j["type"] == "prismatic"
            lo, hi = (0., math.tau) if j["type"] == "continuous" else j["limits"]
            if not (math.isfinite(lo) and math.isfinite(hi) and hi > lo):
                raise ValueError("Invalid motion limits")
            count = min(144, max(24, math.ceil((hi - lo) / (2 if linear else math.pi / 36))))
            for q in np.linspace(lo, hi, count + 1):
                pose = tf.translation_matrix(axis * q) if linear else tf.rotation_matrix(q, axis, pivot)
                self.measure("motion", moving, fixed, pose, joint=j["name"],
                             position=float(q if linear else math.degrees(q)),
                             unit="mm" if linear else "deg")

    def assembly(self, plan):
        units = groups(plan)
        steps = plan.get("assembly", [])
        if sorted(n for s in steps for n in units.get(s["part"], [s["part"]])) != sorted(self.solids):
            raise ValueError("Missing or incomplete assembly sequence")
        installed = []
        for index, step in enumerate(steps, 1):
            part = step["part"]
            moving = units.get(part, [part])
            if not installed:
                if "thread" in step:
                    raise ValueError("No installed receiver")
                installed.extend(moving)
                continue
            if step.get("auto_route") and "route" not in step:
                raise ValueError("Replay requires an explicit route for auto-routed installation")
            start = np.eye(4)
            outward = -unit(step["insert"])
            if "thread" in step:
                if len(moving) > 1 or step["thread"]["receiver"] not in installed:
                    raise ValueError("Unsupported screw group or uninstalled receiver")
                _, path, _ = screw_path(step, self.meshes[part].vertices)
                turns = step["thread"]["turns"]
                for pose, f in _poses(path, min(256, max(24, math.ceil(turns * 12)))):
                    self.measure("assembly", moving, installed, pose, path="helix", step=index,
                                 reverse_fraction=f, reverse_turns=float(f * turns))
                start = path(1)
            if "route" in step:
                route = step["route"]
                if len(route["segments"]) > 24:
                    raise ValueError("Too many approach segments")
                for i, item in enumerate(route["segments"]):
                    path, _ = segment(self.solids[part].transform(start[:3]), item)
                    for pose, f in _poses(path, 24):
                        self.measure("assembly", moving, installed, pose @ start,
                                     path=f"segment-{i}", step=index, reverse_fraction=f)
                    start = path(1) @ start
                outward = unit(route["exit"])
            # Extend the outer approach until the moving unit is past every
            # installed body along the exit direction, as in withdraw().
            outer = max(float((self.meshes[b].vertices @ outward).max()) for b in installed)
            inner = min(float((self.meshes[a].vertices @ (start[:3, :3].T @ outward)).min()
                              + start[:3, 3] @ outward) for a in moving)
            travel = max(0., outer - inner) + 1.
            for distance in np.linspace(0., travel, 33):
                pose = tf.translation_matrix(outward * distance) @ start
                self.measure("assembly", moving, installed, pose, path="approach",
                             step=index, reverse_mm=float(distance))
            installed.extend(moving)


def _worst(rows):
    return min(rows, key=lambda r: (r["gap_mm"], -r["overlap_mm3"]), default=None)


def _scenario(witness, offset, complete):
    margin, outcome = None, "unknown"
    if witness is not None:
        gap = witness["gap_mm"]
        if offset > 0 or (gap > 0 and witness["overlap_mm3"] <= 1e-7):
            margin = gap - 2 * offset
            if offset < 0:
                outcome = "looser" if complete else "unknown"
            elif margin < -_EPS_MM:
                outcome = "interference"
            elif margin <= _EPS_MM:
                outcome = "marginal"
            elif complete:
                outcome = "sampled_clear"
    return dict(offset_mm=offset, bias="tight" if offset > 0 else "loose",
                margin_mm=margin, outcome=outcome)


def evaluate_tolerance(meshes, plan, source, offsets_mm=(0.05, 0.10, 0.15)):
    """Read-only deterministic stress scenarios in mm. No print-success score."""
    offsets = tuple(offsets_mm)
    if not offsets or any(type(x) not in (float, int) or not 0 < x < math.inf for x in offsets):
        raise ValueError("Supply finite positive per-surface offset magnitudes in mm")
    signed = [sign * float(x) for x in sorted(set(offsets)) for sign in (1, -1)]
    if set(meshes) != set(plan["parts"]) or len(meshes) < 2:
        raise ValueError("All assembled solids are required")
    query = _Measurements(meshes)
    for a, b in combinations(sorted(meshes), 2):
        query.measure("rest", [a], [b], np.eye(4))
    errors = {}
    for stage, action in (("motion", query.motion), ("assembly", query.assembly)):
        try:
            action(plan, source) if stage == "motion" else action(plan)
        except (ValueError, KeyError, IndexError, TypeError) as exc:
            errors[stage] = str(exc)
    stages = {}
    for name, pairs in query.results.items():
        rows = list(pairs.values())
        minimum = _worst(rows)
        valid = name not in errors
        stages[name] = dict(
            status=("measured" if rows else "not_applicable") if valid else "unknown",
            reason=errors.get(name), min_gap_mm=minimum["gap_mm"] if minimum else None,
            samples=sum(r["samples"] for r in rows), witness=minimum, pairs=rows,
            scenarios=[_scenario(minimum, e, valid) for e in signed] if rows else [],
        )
    witness = _worst(r for stage in stages.values() for r in stage["pairs"])
    gap = witness["gap_mm"]
    return dict(
        status="partial" if errors else "measured", min_gap_mm=gap,
        critical_offset_mm=gap / 2, witness=witness,
        scenarios=[_scenario(witness, e, not errors) for e in signed],
        stages=stages, missing=errors,
        scope=(
            "Uniform outward material bias on each surface consumes twice that separation. "
            "Negative offsets give a local opening estimate only, without checking erosion, "
            "loss of engagement or retention. A negative tight margin identifies an interfering "
            "pose, not penetration depth. Critical offset is a sampled upper bound on first "
            "contact for these prescribed paths, not an allowable tolerance or measured printer error. "
            "Independent joint sweeps, other joints at rest. Reversed assembly steps against "
            "already installed units. No continuous clearance certification or release test."
        ),
    )
