"""Measure source material in a reproducible frame at a virtual joint."""

import json
from dataclasses import dataclass

import manifold3d as md
import numpy as np

from verification.geometry import vector
from verification.material import material_components, validate_volume_bound
from verification.preflight import link_region
from verification.solids import load_volume, solid, unit


def length(x, name, *, allow_zero=False):
    if (
        type(x) not in (float, int)
        or not np.isfinite(float(x))
        or x < 0
        or (x == 0 and not allow_zero)
    ):
        raise ValueError(
            f"{name} must be a finite {'nonnegative' if allow_zero else 'positive'} number"
        )
    return float(x)


def checked(body):
    if body.status() != md.Error.NoError or not np.isfinite(body.volume()):
        raise ValueError("Solid operation failed")
    return body


@dataclass
class Neighborhood:
    joint: dict
    source: dict
    local_to_world: np.ndarray
    bodies: dict
    invalid_links: dict
    region: dict | None

    def local(self, body):
        return checked(body.transform(np.linalg.inv(self.local_to_world)[:3]))

    def metadata(self):
        return dict(
            domain="source",
            joint=self.joint["name"],
            joint_type=self.joint["type"],
            frame="Local XYZ in mm at rest. +Z follows the source axis. Matrix columns are X, Y, Z and origin in assembled coordinates.",
            local_to_world=self.local_to_world.tolist(),
            invalid_links=self.invalid_links,
            verified=False,
        )


def neighborhood(work, joint, radial=None):
    src = json.loads((work / "source.json").read_text())
    rows = [j for j in src["joints"] if j["name"] == joint]
    if len(rows) != 1:
        raise ValueError("Choose a unique source joint")
    j = rows[0]
    z = unit(j["axis"])
    x = vector(radial) if radial is not None else np.eye(3)[np.argmin(abs(z))]
    x = x - z * np.dot(x, z)
    if np.linalg.norm(x) < 1e-9:
        raise ValueError("radial must have a component perpendicular to the joint axis")
    x = unit(x)
    frame = np.eye(4)
    frame[:3, :3] = np.column_stack((x, np.cross(z, x), z))
    frame[:3, 3] = vector(j["origin_mm"])
    region = work / "edit_region.json"
    data = Neighborhood(
        j,
        src,
        frame,
        {},
        {},
        json.loads(region.read_text()) if region.exists() else None,
    )
    for name, info in src["links"].items():
        try:
            body = md.Manifold()
            for v in info["visuals"]:
                mesh, _ = load_volume(work / "inputs" / (v["module"] + ".stl"))
                validate_volume_bound(mesh)
                visual = solid(mesh)
                material_components(visual)
                body = checked(body + visual)
            if body.is_empty():
                raise ValueError("Empty source solid")
            material_components(body)
            data.bodies[name] = data.local(body)
        except (ValueError, RuntimeError, OSError) as exc:
            data.invalid_links[name] = str(exc)
    return data


def measure(data, *, radius_mm=10):
    """Clip actual stock, including solids whose original vertices all lie outside the box."""
    r = length(radius_mm, "radius_mm")
    cube = md.Manifold.cube([2 * r] * 3, center=True)
    links = {}
    for name, body in data.bodies.items():
        cut = checked(body ^ cube)
        if cut.is_empty():
            continue
        bounds = np.reshape(cut.bounding_box(), (2, 3)).tolist()
        row = dict(
            volume_mm3=float(cut.volume()),
            local_bounds_mm=bounds,
            editable_stock_mm3=None,
        )
        if data.region is not None:
            allowed = data.local(link_region(data.region, [name]))
            row["editable_stock_mm3"] = float(checked(cut ^ allowed).volume())
        links[name] = row
    return dict(
        **data.metadata(),
        half_extent_mm=r,
        links=links,
        parent=data.joint["parent"],
        child=data.joint["child"],
        scope="Stock inside the joint-centred cube. Bounds can include voids. Invalid links are omitted. Null editable volume means no region file. This query does not grant edits.",
    )
