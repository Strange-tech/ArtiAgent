"""Build local collision fields from verified meshes for a passive fastener trial.

The driven link follows the exact hinge path. Other joints are fixtured. Contact
discretization and unknown preload make these trials screening evidence only.
"""

import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import trimesh
from scipy.ndimage import distance_transform_edt

from ..finite_motion.coverage import joint_data


def field(meshes, lo, shape, h):
    from vtkmodules.util.numpy_support import (
        numpy_to_vtk,
        numpy_to_vtkIdTypeArray,
        vtk_to_numpy,
    )
    from vtkmodules.vtkCommonCore import vtkPoints
    from vtkmodules.vtkCommonDataModel import vtkCellArray, vtkPolyData
    from vtkmodules.vtkImagingStencil import (
        vtkImageStencilToImage,
        vtkPolyDataToImageStencil,
    )

    inside = np.zeros(shape, bool)
    for mesh in meshes:
        if np.any(mesh.bounds[1] < lo) or np.any(mesh.bounds[0] > lo + h * (shape - 1)):
            continue
        data = vtkPolyData()
        pts = vtkPoints()
        pts.SetData(numpy_to_vtk(np.asarray(mesh.vertices, float), deep=True))
        data.SetPoints(pts)
        cells = vtkCellArray()
        cells.SetData(
            numpy_to_vtkIdTypeArray(
                np.arange(0, mesh.faces.size + 1, 3, dtype=np.int64), deep=True
            ),
            numpy_to_vtkIdTypeArray(
                np.asarray(mesh.faces, np.int64).ravel(), deep=True
            ),
        )
        data.SetPolys(cells)
        stencil = vtkPolyDataToImageStencil()
        stencil.SetInputData(data)
        stencil.SetOutputOrigin(*lo)
        stencil.SetOutputSpacing(h, h, h)
        stencil.SetOutputWholeExtent(
            0, int(shape[0] - 1), 0, int(shape[1] - 1), 0, int(shape[2] - 1)
        )
        image = vtkImageStencilToImage()
        image.SetInputConnection(stencil.GetOutputPort())
        image.SetInsideValue(1)
        image.SetOutsideValue(0)
        image.SetOutputScalarTypeToUnsignedChar()
        image.Update()
        inside |= (
            vtk_to_numpy(image.GetOutput().GetPointData().GetScalars())
            .reshape(tuple(shape), order="F")
            .astype(bool)
        )
    if not inside.any():
        return np.full(shape, 1e4, np.float32)
    if inside.all():
        raise ValueError("No free space in contact field")
    distance = distance_transform_edt(~inside) - distance_transform_edt(inside)
    return ((distance - 0.5 * np.sign(distance)) * h).astype(np.float32)


def screen(meshes, plan, source, part, p, z, hand, operating, config, spec):
    if not operating or operating["status"] != "pass" or operating["tracking_mm"] != 0:
        raise ValueError(
            "Cyclic screening requires checked exact travel through physical"
        )
    moving = set(operating["moving"])
    if part in moving:
        raise ValueError("This trial requires the receiver on the fixed side")
    j, origin, axis = joint_data(source, operating["joint"])
    # Joint frame with z along the operating axis. Use the closest point on the
    # hinge line to the screw datum, so rotations stay in the local grid.
    x = np.eye(3)[np.argmin(abs(axis))]
    x -= axis * (axis @ x)
    x /= np.linalg.norm(x)
    R = np.array([x, np.cross(axis, x), axis])
    center = origin + axis * ((p - origin) @ axis)
    tf = np.eye(4)
    tf[:3, :3] = R
    tf[:3, 3] = -R @ center
    local = {n: m.copy().apply_transform(tf) for n, m in meshes.items()}
    screw = local.pop(part)
    c = config["cycle"]
    h = c["grid_mm"]
    radius = np.linalg.norm(screw.vertices[:, :2], axis=1).max()
    pad = max(3.0, 5 * h)
    lo = np.array([-radius, -radius, screw.bounds[0, 2]]) - pad
    hi = np.array([radius, radius, screw.bounds[1, 2]]) + pad
    shape = np.ceil((hi - lo) / h).astype(int) + 1
    if np.prod(shape) > 16000000:
        raise ValueError("Contact field too large for requested resolution")
    points = trimesh.sample.sample_surface(screw, c["samples"], seed=17)[0]
    points = np.vstack([screw.vertices, points])
    args = dict(
        config=config,
        criteria=spec,
        hand=hand,
        lo=lo.tolist(),
        rotation=R.tolist(),
        world_origin_mm=center.tolist(),
        pivot_mm=(R @ (p - center)).tolist(),
        outward=(R @ z).tolist(),
        limits=operating["required_rad"],
        driven_joint=j["name"],
        driven_parts=sorted(moving),
        passive_part=part,
        com_mm=screw.center_mass.tolist(),
        mass_kg=float(screw.volume * c["density_kg_m3"] * 1e-9),
        inertia=(screw.moment_inertia * c["density_kg_m3"] * 1e-15).tolist(),
    )
    sibling = Path(sys.executable).resolve().parents[2] / "mujoco/bin/python"
    python = os.environ.get(
        "ARTIAGENT_MUJOCO_PYTHON", str(sibling) if sibling.is_file() else sys.executable
    )
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "fields.npz"
        np.savez(
            path,
            points=points,
            fixed=field([m for n, m in local.items() if n not in moving], lo, shape, h),
            driven=field([m for n, m in local.items() if n in moving], lo, shape, h),
        )
        try:
            proc = subprocess.run(
                [
                    python,
                    "-I",
                    str(Path(__file__).with_name("passive_trial.py")),
                    str(path),
                ],
                input=json.dumps(args, allow_nan=False),
                text=True,
                capture_output=True,
                timeout=900,
            )
        except subprocess.TimeoutExpired as e:
            raise RuntimeError("Passive trial timed out") from e
        if proc.returncode:
            raise RuntimeError("Passive simulation failed. " + proc.stderr[-500:])
        result = json.loads(proc.stdout)
    return dict(
        result,
        inputs=args,
        surface_samples=len(points),
        field_shape=shape.tolist(),
        scope="Uncalibrated MuJoCo screen. Zero preload. Prescribed child motion, one free connector, other joints fixed. Sampled connector surface against voxel distance fields. No wear, compliance of printed material or life prediction.",
    )
