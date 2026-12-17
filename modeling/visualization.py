"""Self-contained WebGL viewer. Poses are prescribed, never physical evidence."""

import base64
import json
from pathlib import Path

import numpy as np


def html(meshes, plan, source, *, mechanisms=(), colors=()):
    """Embed the same piecewise linear branches used for prescribed sweeps.

    Supply groups returned by synthesis.mechanism_contract.resolve_mechanisms.
    Colors follow plan.parts order, independent of mesh loading order.
    """
    from verification.explore import chains, pose
    from verification.dof import scalar_factors, validate_stages

    paths = chains(source)
    validate_stages(plan, source)
    stages = plan.get("joint_stages", {})
    used = {j["name"] for j in source["joints"]}
    controls = {}
    for j in source["joints"]:
        factors = scalar_factors(j)
        if len(factors) > 1:
            for i, axis in enumerate(factors, 1):
                label = f"{j['name']} [{i}]"
                while label in used:
                    label += "*"
                used.add(label)
                axis["name"] = label
        controls[j["name"]] = factors
    branches = []
    bounds = [m.bounds for m in meshes.values()]
    for group in mechanisms:
        driver = group["driver"]
        rows = sorted(group["waypoints"], key=lambda row: row[driver])
        branches.append(dict(name=group["name"], driver=driver, followers=group["followers"],
                             outputs=group["outputs"], waypoints=rows))
        # A lifted platform can leave the initial frame. Include all waypoint
        # poses without duplicating the packed geometry in the standalone page.
        for name, mesh in meshes.items():
            path = paths[plan["parts"][name]]
            corners = mesh.bounding_box.vertices
            for row in rows:
                transform = pose(path, row)
                bounds.append(corners @ transform[:3, :3].T + transform[:3, 3])
    vertices = np.vstack(bounds)
    payload = dict(
        center=((vertices.min(0) + vertices.max(0)) / 2).tolist(),
        radius=max(1.0, float(np.linalg.norm(np.ptp(vertices, axis=0)) * 0.54)),
        joints=[v for axes in controls.values() for v in axes],
        mechanisms=branches,
        parts=[],
    )
    palette = dict(zip(plan["parts"], colors))
    for name, m in meshes.items():
        buf = np.concatenate(
            (m.triangles.reshape(-1, 3), np.repeat(m.face_normals, 3, axis=0)), axis=1
        )
        payload["parts"].append(
            dict(
                name=name,
                color=palette.get(name),
                chain=[v for j in paths[plan["parts"][name]]
                       for v in controls[j["name"]][:stages.get(j["name"], {}).get(name)]],
                data=base64.b64encode(buf.astype("<f4").tobytes()).decode(),
            )
        )
    return (
        Path(__file__)
        .with_name("preview.html")
        .read_text(encoding="utf-8")
        .replace(
            "__DATA__", json.dumps(payload, allow_nan=False).replace("<", "\\u003c")
        )
    )
