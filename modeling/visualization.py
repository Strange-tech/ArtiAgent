"""Self-contained WebGL viewer. Poses are prescribed, never physical evidence."""

import base64
import json
from pathlib import Path

import numpy as np


def html(meshes, plan, source):
    from verification.explore import chains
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
    vertices = np.vstack([m.bounds for m in meshes.values()])
    payload = dict(
        center=((vertices.min(0) + vertices.max(0)) / 2).tolist(),
        radius=max(1.0, float(np.linalg.norm(np.ptp(vertices, axis=0)) * 0.58)),
        joints=[v for axes in controls.values() for v in axes],
        parts=[],
    )
    for name, m in meshes.items():
        buf = np.concatenate(
            (m.triangles.reshape(-1, 3), np.repeat(m.face_normals, 3, axis=0)), axis=1
        )
        payload["parts"].append(
            dict(
                name=name,
                chain=[v for j in paths[plan["parts"][name]]
                       for v in controls[j["name"]][:stages.get(j["name"], {}).get(name)]],
                data=base64.b64encode(buf.astype("<f4").tobytes()).decode(),
            )
        )
    return (
        Path(__file__)
        .with_name("preview.html")
        .read_text()
        .replace(
            "__DATA__", json.dumps(payload, allow_nan=False).replace("<", "\\u003c")
        )
    )
