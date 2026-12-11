"""Self-contained WebGL viewer. Poses are prescribed, never physical evidence."""

import base64
import json
from pathlib import Path

import numpy as np


def html(meshes, plan, source):
    from verification.explore import chains

    paths = chains(source)
    vertices = np.vstack([m.bounds for m in meshes.values()])
    payload = dict(
        center=((vertices.min(0) + vertices.max(0)) / 2).tolist(),
        radius=max(1.0, float(np.linalg.norm(np.ptp(vertices, axis=0)) * 0.58)),
        joints=source["joints"],
        parts=[],
    )
    for name, m in meshes.items():
        buf = np.concatenate(
            (m.triangles.reshape(-1, 3), np.repeat(m.face_normals, 3, axis=0)), axis=1
        )
        payload["parts"].append(
            dict(
                name=name,
                chain=paths[plan["parts"][name]],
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
