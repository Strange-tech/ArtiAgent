"""Run in a separate MuJoCo environment. SI loads, millimetre input geometry."""

import json
import math
import sys
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np


def numbers(values, n, scale=1):
    x = np.array(values, float)
    if x.shape != (n,) or not np.isfinite(x).all():
        raise ValueError("Expected finite vector")
    return " ".join(str(float(v * scale)) for v in x)


def simulate(bodies, steps=500, dt=0.0005, gravity=(0, 0, -9.81)):
    if (
        not 0 < dt <= 0.01
        or not isinstance(steps, int)
        or not 1 <= steps <= 100000
        or not bodies
    ):
        raise ValueError("Invalid trial duration or empty scene")
    root = ET.Element("mujoco")
    ET.SubElement(
        root,
        "option",
        gravity=numbers(gravity, 3),
        timestep=str(dt),
        integrator="implicitfast",
        cone="elliptic",
    )
    world = ET.SubElement(root, "worldbody")
    for name, b in bodies.items():
        node = ET.SubElement(
            world, "body", name=name, pos=numbers(b["origin_mm"], 3, 0.001)
        )
        if not b.get("fixed", False):
            ET.SubElement(node, "freejoint")
        if not b["shapes"]:
            raise ValueError("Missing collision primitives")
        for s in b["shapes"]:
            kind = s["type"]
            size = s["half_size_mm"]
            if min(size) <= 0:
                raise ValueError("Positive half sizes required")
            friction = s.get("friction", [0.4, 0.002, 0.0001])
            density = float(s.get("density_kg_m3", 1200))
            if min(friction) < 0 or not 0 < density < math.inf:
                raise ValueError("Invalid friction or density")
            ET.SubElement(
                node,
                "geom",
                type=kind,
                pos=numbers(s.get("offset_mm", [0] * 3), 3, 0.001),
                quat=numbers(s.get("quat_wxyz", [1, 0, 0, 0]), 4),
                size=numbers(
                    size, dict(box=3, sphere=1, capsule=2, cylinder=2)[kind], 0.001
                ),
                solref=numbers([max(2.5 * dt, 0.001), 1], 2),
                friction=numbers(friction, 3),
                condim="6",
                density=str(density),
            )
    xml = ET.tostring(root, encoding="unicode")
    model = mj.MjModel.from_xml_string(xml)
    data = mj.MjData(model)
    for name, b in bodies.items():
        w = b.get("wrench_N_Nm", [0] * 6)
        numbers(w, 6)
        data.xfrc_applied[model.body(name).id] = w
    peak = {k: 0.0 for k in bodies}
    contacts = set()
    penetration = 0.0
    for i in range(steps + 1):
        mj.mj_forward(model, data)
        for c in data.contact:
            contacts.add(tuple(model.body(model.geom_bodyid[g]).name for g in c.geom))
            penetration = max(penetration, -1000 * float(c.dist))
        for k, b in bodies.items():
            peak[k] = max(
                peak[k],
                float(np.linalg.norm(data.body(k).xpos * 1000 - b["origin_mm"])),
            )
        if i < steps:
            mj.mj_step(model, data)
    if (
        np.any(data.warning.number)
        or not np.isfinite(data.qpos).all()
        or abs(data.time - steps * dt) > 1e-7
    ):
        raise ValueError("Unstable dynamics or solver warning")
    return dict(
        status="simulated",
        engine=mj.__version__,
        seconds=data.time,
        contacts=sorted(contacts),
        max_penetration_mm=penetration,
        peak_translation_mm=peak,
        final={
            k: dict(
                position_mm=(data.body(k).xpos * 1000).tolist(),
                quat_wxyz=data.body(k).xquat.tolist(),
            )
            for k in bodies
        },
        assumptions=bodies,
        gravity=gravity,
        dt=dt,
        steps=steps,
        mjcf=xml,
        scope="Independent free bodies or explicit fixtures. Primitive proxies only. No mesh equivalence, retention, strength, wear or print certification.",
    )


if __name__ == "__main__":
    print(json.dumps(simulate(**json.load(sys.stdin)), allow_nan=False))
