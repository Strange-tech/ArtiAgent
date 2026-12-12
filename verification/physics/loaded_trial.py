"""Free rigid parts with one internal axial strain mode per printed screw."""
import json
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from environment_trial import Release
    from free_trial import vector
    from holding import _measure
else:
    from .environment_trial import Release
    from .free_trial import vector
    from .holding import _measure


def elastic_model(runner, path):
    root = ET.parse(path/"bodies.xml").getroot()
    world = root.find("worldbody")
    nodes = {node.attrib["name"]:node for node in world.findall("body")}
    spec = runner.spec
    exclude = []
    for fastener, item in spec["springs"].items():
        # Keep the printed bolt free as a whole. Its head and stem can stretch
        # relative to one another. No connection is added to the neighbouring parts.
        name = item["head"]
        node = nodes[name]
        world.remove(node)
        node.remove(node.find("freejoint"))
        node.set("pos", vector((runner.centers[name]-runner.centers[fastener])*.001))
        ET.SubElement(node, "joint", name=name, type="slide", axis=vector(item["axis"]),
                      stiffness=str(spec["stiffness_n_mm"]*1000))
        nodes[fastener].append(node)
        exclude.append({name, fastener})
    xml = ET.tostring(root, encoding="unicode")
    m = mj.MjModel.from_xml_string(xml)
    if m.nv != 6*(len(nodes)-len(exclude)-1)+len(exclude) or m.nu or m.neq:
        raise ValueError("Unexpected constraint between printed objects")
    runner.m = m
    runner.ids = {n:m.body(n).id for n in nodes}
    runner.geoms = {n:m.geom(n).id for n in nodes}
    runner.pairs = [(a,b) for a,b in runner.pairs if {a,b} not in exclude]
    (path/"elastic.xml").write_text(xml)


def run(runner, delta):
    # Start at the specified, hypothetical stretch after the shank has
    # advanced another delta and the head has taken up all face clearance.
    spec = runner.spec
    initial = {n:[*t,1.,0.,0.,0.] for n,t in spec["shifts"].items()}
    displacements = {}
    for fastener, item in spec["springs"].items():
        axis = np.array(item["axis"])
        origin = np.array(item["origin"])
        theta = np.radians(item["angle"] + 360*delta/item["lead"])*item["hand"]
        rot = Rotation.from_rotvec(theta*axis)
        shift = spec["shifts"][item["receiver"]]+axis*(item["advance"]+delta)
        initial[fastener] = [*(origin-rot.apply(origin)+shift), *rot.as_quat()[[3,0,1,2]]]
        displacements[item["head"]] = -delta*.001
    trial = runner(spec["gravity_m_s2"], spec["duration_s"], initial=initial,
                   elastic_start=displacements)
    trial.update(installed_extension_mm=delta, initial_tension_n=delta*spec["stiffness_n_mm"],
                 joints={}, tension={})
    for name, item in spec["springs"].items():
        f = np.array([frame["extension_mm"][item["head"]] for frame in trial["trace"]])
        force = np.maximum(0.,f * spec["stiffness_n_mm"])
        trial["tension"][name] = dict(end_n=float(force[-1]),
                    late_median_n=float(np.median(force[len(force)//2:])),
                    min_n=float(force.min()), max_n=float(force.max()))
    for target in spec["targets"]:
        obs = dict(initial_at=0., trace=trial["trace"],target=None)
        _measure(obs, target)
        del obs["trace"]
        trial["joints"][target["name"]] = obs
    return trial


def main(path):
    spec = json.loads((path/"inputs.json").read_text())
    runner = Release(spec, path)
    elastic_model(runner, path)
    trials = []
    for index, delta in enumerate(spec["compressions_mm"]):
        result = run(runner, delta)
        (path/f"trial-{index}.json").write_text(json.dumps(result,allow_nan=False))
        trials.append({k:v for k,v in result.items() if k!="trace"})
    report=dict(status="measured" if all(t["outcome"]=="completed" for t in trials) else "partial",
                engine="MuJoCo "+mj.__version__, trials=trials, dt_s=spec["dt_s"],
                friction=spec["friction"], duration_s=spec["duration_s"], calibrated=False,
                free_part_dofs=6*(len(spec["shifts"])+len(spec["springs"])-1),
                internal_modes=len(spec["springs"]), stiffness_n_mm=spec["stiffness_n_mm"],
                scope="Rest pose after estimated simultaneous seating. Hypothetical internal screw "
                      "extension, not calibrated tightening torque. Short contact probe only. "
                      "Head and stem share one axial elastic mode within the same screw. "
                      "No prescribed hinge or external clamp. No durability or creep model.")
    (path/"trials.json").write_text(json.dumps(report,allow_nan=False))


if __name__ == "__main__":
    main(Path(sys.argv[1]))
