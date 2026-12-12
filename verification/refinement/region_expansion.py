"""Only host-bounded, witness-backed edit grants. Reconstruct from audited events."""

import copy
import json
import math

import numpy as np

from modeling.export import save
from verification.analysis import current, read
from verification.finite_motion.coverage import joint_data
from verification.finite_motion.locality import corners, locality
from verification.incremental import revision


def validate(c, src):
    for joint, p in c.get("growth", {}).items():
        joint_data(src, joint)
        if (
            set(p) != {"box", "max_extra_mm", "max_steps"}
            or type(p["box"]) != int
            or not 0 <= p["box"] < len(c["edit_region"]["boxes_mm"])
        ):
            raise ValueError("Specify a joint box, max_extra_mm and max_steps")
        corners(c["edit_region"]["boxes_mm"][p["box"]])
        if (
            type(p["max_steps"]) != int
            or not 1 <= p["max_steps"] <= 10
            or not 0 < p["max_extra_mm"] < math.inf
        ):
            raise ValueError("Invalid growth cap")
        args = [
            t["args"]
            for t in c.get("tests", [])
            if t["op"] == "search" and t["args"]["joint"] == joint
        ]
        if len(args) != 1 or c["gap_mm"][0] <= 0:
            raise ValueError("Growth requires one frozen search and a positive gap")


def grants(root):
    log = root / "audit.jsonl"
    if not log.exists():
        return []
    return [
        e["result"]["grant"]
        for e in map(json.loads, log.read_text().splitlines())
        if e["op"] == "expand_region" and e.get("result", {}).get("grant")
    ]


def region(c, events):
    r = copy.deepcopy(c["edit_region"])
    for grant in events:
        for link in grant["links"]:
            r.setdefault("link_boxes_mm", {}).setdefault(link, []).append(
                grant["box_mm"]
            )
    return r


def apply(w, c, events):
    if not events:
        return
    save(w / "edit_region.json", region(c, events))
    if not (w / "original_region.json").exists():
        save(w / "original_region.json", c["edit_region"])
    policy = (
        read(w / "region_policy.json") if (w / "region_policy.json").exists() else {}
    )
    save(
        w / "region_policy.json",
        dict(policy, growth=events, pre_growth=c["edit_region"]),
    )


def request(
    root,
    w,
    c,
    joint,
    path=None,
    axes="xyz",
    commit=False,
    faces=None,
    reference_initial=False,
):
    if joint not in c.get("growth", {}):
        raise ValueError("No host growth authorization for joint")
    if not isinstance(axes, str) or not axes or set(axes) - set("xyz"):
        raise ValueError("Choose axes from xyz")
    cfg = c["growth"][joint]
    events = grants(root)
    past = [e for e in events if e["joint"] == joint]
    if commit and len(past) >= cfg["max_steps"]:
        raise ValueError("Growth budget exhausted")
    seed = np.array(c["edit_region"]["boxes_mm"][cfg["box"]], float)
    box = np.array(past[-1]["box_mm"], float) if past else seed
    if reference_initial:
        box = seed.copy()  # fresh replay required even when branching
    args = next(
        t["args"]
        for t in c["tests"]
        if t["op"] == "search" and t["args"]["joint"] == joint
    )
    meshes, plan, src = current(w)
    j, p, z = joint_data(src, joint)
    gap = c["gap_mm"][0]
    # Use the actual compiled search contract, including resolved landmarks.
    report = read(w / "report.json")
    contract = next(
        (
            x.get("contract")
            for x in report["checks"]
            if x["stage"] == "search" and x.get("joint") == joint
        ),
        None,
    )
    if not contract or contract["tolerance_mm"] != args.get("tolerance_mm"):
        raise ValueError("Need a current complete frozen search")
    if contract["tolerance_mm"] is None:
        return dict(grant=None, reason="Measured deviation alone does not justify region expansion")
    kw = {
        k: contract[k]
        for k in ("joint", "moving", "allowed_rad", "landmarks_mm", "tolerance_mm")
    }
    evidence = locality(meshes, plan, src, box_mm=box, gap_mm=gap, path=path, **kw)
    result = dict(evidence=evidence, grant=None)
    if evidence["status"] != "conditionally_infeasible":
        return result
    # An enlarged domain is a proposal, not a sufficient guide dimension.
    radius = np.linalg.norm(np.array(kw["landmarks_mm"]) - p, axis=1).max()
    half = 1.65 * gap * radius / kw["tolerance_mm"]
    need = evidence["necessary_reach_beyond_box_mm"]
    if need is None:
        return dict(
            result,
            reason="pure translation cannot be blocked by moving the same gap farther away",
        )
    extra = np.maximum(
        np.maximum(need + 1, half - np.diff(box, axis=0)[0] / 2),
        0.25 * np.diff(box, axis=0)[0],
    )
    delta = np.ceil(extra) * np.array([a in axes for a in "xyz"])
    limit = cfg["max_extra_mm"]
    new = np.stack(
        [
            np.maximum(seed[0] - limit, box[0] - delta),
            np.minimum(seed[1] + limit, box[1] + delta),
        ]
    )
    from .directions import extend, options
    from verification.finite_motion.locality import displacement

    result["opportunities"] = options(box, seed, limit, p, z, evidence)
    if faces is not None:
        if axes != "xyz":
            raise ValueError("Use either faces or axes")
        new = extend(box, seed, limit, faces)
        axes = "".join(k for k in "xyz" if any(f[1] == k for f in faces))
    if displacement(new, p, evidence["path"]) < gap:
        return dict(result, reason="The same witness still excludes the requested box")
    if np.linalg.norm(new - box, axis=1).max() <= need:
        return dict(result, reason="cap or directions insufficient")
    proposal = dict(
        joint=joint,
        links=[j["parent"], j["child"]],
        box_mm=new.tolist(),
        previous_box_mm=box.tolist(),
        revision=revision(w),
        axes=axes,
        faces=faces,
        reference_initial=bool(reference_initial),
        step=len(past) + 1,
    )
    if not commit:
        return dict(result, proposed=proposal)
    apply(w, c, events + [proposal])
    return dict(result, grant=proposal, needs_recompile=True)
