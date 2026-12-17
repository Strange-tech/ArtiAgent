"""Self-contained synchronized viewer of replayed paths. Rendering never changes evidence."""

import base64
import json
from pathlib import Path
import numpy as np

from .contract import data
from .solids import load_volume, solid
from .finite_motion.paths import transform
from .finite_motion.objective import metric, ideal


def encoded(a, dtype):
    return base64.b64encode(np.ascontiguousarray(a, dtype=dtype).tobytes()).decode(
        "ascii"
    )


def pack(b, simplify=None):
    parts = {}
    for name in data(b / "plan.json")["parts"]:
        try:
            m = load_volume(b / (name + ".stl"))[0]
        except (ValueError, OSError):
            continue
        v, f = m.vertices, m.faces
        if simplify:
            q = solid(m).simplify(simplify).to_mesh64()
            v, f = q.vert_properties[:, :3], q.tri_verts
        parts[name] = [encoded(v, "<f4"), encoded(f, "<u4")]
    return parts


def frames(c, w, n=96):
    path = w["path"]
    pose = {k: np.eye(4) for k in ("child", "connector")}
    result = []
    for i, step in enumerate(path):
        count = max(2, round(n / len(path)))
        for tick in range(0 if i == 0 else 1, count + 1):
            state = {
                k: (
                    transform(t, np.asarray(c["origin_mm"]), step[k], tick / count)
                    if k in step
                    else t
                )
                for k, t in pose.items()
            }
            e = metric(c, state["child"])
            target = ideal(c, e["shared_parameter"])
            result.append(
                [
                    *[
                        a[:3].round(8).flatten().tolist()
                        for a in (state["child"], state["connector"], target)
                    ],
                    round(e["lower_mm"], 6),
                    e["actual_mm"],
                    e["ideal_mm"],
                    i + tick / count,
                ]
            )
        pose = state
    if abs(result[-1][3] - w["error"]["lower_mm"]) > 3e-6:
        raise ValueError("Displayed endpoint disagrees with replay")
    return result


def tracks(out, row, *, embed=False):
    result = {}
    for run in row["runs"]:
        path = out / run["path"]
        if path.resolve().parent != out.resolve() or path.suffix != ".json":
            raise ValueError("Expected a local C2 trial record")
        r = data(path)
        c = r["contract"]
        for index, scope in enumerate(r["scopes"]):
            w = scope["witness"]
            if not w:
                continue
            if w["replay"]["status"] != "clear":
                raise ValueError("Refusing to animate unconfirmed path")
            crossing = w.get("crossing") or {}
            hit = crossing.get("first_observed", {})
            contacts = hit.get("contacts") or []
            key = f"{r['seed']}-{index}"
            result[key] = dict(
                file=run["path"],
                **({"record": r} if embed else {}),
                seed=r["seed"],
                connector=w.get("connector"),
                moving=c["moving"],
                steps=len(w["path"]),
                original=len(w["original_path"]),
                tol=c.get("tolerance_mm"),
                cross=hit.get("time"),
                near=contacts[0] if contacts else None,
                bound=w["error"]["lower_mm"],
                frames=frames(c, w),
            )
    return result


def gallery(out, *, standalone=None, build=None):
    """Embed the underlying records when publishing outside the audit directory."""
    out = Path(out)
    if standalone is None and (out / "comparison.json").exists():
        rows = data(out / "comparison.json")
    else:
        rows = [
            dict(
                data(out / "summary.json"),
                case="",
                title="当前模型",
                method="候选模型",
                directory=".",
                build=build or data(out / "preflight.json")["build"],
            )
        ]
    groups = {}
    objects = {}
    for r in rows:
        d = out / r["directory"]
        objects[r["directory"]] = pack(Path(r["build"]))
        for j, t in zip(r["joints"], data(d / "contract.json")["targets"], strict=True):
            title = " ".join((r["case"], r["title"], j["joint"])).strip()
            tracks_here = tracks(d, j, embed=standalone is not None)
            for track in tracks_here.values():
                track["file"] = str((d / track["file"]).relative_to(out))
            groups.setdefault(title, []).append(
                dict(
                    method=r["method"],
                    model=r["directory"],
                    pivot=t["origin_mm"],
                    axis=t["axis"],
                    tracks=tracks_here,
                    upper=j.get("upper_mm"),
                    geometry=r["geometry"],
                    motion=j["motion"],
                    range_status=j.get("motion_range", {}).get("status","not_run"),
                    range_reason=j.get("motion_range", {}).get("reason"),
                    assembly=r["assembly"],
                    reason=j.get("reason"),
                )
            )
    template = Path(__file__).with_name("witness_view.html").read_text(encoding="utf-8")
    blob = json.dumps(
        dict(groups=groups, objects=objects),
        ensure_ascii=False,
        separators=(",", ":"),
        allow_nan=False,
    ).replace("<", "\\u003c")
    target = Path(standalone) if standalone is not None else out / "index.html"
    target.write_text(template.replace("/*DATA*/", blob), encoding="utf-8")
