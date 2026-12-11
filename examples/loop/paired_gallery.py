"""Three synchronized offline views. Always label partial builds and prescribed motion."""

import base64, csv, gzip, json, sys
from pathlib import Path
from modeling.visualization import html
from verification.solids import load_volume
from examples.loop.study_results import choices, read, NAMES, CN, ARMS


def pack(source, owners, paths):
    meshes = {}
    missing = []
    for n, p in paths.items():
        try:
            meshes[n] = load_volume(p)[0]
        except (ValueError, OSError, IndexError):
            missing.append(n)
    if not meshes:
        return dict(missing=missing, mesh=None)
    text = html(meshes, dict(parts=owners), source)
    data = json.JSONDecoder().raw_decode(text.split("const scene=", 1)[1])[0]
    j = source["joints"][0]
    for p in data["parts"]:
        p["role"] = (
            0 if p["name"] == j["parent"] else 1 if p["name"] == j["child"] else 2
        )
    encoded = base64.b64encode(
        gzip.compress(json.dumps(data).encode(), mtime=0)
    ).decode()
    return dict(
        mesh=encoded, missing=missing, center=data["center"], radius=data["radius"]
    )


def candidate(r):
    if not r:
        return dict(mesh=None, missing=[])
    b = Path(r["directory"])
    if not (b / "plan.json").exists():
        return dict(mesh=None, missing=[])
    owners = read(b / "plan.json")["parts"]
    return pack(read(b / "source.json"), owners, {n: b / (n + ".stl") for n in owners})


def frame():
    text = (Path(__file__).resolve().parents[2] / "modeling/preview.html").read_text()
    text = text.replace(
        "[[.46,.65,.76],[.12,.68,.63],[.96,.65,.34],[.73,.77,.84]][i%4]",
        "[[.43,.68,.84],[1,.66,.27],[.10,.76,.60]][p.role]",
    )
    text = text.replace(".42+.56*max", ".54+.45*max")
    text = text.replace(
        "<main>",
        "<style>body,main{margin:0}canvas{width:100%;height:100vh}aside{display:none}</style><main>",
    )
    text = (
        text.replace(
            "canvas.onpointerdown=",
            """window.pose=(t,c)=>{yaw=c.yaw;pitch=c.pitch;zoom=c.zoom;scene.radius=c.radius;scene.center=c.center;
    for(let j of scene.joints){if(!q.has(j.name))continue;let e=q.get(j.name),[lo,hi]=j.limits;e.value=lo+(hi-lo)*(j.type==='continuous'?t:(1-Math.cos(t*2*Math.PI))/2);e.update()}
    for(let p of scene.parts)p.show.checked=c.visible[p.role];draw()};
    canvas.onpointerdown=""",
        )
        .replace(
            "yaw+=e.movementX*.01;pitch+=e.movementY*.01;draw()",
            "parent.orbit(e.movementX,e.movementY)",
        )
        .replace(
            "zoom=Math.max(.1,Math.min(12,zoom*Math.exp(-.001*e.deltaY)));draw()",
            "parent.magnify(e.deltaY)",
        )
    )
    return text


def build(root):
    base = root / "runs/study1"
    with (base / "held-out/comparison.csv").open() as f:
        rows = list(csv.DictReader(f))
    items = []
    for k in NAMES:
        seed = base / k / "guided/session/seed"
        src = read(seed / "source.json")
        j = src["joints"][0]
        paths = {
            n: seed / "inputs" / (v["visuals"][0]["module"] + ".stl")
            for n, v in src["links"].items()
        }
        obj = dict(
            name=CN[k],
            joint=j,
            original=pack(src, {n: n for n in paths}, paths),
            arms=[],
        )
        image = {
            "03": "fan-route",
            "11": "gauge-comparison",
            "12": "lid-bypass",
            "13": "slider-shape",
        }.get(k)
        obj["image"] = (
            base64.b64encode((root / (image + ".png")).read_bytes()).decode()
            if image
            else ""
        )
        obj["caption"] = {
            "13": "两组都能滑动 64 mm。对照组抬高导轨，完整组把导轨嵌入尺身。同一侧视图中的轮廓差异从 26.45% 降到 1.04%，但完整组改动了更多内部材料。",
            "03": "完整组的装配修复。四个零件完全没改，只将风扇头从上方装入改为从侧面装入。两组均可查询装配路径。",
            "12": "对照组的盒盖能开到 105°。固定轴线时，108.03° 会发生红色区域所示的碰撞。先抬升 0.15 mm 再转动就能到达该角度。这个反例没有给出最大开度。",
            "11": "沿同一位置剖开。中间的肩螺丝通过刚性装配检查，右侧的一体卡钩需要弹性让位，能否回弹仍未验证。",
        }.get(k, "")
        for arm in ARMS:
            d = base / k / arm
            reports = (
                choices(d)
                if any(r["case"] == k and r["arm"] == arm for r in rows)
                else {}
            )
            obj["arms"].append(
                {
                    label: dict(
                        **candidate(reports.get(label)),
                        score=next(
                            (
                                r
                                for r in rows
                                if r["case"] == k
                                and r["arm"] == arm
                                and r["selection"] == label
                            ),
                            None,
                        ),
                    )
                    for label in ("first", "selected")
                }
            )
        items.append(obj)
    template = Path(__file__).with_name("paired_gallery.html").read_text()
    payload = json.dumps(dict(items=items, frame=frame()), ensure_ascii=False).replace(
        "<", "\\u003c"
    )
    (root / "paired.html").write_text(template.replace("__PAYLOAD__", payload))


if __name__ == "__main__":
    build(Path(sys.argv[1]))
