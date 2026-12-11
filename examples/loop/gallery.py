"""Self-contained animated inspection of the frozen inputs and offline pilot."""

import base64, json, sys
from pathlib import Path
from modeling.visualization import html
from verification.solids import load_volume
from examples.loop.repair_figures import final, read


def panel(report):
    d = Path(report["directory"])
    p = read(d / "plan.json")
    return html(
        {n: load_volume(d / (n + ".stl"))[0] for n in p["parts"]},
        p,
        read(d / "source.json"),
    )


def animated(text):
    css = """<style>body,main{margin:0;background:#f2f6f9}canvas{height:calc(100vh - 36px);width:100%}aside{padding:0;text-align:center}aside>*{display:none}aside section{display:block}label{margin:4px}input[type=range]{display:none}</style>"""
    js = """<script>
    window.showPose=t=>{for(const j of scene.joints){if(!q.has(j.name))continue;
    const e=q.get(j.name),[lo,hi]=j.limits;
    e.value=lo+(hi-lo)*(j.type==='continuous'?t:(1-Math.cos(t*2*Math.PI))/2);e.update()}
    draw()};</script>"""
    return (
        text.replace("<main>", css + "<main>").replace(
            "[.12,.68,.63],[.96,.65,.34]", "[.96,.65,.34],[.12,.68,.63]"
        )
        + js
    )


def make(root):
    items = []
    notes = {
        "03": (
            "俯仰风扇",
            "从整圈旋转到双端限位",
            "原定 79.07° 行程完整保留。沿轴两端各多转约 1.97°。侧移 0.15 mm 后仍可越过 3°。风扇头能装入，两根销仍未通过，支架和风扇头新增薄壁警告。",
        ),
        "05": (
            "折叠支架",
            "小挡块缩短了反向行程",
            "反向越界从约 3.72° 降至 2.13°。原来的直线路径被挡住，但两端都存在绕行。支架能放入，轴仍未通过刚性装配检查。",
        ),
        "06": (
            "抽屉",
            "保留现有导轨",
            "39 mm 行程走通。两端沿轴多走均小于 0.5 mm，未排除绕行。没有为减少晃动扩大结构。抽屉插入路径仍失败。",
        ),
    }
    for k, (name, title, note) in notes.items():
        models = [panel(final(root / "offline" / v / k)) for v in ("dev1", "paired1")]
        image = (
            base64.b64encode((root / ("repair-" + k + ".png")).read_bytes()).decode()
            if k != "06"
            else ""
        )
        items.append(
            dict(
                name=name,
                title=title,
                note=note,
                models=list(map(animated, models)),
                image=image,
            )
        )
    for k, desc in zip(
        ["11", "12", "13", "14"],
        [
            "−55° 至 +75°，检验非对称角度限位。",
            "0° 至 105°，检验薄盖和开合空间。",
            "−32 至 +32 mm，检验双向滑动限位。",
            "连续旋转，检验是否误加角度限位。",
        ],
    ):
        d = root / "sources" / k
        items.append(
            dict(
                name=read(d / "brief.json")["title"],
                title="新增虚拟输入",
                note=desc + " 已检查虚拟行程，尚未生成实体连接。",
                models=[animated((d / "virtual/assembly.html").read_text())],
                image="",
            )
        )
    page = """<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ArtiAgent · 行程与外观</title><style>
*{box-sizing:border-box}body{margin:0 auto;padding:32px 22px 60px;max-width:1150px;font:16px/1.65 system-ui;color:#163345}header{font-size:13px;letter-spacing:.13em;color:#08776f;font-weight:650}h1{font-size:clamp(23px,4vw,36px);margin:.35em 0}nav{display:flex;gap:7px;flex-wrap:wrap;margin:20px 0}button{font:inherit;font-size:14px;color:#163345;background:white;border:1px solid #b7c6cc;border-radius:6px;padding:5px 12px;cursor:pointer}button[aria-pressed=true],#play{background:#154459;color:white}#views{display:grid;grid-auto-flow:column;grid-auto-columns:1fr;gap:16px}iframe{display:block;border:none;width:100%;height:clamp(260px,42vh,510px);border-radius:8px}strong{display:block;margin:7px 0}small{color:#476274}img{width:100%;margin-top:15px}#play{margin-right:12px}p{max-width:58em}@media(max-width:650px){#views{grid-auto-flow:row}iframe{height:255px}}</style>
<header>ARTIAGENT   /   C1 · C2 · C3</header><nav></nav><h1></h1><p></p><button id="play">暂停</button><small>自动播放输入规定的运动。拖动旋转视角，滚轮缩放。动画不代表接触仿真。</small><div id="views"></div><img alt="实际网格剖面和验证结果"><script>
const data=DATA,nav=document.querySelector('nav'),views=document.querySelector('#views'),play=document.querySelector('#play');
let running=true,t=0,last=0;
function select(i){let d=data[i];[...nav.children].forEach((b,k)=>b.setAttribute('aria-pressed',k===i));document.querySelector('h1').textContent=d.title;document.querySelector('p').textContent=d.note;t=0;views.replaceChildren();
d.models.forEach((m,k)=>{let box=document.createElement('div'),label=document.createElement('strong'),f=document.createElement('iframe');label.textContent=d.models.length===1?'虚拟关节':k?'C3 离线修订后':'原有 C1 候选';f.title=label.textContent;f.srcdoc=m;box.append(label,f);views.append(box)});
let im=document.querySelector('img');im.hidden=!d.image;if(d.image)im.src='data:image/png;base64,'+d.image}
data.forEach((d,i)=>{let b=document.createElement('button');b.textContent=d.name;b.onclick=()=>select(i);nav.append(b)});
play.onclick=()=>{running=!running;play.textContent=running?'暂停':'继续'};
function tick(now){if(now-last>32){if(running)t=(t+Math.min(now-last,100)/6200)%1;last=now;for(let f of views.querySelectorAll('iframe'))f.contentWindow.showPose?.(t)}requestAnimationFrame(tick)}
select(0);requestAnimationFrame(tick)</script></html>"""
    (root / "index.html").write_text(
        page.replace(
            "data=DATA",
            "data=" + json.dumps(items, ensure_ascii=False).replace("<", "\\u003c"),
        )
    )


if __name__ == "__main__":
    make(Path(sys.argv[1]))
