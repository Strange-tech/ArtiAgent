"""Offline Chinese range comparison. Interactive thresholds only rescore known paths."""

import csv
import json
import math
from collections import Counter
from pathlib import Path
from urllib.parse import quote


def _record(out, model, row):
    directory = Path(model["directory"])
    if directory.is_absolute():
        directory = directory.relative_to(out.resolve())
    if ".." in directory.parts:
        raise ValueError("Expected comparison-relative evidence directory")
    angle = row["unit"] == "rad"

    def scale(x):
        return None if x is None else math.degrees(x) if angle else float(x)

    multi = row.get("mode") == "multi_dof"
    lo, hi = (None, None) if multi else row.get("required") or (None, None)
    coordinates = " × ".join(f"[{a:.5g}, {b:.5g}] {u}" for (a, b), u in
                             zip(row["required"], row["coordinate_units"])) if multi else ""
    item = dict(
        case=model["case"], title=model["title"], method=model["method"],
        joint=row["joint"], mode=row["mode"], geometry=model["geometry"],
        unit="mixed" if multi else "deg" if angle else "mm", required_coordinates=coordinates,
        required_lower=scale(lo), required_upper=scale(hi),
        coverage=row.get("coverage", "unknown"), nominal_status=row.get("nominal_status", "unknown"),
        containment=row.get("containment", "unknown"),
        axial_limit_status=row.get("axial_limit_status", "unknown"),
        coupled_containment=row.get("coupled_containment", "unknown"),
        conditional_on_seating=row.get("conditional_on_seating", False),
        status=row.get("status", "unknown"), full_turn=bool(row.get("full_turn")),
        reason=row.get("reason") or "", evidence=quote((directory / "range.json").as_posix()),
    )
    for index, end in enumerate(("lower", "upper")):
        axis = row.get(end) or {}
        coupled = (row.get("escape") or {}).get(end) or {}
        tree = (row.get("tree_overtravel") or {}).get(end)
        if tree and tree["extra"] > coupled.get("extra", 0):
            coupled = tree
        clear = axis.get("clear_extra")
        if clear == 0 and not axis.get("replay"):
            clear = None
        pair = axis.get("blocking_pair") or ""
        found = coupled.get("status") == "fail"
        item.update({
            end + "_axis_status": axis.get("status"),
            end + "_tolerance": scale(axis.get("tolerance", (row.get("tolerance") or [None, None])[index])),
            end + "_unrestricted": bool(axis.get("unrestricted")),
            end + "_stop_extra": scale(axis.get("stop_extra")),
            end + "_clear_extra": scale(clear),
            end + "_blocked_extra": scale(axis.get("blocked_extra")),
            end + "_blocking_pair": " / ".join(map(str, pair)) if isinstance(pair, (list,tuple)) else pair,
            end + "_escape_status": coupled.get("status"),
            end + "_escape_extra": scale(coupled.get("extra")) if found else None,
            end + "_escape_travel": scale(coupled.get("travel")) if found else None,
        })
    return item


_HTML = """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>C2 · 关节行程与限位</title>
<style>
*{box-sizing:border-box}body{margin:0 auto;padding:32px 4vw 64px;max-width:1360px;
font:16px/1.55 system-ui,sans-serif;color:#163448;background:#f3f7f8;font-variant-numeric:tabular-nums}
h1{font-size:clamp(24px,4vw,36px);margin:0 0 8px}p{margin:8px 0}
a{color:#036578}small,.labels{color:#506674;font-size:14px}small{display:block;overflow-wrap:anywhere}
nav,header,footer,.labels{display:flex;flex-wrap:wrap;align-items:center;gap:10px}
nav{margin:22px 0 10px}button,select,input{background:white;font:inherit;color:inherit;
padding:5px 9px;border:1px solid #a5b9c2;border-radius:5px}button{cursor:pointer}input{width:105px}
#summary{font-weight:650;margin:15px 0}main{display:grid;gap:17px;
grid-template-columns:repeat(auto-fit,minmax(min(100%,475px),1fr))}
article{background:white;border:1px solid #d6e1e5;border-radius:10px;padding:18px;overflow-wrap:anywhere}
header,footer,.labels{justify-content:space-between}header b{font-size:19px}
header span{font-size:14px;border-radius:4px;padding:2px 9px;background:#e5f1f4}
footer{border-top:1px solid #e1e7ea;margin-top:12px;padding-top:10px;font-size:14px}
.end{font-size:14px;margin:4px 0}.exceeds{color:#ad3e1a}.labels{margin-top:12px}
.chart{position:relative;height:36px;margin:2px 0 12px;background:linear-gradient(to bottom,transparent 24px,#d4e0e5 24px 25px,transparent 25px)}
.chart i{position:absolute;min-width:1px}.target{top:3px;height:7px;background:#667e92}
.covered,.extra{top:21px;height:7px}.covered{background:#067988}.extra{background:#ce5d22}
.hit{top:15px;height:19px;border-left:2px solid #233542}.escape{top:19px;width:10px;height:10px;
transform:translateX(-50%) rotate(45deg);background:#ac2149;border:1px solid white}
@media print{nav{display:none}article{break-inside:avoid}body{padding:0}*{print-color-adjust:exact}}
</style>
<h1>C2　关节能走到哪里？</h1>
<p>先检查能否连续走完输入行程，再检查两端能否停住。每张图单独缩放，角度按连续行程展开。</p>
<p>上排灰线是输入范围。下排<span style="color:#067988">蓝绿色</span>表示已覆盖，
<span style="color:#b33e1c">橙色</span>表示沿轴还能多走。黑色竖线表示沿轴碰撞采样点，
<span style="color:#ac2149">◆</span> 表示耦合路径到达的位置。</p>
<small>碰撞采样点只约束该轴上的直接路径。间隙可能允许绕行。未着色区间没有确认可达。结果基于假定已装好的刚体几何。</small>
<nav><label>生成方法 <select id="method"><option value="">全部</option></select></label>
<label>旋转公差 <input id="deg" type="number" min="0" step="any" placeholder="原设定"> °</label>
<label>滑动公差 <input id="mm" type="number" min="0" step="any" placeholder="原设定"> mm</label>
<button id="reset">恢复原公差</button><a href="ranges.csv">逐关节 CSV</a></nav>
<small>调整公差仅重新统计已有越界路径。已证实可持续运动的关节会越过任意有限公差。覆盖、沿轴检查和综合结论沿用原设定。未发现超限仍可能漏掉其他路径。</small>
<div id="summary" aria-live="polite"></div><main id="cards"></main>
<script>
const records=/*DATA*/, $=id=>document.getElementById(id);
const modes={bounded:'双端限位',continuous:'连续转动',coverage_only:'仅要求覆盖'};
const status=s=>({pass:'通过',fail:'未通过',unknown:'未确定',not_run:'未检查',not_applicable:'不适用'})[s]||'未确定';
function add(parent,tag,text='',cls=''){
 const e=document.createElement(tag);e.textContent=text;e.className=cls;parent.appendChild(e);return e;
}
for(const m of new Set(records.map(r=>r.method)))add($('method'),'option',m).value=m;
function plot(card,r,ends,fmt){
 const lo=r.required_lower,hi=r.required_upper;
 if(lo==null||hi==null)return;
 const values=[lo,hi];
 for(const e of ends)for(const v of [e.clear,e.hit,e.escape])if(v!=null)values.push(e.limit+e.sign*v);
 const left=Math.min(...values),right=Math.max(...values);
 const x=v=>right===left?50:4+92*(v-left)/(right-left);
 const labels=add(card,'div','','labels');add(labels,'span',fmt(left));add(labels,'span',fmt(right));
 const chart=add(card,'div','','chart');
 function bar(a,b,cls){
   const m=add(chart,'i','',cls);m.style.left=x(Math.min(a,b))+'%';
   if(a!==b)m.style.width=Math.abs(x(b)-x(a))+'%';
 }
 bar(lo,hi,'target');if(r.coverage==='pass')bar(lo,hi,'covered');
 for(const e of ends){
   const pos=v=>e.limit+e.sign*v;
   if(e.clear!=null)bar(e.limit,pos(e.clear),'extra');
   if(e.hit!=null)bar(pos(e.hit),pos(e.hit),'hit');
   if(e.escape!=null)bar(pos(e.escape),pos(e.escape),'escape');
 }
}
function update(){
 $('cards').replaceChildren();
 if(['deg','mm'].some(k=>!$(k).validity.valid)){
   $('summary').textContent='请输入非负公差。';return;
 }
 let n=0,covered=0,bounded=0,exceeded=0;
 for(const r of records){
   if($('method').value && $('method').value!==r.method)continue;
   n++;covered+=Number(r.coverage==='pass');
   const fmt=v=>v==null?'—':Number(v.toPrecision(6))+(r.unit==='deg'?'°':' mm');
   const ends=r.mode!=='bounded'?[]:['lower','upper'].map((k,i)=>({
     label:i?'上限':'下限',sign:i?1:-1,limit:r['required_'+k],tol:r[k+'_tolerance'],
     free:r[k+'_unrestricted'],stop:r[k+'_stop_extra'],clear:r[k+'_clear_extra'],hit:r[k+'_blocked_extra'],escape:r[k+'_escape_extra'],pair:r[k+'_blocking_pair']
   }));
   const c=add($('cards'),'article'),h=add(c,'header');
   add(h,'b',r.case+'　'+r.title+' · '+r.joint);add(h,'span',r.method);
   if(r.mode==='multi_dof')add(c,'p','多自由度 · 输入 '+r.required_coordinates);
   else{
     add(c,'p',(modes[r.mode]||r.mode)+' · 输入 '+fmt(r.required_lower)+' 至 '+fmt(r.required_upper)
       +(r.full_turn?' · 已验证整圈可达':''));
     plot(c,r,ends,fmt);
   }
   const labels={bounded:'两端有阻挡',unrestricted:'可持续越程',unknown:'未决',not_applicable:'不适用'};
   add(c,'p','行程覆盖 '+status(r.coverage)+'　沿轴限位 '+labels[r.containment]+'　综合 '+status(r.status));
   if(r.conditional_on_seating)add(c,'p','基于给定零件位置的条件测量。零位几何需单独核查。');
   let known=false,breach=false;
   const override=ends.length?$(r.unit).value:'';
   for(const e of ends){
     const pieces=[e.label];
     if(e.tol!=null)pieces.push('原公差 '+fmt(e.tol));
     if(e.free)pieces.push('沿轴可继续运动，图中仅展示一段');
     if(e.stop!=null)pieces.push('沿轴接触上界 '+fmt(e.stop));
     if(e.clear!=null)pieces.push('沿轴至少多走 '+fmt(e.clear));
     if(e.hit!=null)pieces.push('沿轴多走 '+fmt(e.hit)+' 时碰撞');
     if(e.escape!=null)pieces.push('耦合路径越过 '+fmt(e.escape));
     if(e.clear==null&&e.hit==null&&e.escape==null)pieces.push('未取得边界证据');
     if(e.pair)pieces.push(e.pair);
     add(c,'div',pieces.join(' · '),'end');
     const t=override===''?e.tol:Number(override);
     if(e.free){known=true;breach=true;}
     for(const v of [e.clear,e.escape])if(t!=null&&v!=null){known=true;if(v>t)breach=true;}
   }
   if(r.reason){const notes=add(c,'details');add(notes,'summary','查看检查记录');add(notes,'small',r.reason);}
   const f=add(c,'footer');
   if(ends.length){
     bounded++;exceeded+=Number(breach);
     add(f,'b',breach?'所选公差下已发现越界':known?'现有路径未显示超限，不能证明限位有效':'缺少可比较的越界路径或公差',breach?'exceeds':'');
   }
   add(f,'a','原始证据 ↗').href=r.evidence;
 }
 $('summary').textContent='所选关节实例 '+n+' 个，规定行程覆盖 '+covered+' 个。限位关节 '+bounded+' 个，其中 '+exceeded+' 个有超出所选公差的路径。';
}
for(const k of ['method','deg','mm'])$(k).addEventListener('input',update);
$('reset').onclick=()=>{$('deg').value=$('mm').value='';update()};
update();
</script></html>"""


def write_report(out, rows):
    """Write static assets only. No model or service calls are needed to view them."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    records = [_record(out, r, j) for r in rows for j in r["ranges"]]
    with (out / "ranges.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(records[0]) if records else ["case", "joint"])
        writer.writeheader()
        writer.writerows(records)
    blob = json.dumps(records, ensure_ascii=False, allow_nan=False).replace("<", "\\u003c")
    (out / "index.html").write_text(_HTML.replace("/*DATA*/", blob), encoding="utf8")
    lines = [
        "# C2 行程与限位", "", "[逐关节图与公差对照](index.html) · [数据](ranges.csv)", "",
        "每个设计的每个关节计一次。综合列使用原始验证公差。", "",
        "|方法|关节实例|覆盖通过|沿轴通过|综合通过|综合失败|其余|",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    for method in dict.fromkeys(r["method"] for r in records):
        group = [r for r in records if r["method"] == method]
        counts = Counter(r["status"] for r in group)
        values = (method, len(group), sum(r["coverage"] == "pass" for r in group),
                  sum(r["nominal_status"] == "pass" for r in group),
                  counts["pass"], counts["fail"], len(group) - counts["pass"] - counts["fail"])
        lines.append("|" + "|".join(map(str, values)) + "|")
    lines += ["", "## 有限关节的沿轴限位", "",
              "|方法|有限关节|两端有阻挡|可持续越程|未决|已回放耦合越程|",
              "|---|---:|---:|---:|---:|---:|"]
    for method in dict.fromkeys(r["method"] for r in records):
        bounds = [r for r in records if r["method"] == method and r["mode"] == "bounded"]
        counts = Counter(r["containment"] for r in bounds)
        values = (method, len(bounds), counts["bounded"], counts["unrestricted"], counts["unknown"],
                  sum(r["coupled_containment"] == "witness" for r in bounds))
        lines.append("|" + "|".join(map(str, values)) + "|")
    lines += ["", "CSV 的 unit 列指定度或毫米。clear_extra 是已验证的沿轴额外行程，blocked_extra 是碰撞采样对应的额外行程，stop_extra 是解析接触上界，unrestricted 表示沿轴可持续运动，escape_extra 是已发现的耦合越界量。空值保留为未知或不适用。原始 JSON 角度使用弧度。",
              "", "沿轴碰撞无法排除绕行。有限搜索未找到越界路径仍可能漏检。结果假定零件已就位，不代表真实打印件、受力或正常使用表现。"]
    (out / "README.md").write_text("\n".join(lines) + "\n", encoding="utf8")
