"""Matched, object-level and joint-level summaries. Missing evidence never scores zero."""

import csv
from collections import Counter
from statistics import median
from .contract import data


def number(x):
    return "—" if x is None else f"{x:.3f}"


def report(out):
    rows = data(out / "comparison.json")
    methods = list(dict.fromkeys(r["method"] for r in rows))
    grouped = {}
    records = []
    for r in rows:
        d = out / r["directory"]
        for j, ctx in zip(r["joints"], data(d / "contexts.json"), strict=True):
            key = (r["case"], r["title"], j["joint"])
            grouped.setdefault(key, {})[r["method"]] = j, r
            limit = j.get("reference_mm")
            fixed = [x["fixed_mm"] for x in j["runs"] if x["fixed_mm"] is not None]
            rec = dict(
                case=r["case"],
                title=r["title"],
                method=r["method"],
                joint=j["joint"],
                geometry=r["geometry"],
                assembly=r["assembly"],
                motion=j["motion"],
                coverage=j.get("motion_range", {}).get("coverage", j["motion"]),
                containment=j.get("motion_range", {}).get("containment", "unknown"),
                conditional_on_seating=j.get("motion_range", {}).get("conditional_on_seating"),
                range_status=j.get("motion_range", {}).get("status", "not_run"),
                nominal_range=j.get("motion_range", {}).get("nominal_status", "not_run"),
                range_reason=j.get("motion_range", {}).get("reason"),
                fixed_mm=j["fixed_mm"],
                fixed_status=j["fixed_play"],
                upper_mm=j.get("upper_mm"),
                upper_status=j.get("upper_status", "not_run"),
                pooled_mm=j["lower_mm"],
                pooled_status=j["play"],
                reference_mm=limit,
                reason=j.get("reason"),
                retention=j["retention"],
                operation=j["operation"],
                hardware=" ".join(ctx.get("target", {}).get("connectors", [])),
                valid_fixed_seeds=len(fixed),
                fixed_exceed_seeds=(
                    sum(value > limit for value in fixed)
                    if limit is not None and fixed else None
                ),
                fixed_file=j["fixed_play_path"],
                pooled_file=j["play_path"],
                directory=r["directory"],
            )
            records.append(rec)
    with (out / "joints.csv").open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=records[0].keys())
        w.writeheader()
        w.writerows(records)
    common = [
        g
        for g in grouped.values()
        if all(m in g and g[m][0]["fixed_mm"] is not None for m in methods)
    ]
    c = data(out / rows[0]["directory"] / "contract.json")
    text = [
        "# C2 独立验证对照实验",
        "",
        "[运动回放](index.html) · [逐关节数据](joints.csv) · [冻结模型和文件指纹](manifest.json) · [全部结果](comparison.json)",
        "",
        "取各方法首次会话的最后一次提交，不挑选最佳迭代，不纳入额外重试。冻结合成与修订流程，不读取设计时的反例。基础几何、规定运动和申报装配路径均在历史实体上重新计算。每个模型目录保存 preflight.json、contract.json、contexts.json 和逐种子路径。",
        "",
        "先看行程覆盖与上下限，再看偏轴误差。详见[逐端行程图](ranges/index.html)。" if rows and any("motion_range" in j for r in rows for j in r["joints"]) else "历史报告未单独检查上下限。",
        "",
        "## 物体层面",
        "",
        "|方法|样本|零位几何通过|全部规定运动通过|申报刚性装配通过|有固定分组回放的物体|",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for m in methods:
        rr = [r for r in rows if r["method"] == m]
        vals = [
            len(rr),
            sum(r["geometry"] == "pass" for r in rr),
            sum(
                bool(r["joints"]) and all(
                    j.get("motion_range", {}).get("coverage", j["motion"]) == "pass"
                    for j in r["joints"]
                )
                for r in rr
            ),
            sum(r["assembly"] == "pass" for r in rr),
            sum(any(j["fixed_mm"] is not None for j in r["joints"]) for r in rr),
        ]
        text.append("|" + m + "|" + "|".join(map(str, vals)) + "|")
    text += [
        "",
        "## 关节层面",
        "",
        "每格左侧为固定分组下的偏离下界，右侧为允许连接件独立运动后两种搜索中的最大下界，单位均为 mm。点击数值查看回放记录。空缺表示未获得经复核的路径。",
        "未指定限值时只报告测量值。下界表示至少能偏离这么远。全局上界表示在验证条件下，偏离不会超过这个数值。",
        "",
        "|物体与关节|" + "|".join(methods) + "|",
        "|---|" + "---:|" * len(methods),
    ]
    for key, g in grouped.items():
        cells = []
        for m in methods:
            j, r = g[m]

            def cell(field, path):
                return (
                    (
                        "["
                        + number(j[field])
                        + "]("
                        + r["directory"]
                        + "/"
                        + j[path]
                        + ")"
                    )
                    if j[path]
                    else "—"
                )

            values = cell("fixed_mm", "fixed_play_path") + " / " + cell("lower_mm", "play_path")
            if j.get("upper_mm") is not None:
                values += " · 固定分组上界 " + number(j["upper_mm"])
            limit = j.get("reference_mm")
            if limit is not None:
                values += f" · 限值 {limit:g}"
                if j["fixed_mm"] is not None and j["fixed_mm"] > limit:
                    values += "（固定分组已超出）"
            cells.append(values)
        text.append("|" + " ".join(key) + "|" + "|".join(cells) + "|")
    text += [
        "",
        f"所有方法都有固定分组回放证据的共同子集包含 {len(common)} 个关节。以下统计采用该子集，每个关节取各随机种子中最大的可回放下界。不同物体的长度、用途和允许偏差不同。",
        "",
        "|方法|固定分组下界中位数 mm|固定分组下界最大值 mm|加入连接件后下界中位数 mm|",
        "|---|---:|---:|---:|",
    ]
    for m in methods:
        v = [g[m][0]["fixed_mm"] for g in common]
        pooled = [g[m][0]["lower_mm"] for g in common]
        vals = [
            number(median(v) if v else None),
            number(max(v, default=None)),
            number(median(pooled) if pooled and None not in pooled else None),
        ]
        text.append("|" + m + "|" + "|".join(map(str, vals)) + "|")
    text += ["", "## 覆盖范围和未决项", ""]
    for m in methods:
        rr = [v for v in records if v["method"] == m]
        text.append(
            f"- {m} 在 {len(rr)} 个目标关节中有 {sum(v['fixed_mm'] is not None for v in rr)} 个取得固定分组路径，{sum(v['upper_mm'] is not None for v in rr)} 个取得固定分组上界。"
        )
    for key, g in grouped.items():
        for m, (j, r) in g.items():
            if j["fixed_mm"] is not None:
                continue
            d = out / r["directory"]
            base = data(d / "preflight.json")
            reason = (
                "缺件或零位几何无效"
                if base["geometry"] != "pass"
                else "未得到可回放路径"
            )
            if j["runs"]:
                z = data(d / j["runs"][0]["path"])["fixed_group"]
                if z.get("rest_issues"):
                    reason = "零位存在实体干涉或未决交集 " + str(
                        z["rest_issues"]
                    )
            text.append(
                "- "
                + " ".join(key)
                + " · "
                + m
                + " · "
                + reason
                + "。[零位证据]("
                + r["directory"]
                + "/preflight.json)"
            )
    text += [
        "",
        "## 协议与限制",
        "",
        f"- 随机种子为 {c['seeds']}。每关节每种子最多 {c['budget']} 次树搜索距离查询、{c['attempts']} 次扩展。固定分组在每种方法中均使用 60% 左右的同一预算，其余预算由独立连接件平分。没有独立件时保留这部分预算不用。规定运动、路径简化和回放另计。",
        "- 关节目标、编辑区外的原始材料测点和预算由宿主冻结。每个测点都需在生成后的子件表面找到支撑。旋转采用共同角度，滑动采用共同位移。"
        + (
            "本次同时考虑硬限位。"
            if c["hard_stops"]
            else "允许整圈旋转和沿轴任意滑动，单独观察偏轴误差。行程边界另报。"
        ),
        "- 每个下界都来自零位连续可达并经重新计算的路径。路径上的误差峰值通过有限次细分寻找。路径简化采用贪心捷径，不保证全局最短。回放共享底层几何和数值假设。",
        "- 较小的搜索下界无法证明机构更好。只有指定了关节限值才比较固定分组的下界与限值。下界低于限值不能证明所有可达姿态都满足要求。",
        "- 独立连接件可被主动移动。更大的结果也可能来自不同采样方向。未验证正常操作触发、全程啮合、摩擦、载荷、打印公差或实物表现。装配未通过的模型只在假定已经装好的条件下考察。",
        "- 随机种子用于测试搜索稳定性。同一物体的不同搜索不能算作多次独立生成。不同种子可能漏掉以前已知的较大误差。此次没有进行修订，未改动原始模型。",
        "",
    ]
    controls = (
        data(out / "lock_control.json") if (out / "lock_control.json").exists() else []
    )
    runs = [
        data(out / r["directory"] / a["path"])
        for r in rows
        for j in r["joints"]
        for a in j["runs"]
    ]
    ws = [s["witness"] for run in runs for s in run["scopes"] if s["witness"]]
    counts = Counter(a["replay"]["status"] for a in controls)
    text += [
        "## 路径复核与连接件对照",
        "",
        f"共处理 {len(runs)} 个关节与种子组合，保留 {len(ws)} 条经回放的各分组最强路径。其中 {sum(len(w['path'])<len(w['original_path']) for w in ws)} 条在保持终点的情况下得到简化。不同路径可能来自同一物体，不作为独立样本计数。",
        "",
        f"对加入独立连接件后下界增大的 {len(controls)} 个模型关节，保持主运动件的路径完全相同，将连接件恢复原分组后复核。受阻 {counts['blocked']} 条，仍可通过 {counts['clear']} 条，未决 {counts['unknown']} 条。结果只说明这些特定路径对连接件独立运动的依赖。其他路径仍可能达到相同偏移。",
        "",
        "[逐条锁回对照](lock_control.json)",
        "",
        "|模型|分组|关节|独立件|原分组最强 mm|加入独立件 mm|恢复原分组后|涉及零件|",
        "|---|---|---|---|---:|---:|---|---|",
    ]
    for a in controls:
        rr = a["replay"]
        text.append(
            "|"
            + "|".join(
                [
                    a["case"],
                    methods[int(a["method"][1:])],
                    a["joint"],
                    a["connector"],
                    number(a["fixed_mm"]),
                    number(a["pooled_mm"]),
                    rr["status"],
                    " / ".join(rr.get("parts", [])),
                ]
            )
            + "|"
        )
    limits = {v["reference_mm"] for v in records}
    options = f"--seeds {' '.join(map(str, c['seeds']))} --budget {c['budget']} --attempts {c['attempts']}"
    if len(limits) == 1 and None not in limits:
        options += f" --tolerance-mm {next(iter(limits))}"
    if c["hard_stops"]:
        options += " --hard-stops"
    text += [
        "",
        "## 复现实验",
        "",
        "将 INDEX 设为本次实验的原始归档目录，在项目根目录的 artiagent 环境运行。使用新的输出目录保留本次记录。逐关节设置的限值需保留在原始输入配置中。",
        "",
        "```sh",
        f'python main.py c2-compare "$INDEX" --output outputs/c2-repeat --workers 4 {options}',
        "```",
        "",
    ]
    (out / "README.md").write_text("\n".join(text), encoding="utf-8")
