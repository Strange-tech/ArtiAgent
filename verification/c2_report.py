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
        base = data(d / "preflight.json")
        for j, ctx in zip(r["joints"], data(d / "contexts.json"), strict=True):
            key = (r["case"], r["title"], j["joint"])
            grouped.setdefault(key, {})[r["method"]] = j, r
            rec = dict(
                case=r["case"],
                title=r["title"],
                method=r["method"],
                joint=j["joint"],
                geometry=r["geometry"],
                assembly=r["assembly"],
                motion=j["motion"],
                range_status=j.get("motion_range", {}).get("status", "not_run"),
                nominal_range=j.get("motion_range", {}).get("nominal_status", "not_run"),
                range_reason=j.get("motion_range", {}).get("reason"),
                fixed_mm=j["fixed_mm"],
                fixed_status=j["fixed_play"],
                pooled_mm=j["lower_mm"],
                pooled_status=j["play"],
                reference_mm=j["reference_mm"],
                reason=j.get("reason"),
                retention=j["retention"],
                operation=j["operation"],
                hardware=" ".join(ctx.get("target", {}).get("connectors", [])),
                valid_fixed_seeds=sum(x["fixed_mm"] is not None for x in j["runs"]),
                fixed_exceed_seeds=sum(
                    (x["fixed_mm"] or 0) > j["reference_mm"] for x in j["runs"]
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
        "[三组运动回放](index.html) · [逐关节数据](joints.csv) · [冻结模型和文件指纹](manifest.json) · [全部结果](comparison.json)",
        "",
        "取各方法首次会话的最后一次提交，不挑选最佳迭代，不纳入额外重试。冻结 C1 与 C3，不读取设计时的反例。基础几何、规定运动和申报装配路径均在历史实体上重新计算。每个模型目录保存 preflight.json、contract.json、contexts.json 和逐种子路径。",
        "",
        "先看行程覆盖与上下限，再看偏轴误差。详见[逐端行程图](ranges/index.html)。" if rows and any("motion_range" in j for r in rows for j in r["joints"]) else "历史报告未单独检查上下限。",
        "",
        "## 物体层面",
        "",
        "|方法|样本|零位几何通过|全部规定运动通过|申报刚性装配通过|发现固定分组超限的物体|",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for m in methods:
        rr = [r for r in rows if r["method"] == m]
        vals = [
            len(rr),
            sum(r["geometry"] == "pass" for r in rr),
            sum(
                bool(r["joints"]) and all(j["motion"] == "pass" for j in r["joints"])
                for r in rr
            ),
            sum(r["assembly"] == "pass" for r in rr),
            sum(any(j["fixed_play"] == "fail" for j in r["joints"]) for r in rr),
        ]
        text.append("|" + m + "|" + "|".join(map(str, vals)) + "|")
    text += [
        "",
        "## 关节层面",
        "",
        "主比较保持原分组。每格左侧为固定分组下界，右侧为加入逐个连接件独立运动后两种搜索中的最大下界，单位均为 mm。点击数值查看轨迹、分组、误差点、首次越限区间与回放记录。空缺表示未获得经复核的路径。",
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

            cells.append(
                cell("fixed_mm", "fixed_play_path")
                + " / "
                + cell("lower_mm", "play_path")
            )
        text.append("|" + " ".join(key) + "|" + "|".join(cells) + "|")
    text += [
        "",
        f"三组都有固定分组回放证据的共同子集包含 {len(common)} 个关节。以下比较统一使用该子集。中位数按每个关节跨种子最强的已发现下界计算。不同物体的长度、用途和允许偏差不同。",
        "",
        "|方法|固定分组中位数 mm|超过 0.5 mm|超过 1 mm|超过 2 mm|加入连接件后超过 1 mm|",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for m in methods:
        v = [g[m][0]["fixed_mm"] for g in common]
        vals = [
            number(median(v) if v else None),
            *[sum(x > t for x in v) for t in (0.5, 1, 2)],
            sum(g[m][0]["lower_mm"] > 1 for g in common),
        ]
        text.append("|" + m + "|" + "|".join(map(str, vals)) + "|")
    text += ["", "## 覆盖范围和未决项", ""]
    for m in methods:
        rr = [v for v in records if v["method"] == m]
        text.append(
            f"- {m} 在 {len(rr)} 个目标关节中有 {sum(v['fixed_mm'] is not None for v in rr)} 个取得固定分组路径。共发现 {sum(v['fixed_status']=='fail' for v in rr)} 个超过合同参考值的关节。"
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
                    reason = "严格零位检查未通过，布尔交集有数值残差 " + str(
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
        "- 每个下界都来自零位连续可达并经重新计算的路径。路径间允许的误差峰值通过有限次细分寻找。路径简化采用贪心捷径，不保证全局最短。首次越限用区间表示。回放共享底层几何和数值假设。",
        "- 未超过阈值只说明本轮未找到超限反例。没有计算全局上界。不同阈值统计复用相同路径。搜索步长仍受合同参考值影响。较小的搜索下界无法证明机构更好。",
        "- 独立连接件可被主动移动。更大的结果也可能来自不同采样方向。未验证正常操作触发、全程啮合、摩擦、载荷、打印公差或实物表现。装配未通过的模型只在假定已经装好的条件下考察。",
        "- 三个随机种子用于测试搜索稳定性。同一物体只有一份历史生成结果，不能当作三次独立生成。不同种子可能漏掉以前已知的较大误差。此次没有启动 C3，未改动原始模型。",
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
        "## 反例复核与连接件对照",
        "",
        f"共处理 {len(runs)} 个关节与种子组合，保留 {len(ws)} 条经回放的各分组最强路径。其中 {sum(w['error']['lower_mm']>1 for w in ws)} 条超过 1 mm，{sum(len(w['path'])<len(w['original_path']) for w in ws)} 条在保持终点的情况下得到简化。不同路径可能来自同一物体，不作为独立样本计数。",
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
    text += [
        "",
        "## 复现实验",
        "",
        "在项目根目录的 artiagent 环境运行。使用新的输出目录保留本次记录。",
        "",
        "```sh",
        "python main.py c2-compare outputs/c1-rerun-ihFp3NaC --output outputs/c2-repeat --workers 4 --seeds 0 1 2 --budget 8000 --attempts 180 --tolerance-mm 1",
        "```",
        "",
    ]
    (out / "README.md").write_text("\n".join(text))
