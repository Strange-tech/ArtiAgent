# 行程优先实验

在 ArtiAgent 根目录激活 artiagent 环境。每个版本保留运行时源码，每种方法使用独立目录。以本轮为例，study1 已冻结 7 对输入。下面的检查只读本地文件。

```sh
R="$PWD/outputs/loop-20261211"
python -m examples.loop.check_pairs "$R/runs/study1"
```

03、05、06 是旧风扇、支架和抽屉。11 至 14 是新的 Blender 虚拟物体，保存在 sources 中。若要在新目录重建这四个输入，可用 `python -m examples.loop.new_sources "$R/sources"`。

## 运行已冻结的正式对照

以下两条生成命令会向已登录的 Codex 服务发送模型信息、任务、设计和工具反馈，并使用账户额度。获得授权后再执行。只列出尚未启动的编号，每个会话只运行一次。检查完生成日志后，使用最后一条命令在本地复验。

```sh
python examples/loop/run.py "$R" study1 c2_only 03 05 06 11 12 13 14 --from-frozen
python examples/loop/run.py "$R" study1 guided 03 05 06 11 12 13 14 --from-frozen
python -m examples.loop.evaluate "$R" study1
```

需要建立新版本时，换一个空版本名。先 snapshot 保存源码，再用 --freeze-only 建立两组会话，核对配对输入后按上面的方法运行。

```sh
V=study2
python examples/loop/run.py "$R" "$V" snapshot
for arm in c2_only guided; do
  python examples/loop/run.py "$R" "$V" "$arm" 03 05 06 11 12 13 14 --freeze-only
done
python -m examples.loop.check_pairs "$R/runs/$V"
```

每组每个样本最多四次草稿构建和一次最终复验。保留首次结果、最终选择、失败和未完成项。两组共享输入区间、编辑盒、行程余量和 C2 预算。C2-only 仍可读反馈、自主改几何。两组差异反映 C1 与 C3 工具共同带来的影响。单次运行无法估计稳定性。使用客户端默认模型，检查实际版本是否一致。

## 离线开发实验

local_repair.py 从存档 C1 候选开始，调用与正式会话相同的工具。单独记录这些结果，避免混入从虚拟输入重新生成的对照。下面的命令只复查已有设计，输出在 offline/paired1/held-out/scores.csv。

```sh
python -m examples.loop.evaluate "$R" paired1 --offline
```

先看能否完整走完输入行程，再看两端能否停住。已找到的越界路径只能说明至少能偏离这么多。装配、外观、壁厚和连接件防脱分别报告。仅通过几何检查不能认定可打印。

### 装配诊断复现

执行 `python -m examples.loop.assembly_study "$R"`，在先前的三个离线候选上复查装配，生成 assembly-study.json 和 assembly-sections.pdf。后两列为二维建议。此诊断在 study1 冻结后加入，使用当前工作区可复现。study1 的正式对照继续使用原先的运行时。

### 首次结果与最终结果怎样统计

首次结果按审计日志中的第一次构建请求计。普通提交、读文件和几何查询不计入。若第一次编译被拒绝或没有产生报告，保留缺失行，在首次成功率分母中计入该样本。参数搜索只取首个试验。最终结果要求最后一次有效验证与当前选择及日志相符。复验前核对报告和整个构建目录的哈希。未启动的会话单列，不能当作模型生成失败。正式报告同时列计划数、已启动数、可评估数和缺失原因。

### 正式实验复验、表格和可视化

在全部会话结束后，从项目根目录运行以下命令。它们只读取已有生成记录并执行本地验证。复验沿用输入合同，另取 41 和 73 两个种子，逐一核查首稿和最终选择。已有的搜索结果须匹配几何、合同和验证代码指纹才可复用。

```sh
R="$PWD/outputs/loop-20261211"
python -m examples.loop.study_results "$R"
python -m examples.loop.ledger "$R"
python -m examples.loop.summary "$R"
python -m examples.loop.paired_figures "$R" --all
python -m examples.loop.paired_gallery "$R"
```

- runs/study1/held-out/comparison.csv 记录独立复验。sessions.csv 记录实际工具调用。iterations.csv 保留每次构建、失败和相同网格的先前版本。counts.csv 分别列出全部、原有三个、新增四个测试件的结果。
- paired.html 用同一视角展示虚拟输入和两个方法，支持首次与最终切换。动画强制沿输入轴运动。以复验记录判断碰撞、止挡和装配。
- 两组均有装配顺序搜索。只有完整组收到 C1 分析与 C3 修复建议。通过工具日志区分可用工具与实际调用。首次与最终结果的改善也可能来自 Agent 根据普通编译错误进行的修改。
- 三张剖面图使用 study1 具体模型及碰撞位置。重新生成不同设计后，需要根据新证据选择剖面。

### 计分后的路径复查

`python -m examples.loop.route_followup "$R"` 在正式实验之外，对刚性装配失败的最终方案做一次有限路径搜索，再复验明确的步骤。它将记录保存在 route-followup，不修改原会话。对本轮卡盒，可运行以下命令核对开发版 C3 的建议与已经复验的路径是否一致。

```sh
python -c 'from examples.loop.route_followup import *; check_development(Path(sys.argv[1]))' "$R"
```

study1 已完成，不要再执行生成命令。重新运行本地统计无需调用 Codex。正式实验的运行时位于 sdk/study1，工作区后来增加的 C3 装配诊断没有参加这轮比较。
