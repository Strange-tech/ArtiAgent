# 用 Codex 运行 ArtiAgent

已有虚拟关节模型可先用[从 URDF 跑一个物体](URDF_QUICKSTART.md)练习。文中区分本地测量、调用受限 Codex CLI 和独立复验。

在项目根目录的 `artiagent` 环境操作。只想试一下整条工具链，可以先按[首页](../README.md)跑离线 smoke。以下两次 `generate` 会启动本机已登录的 Codex CLI，发送任务、相关输入和工具反馈并使用账户额度。其余示例都可本地执行。

## 先理解四条命令

1. `freeze` 新建会话，固定输入、宿主规则及代码指纹。把输出中的 `anchor` 保存下来。它标识本次实验的起点。
2. `call` 由宿主手动调用一次工具，适合调试。`serve` 提供同样的 MCP 接口。
3. `generate` 启动受限客户端，自动连接 `serve`。模型用 `manual` 阅读当前阶段的指南，可调用具名工具查询几何，通过 `generation` 提交候选或请求检查。宿主在独立进程运行 Blender。
4. `review` 核对记录以及当前候选的验证状态。正式归档时另存最终审计摘要，用 `--head` 比对。运行期间不要修改源码或指南，改动会使旧指纹失效。

## 第一步，准备源模型

先新建独立的输出目录。下文命令放在同一终端中执行。

```sh
conda activate artiagent
mkdir -p outputs
R=$(mktemp -d "$PWD/outputs/run-XXXXXXXX")
```

**已经有 URDF** 时直接运行下面两行，然后跳至第二步。把输入路径换成自己的。

```sh
SOURCE="$R/source"
python main.py prepare /path/to/model.urdf --work "$SOURCE"
```

**想从图片开始** 时改用下面这组命令。先限制最多四次虚拟建模尝试，再让 Codex 提交 `model.py` 源码和关节规格。确认生成成功、在预览中检查比例和关节后再继续。

```sh
echo '{"author_limit":4}' > "$R/virtual.json"
V=$(python main.py freeze "$R/virtual" --virtual --contract "$R/virtual.json" | python -c 'import json,sys; print(json.load(sys.stdin)["anchor"])')
echo "$V"
python main.py generate "$R/virtual" "$V" '根据参考图创建虚拟关节模型，检查所有关节和比例。' --image input/pixar.png
python main.py review "$R/virtual" "$V"
SOURCE="$R/virtual/$(cat "$R/virtual/current")/asset/prepared"
```

此处的虚拟关节给出期望轴和行程。实体连接在下一步生成。已有自己的 Blender 源码时也可以离线执行 `python main.py author examples/generation/model.py examples/generation/spec.json --out "$R/example"`，再设 `SOURCE="$R/example/prepared"`。

## 第二步，冻结制造任务

先读 `$SOURCE/source.json`。根据模型填写 `$R/contract.json`。可从[双件示例](../examples/generation/contract.json)复制并调整。示例中的 `pivot`、编辑盒、间隙、行程和偏差阈值只适用于这个示例。

- `edit_region` 用装配坐标下的毫米盒限定可以改动的区域。可按 link 细分。
- `fixed_plan` 固定打印床和工艺，`gap_mm` 固定接口间隙范围。
- `tests` 明确哪些运动、偏移和连接件要复测。没有定义的使用条件不能从结果中推断。
- 可选 `compile_limit` 控制迭代预算。`growth` 可授权有界扩区，详细条件见 [region_expansion.py](../verification/refinement/region_expansion.py)。

```sh
A=$(python main.py freeze "$R/physical" --source "$SOURCE" --contract "$R/contract.json" | python -c 'import json,sys; print(json.load(sys.stdin)["anchor"])')
echo "$A"
python main.py call "$R/physical" "$A" inputs
```

实体任务的 `freeze` 会在确定初始编辑区域后自动执行 C1，原始结果保存在 `$R/physical/seed/synthesis.json`。无需先启动 Codex。虚拟建模阶段没有这份报告。

## 第三步，检查机构建议

先看摘要里的目标运动障碍、缺失约束和候选位置。需要追查某个建议时查看对应的完整关节记录。下面的 `pivot` 指示例关节，请替换成模型中的实际名称。

```sh
python main.py synthesize "$R/physical/seed"
python main.py synthesize "$R/physical/seed" --joint pivot
python main.py synthesize "$R/physical/seed" --full
python main.py call "$R/physical" "$A" joint_analysis '{"joint":"pivot"}'
```

命令格式为 `python main.py synthesize WORK [--full | --joint NAME]`。前三条命令用当前代码离线重算，结果输出到终端。`WORK` 也可指向包含 `source.json`、`inputs/`、`constraints.json`、`edit_region.json` 的候选目录。此时仍分析源几何，采用该候选目录的编辑范围。单独的 `prepare` 输出尚缺宿主约束。历史实验复核请保留原始冻结报告。

最后一条命令经过会话权限和审计。实体会话的 `manual()` 和 `generation(action="inputs", arguments={})` 均带 `synthesis` 摘要。独立 MCP 工具 `joint_analysis(joint="pivot")` 返回该关节完整证据。若 Agent 已获准扩区，会话按当前授权重算，初始冻结报告保留。

[具名 MCP 工具](typed_tools.py)将参数名、向量长度和可选值直接暴露给 Codex。按用途选择工具。

| 操作 | MCP 工具 |
| --- | --- |
| 查看自动分析、查原件局部材料、六向通道和单轴路径 | `joint_analysis`、`local_geometry`、`available_space`、`existing_constraints` |
| 查截面、射线、两件关系、拓扑和连通区域 | `section`、`ray`、`pair`、`topology`、`components` |
| 估算轴孔配合和支撑间距 | `fit`、`bearing` |
| 匿名比较两份已编译的关节设计、记录视觉判断 | `visual_pair`、`assess_preference` |

具名工具沿用同一套会话权限和审计。旧的 `generation(action="query", arguments={...})` 仍可调用。查源几何时，使用 visual 的 module 名。一个 link 只有一个 visual 时也可以直接用该 link 名。查已编译的候选时设置 `domain="build"` 并使用实际分件名。[C1 说明](../synthesis/README.md)包含示例与数学假设。

## 第四步，生成并回放

```sh
python main.py generate "$R/physical" "$A" --progress '先测量原件，补全实体连接。根据反例局部优化并对最终候选执行 verify。报告未解决问题。'
python main.py review "$R/physical" "$A"
```

`--progress` 将 Agent 的公开说明、工具调用和构建阶段实时写到终端的标准错误流，标准输出仍为最终 JSON。Windows 的 `run.ps1` 默认启用。连续射线查询按次数汇总，客户端运行期间若 15 秒没有可显示的事件，会提示等待时长。等待提示仅说明本地进程仍在等待，不能证明远端正在计算。

在会话目录查看 `codex-*.progress.log` 的时间线、`codex-*.stderr.log` 的原始诊断和 `codex-*.jsonl` 的原始事件。只有客户端明确报告切换到 HTTPS 时，时间线才会显示已切换。工具调用完成、编译结束、独立验证通过是三个不同的状态。以当前版本的 `review` 和完整报告为准。

实体实验结束后，`generate` 根据当前候选的审计记录导出展示文件。使用 `run.ps1` 时文件位于实验根目录，与 `result.json` 同级。自定义会话目录名为 `session` 时也使用父目录，其他目录名则使用会话下的 `exports/`。导出不会更改候选、验收报告或实验退出码。

- C1 的 `model.blend` 保留装配零位的独立网格，`assembly.png` 和 `exploded.png` 分别展示装配状态和分离布局。`preview.html` 可按指定的手轮坐标联动播放。
- C2 的 `simulation.mp4` 使用存档中的 MuJoCo 位姿，需要 PATH 上的 C++17 编译器和支持 `libx264` 的 FFmpeg。缺少轨迹时跳过视频，超时轨迹保留实际终止状态。`verification.html` 可离线播放独立验证路径和下载复核记录。
- C2 的每个打印盘都保留原编号。用 Bambu Studio 打开 `plate-01.3mf` 查看排版，打开 `plate-01.sliced.3mf` 预览切片路径。仅复制该盘切片检查通过的切片文件，跳过原因记录在 `exports.skipped`。导出不会重新切片，打印前仍需核对制造验证报告。
- 查看 `exports.files`、`exports.preserved` 和 `exports.errors` 了解各文件的生成情况。有 `result.json` 和 `session/` 的旧实验可执行 `python main.py export-results <实验目录>` 补齐缺失文件。已有同名文件会保留。此命令只核对存档并导出，不调用模型，也不重新验证。

Agent 根据 C1 证据选择机构，在 `plan.design` 中解释采用或放弃建议的理由，通过 `submit` 提交完整 `design.py` 和计划字段。已有脚本不会自动成为本轮候选。保存返回的报告路径、候选快照、anchor 和审计摘要，区分已验证、失败、未知及预算耗尽。

### FDM 制造方案与复核

对于多件 FDM 输入，C1 的 `synthesis.fabrication` 在六个主方向比较源几何的接床、离床和悬垂情况，列出分件、共印及局部组合候选。Agent 决定分组和安装方式。初筛没有验证修改后的几何、支撑或装配。

C2 按每个打印单元的共同坐标核对各成员的起印高度。在切片器可用且存在多个可行朝向时，同一分组最多试切三组布局，保持显式指定的打印面和工艺参数。试切记录在构建目录的 `pose_trials/`。系统根据切片警告、悬空、支撑移除和轮廓偏差比较布局，对选中姿态再单独排盘、切片、检查。所有候选都可能受阻。单次试切的通过不能替代最终验证。

`compile` 和 `verify` 返回的 `print_review` 包含试切对比、最终切片警告和需复核的成员。检查 `fabrication_route.gates` 中的 `floating_components`、`support_feasibility`、`support_removal` 和已声明螺纹装配的 `thread_printability`。未观测到实际支撑移除或首次活动时保留相应未知项。修改打印分组需重新说明装配顺序，并重新验证运动、防脱和制造条件。

受限 `compile` 和 `verify` 会尝试按原路径编号在候选网格上回放源模型的额外运动和越界运动。回放只作诊断，按声明归属把同一运动组的零件刚性绑定。连接件相对滑脱、新出现的耦合运动和全行程可用性仍需独立验证。缺件、初始干涉或分组不明时先处理未知项。

完整记录见候选 `report.json` 的 `source_replay`。工具摘要按关节列出仍可通过的偏离路径 `surviving`、越界路径 `overtravel`、受阻路径 `blocked` 和未判定路径 `unknown`。即使扩区，回放仍沿用初始冻结路径，方便逐轮比较。

如有偏离路径仍然通畅，到 `joint_analysis` 中按编号找到位移、转角与关联约束，结合候选截面定位缺口，再决定是否调用修订工具或直接改稿。修改后重新编译，比较前后路径，并复查规定运动、装配、防脱和保形。只有任务要求实体止挡时才把越界当作修复目标。回放不会自动修改模型。

## C2 成对偏好评审

新建的 guided 实体会话中，第二份可比较的草稿调用 `compile` 后会附带 `visual_pair` 和匿名图片。相同几何跳过自动拍照。在用的 Codex 客户端看图并通过工具提交意见，无需另配视觉 API。独立调用 `main.py verify` 不会请求模型。原生基线和 `c2_only` 对照不启用这组修订工具。

默认比较最近可用的草稿和新草稿，已有推荐时尽量延续上轮保留的版本。每次自动选一个靠近改动的关节。也可以从 `history` 找两份已编译的 `snapshot`，用具名 MCP 工具 `visual_pair(before, after, joint)` 指定基准、候选和关节。上排 A、下排 B 的顺序随机，并不对应提交顺序。端点图按目标姿态摆放，不能证明机构能到达该位置。

模型向 `assess_preference` 提交当前 `pair_id`、`choice`（`A`、`B` 或 `tie`）、图中可见的 `view`、具体部位 `location`、依据 `reason` 和建议 `suggestion`。平局也要说明比较的位置，可以明确建议保留原状。更改设计后请重新取图。每张图只记录一次选择。

`preferred_snapshot` 是视觉选择，平局时为空。`recommendation` 对照物理证据给出保留、推进或复核建议。若几何、行程、装配或制造证据退步，外观偏好无法覆盖这些结果。不按外形百分比判定美观。投票不会切换模型或消耗编译次数。需要切换时用 `select`，最终执行 `verify`。用 `review` 的 `visual_preferences` 回看决定和对应的版本。若沿用同一个 Codex 会话，评审者仍可能认出自己生成的设计。

## 按关节功能验收

实体会话默认采用 `--acceptance joint-function`。Agent 优先保证零件完整、装配可行、目标行程和受保护的外形，再判断在明确的工况假设下仿真是否支持预期功能。两项目标都有证据，且本轮 Agent 对当前复验结果给出 `pass`，即可停止。实物首动、实际拧紧力和耐久性另列，缺少这些实测不需要返工。

`verify` 和 `review` 返回的 `function_targets` 列出阻碍两项目标的检查。全程驱动和保角工况按关节核对。排板、切片和装配仍需有可复核的路线。明确的任务限制仍需满足。全量制造报告保持原判，功能通过不表示可以直接打印。需要以严格自动检查作为退出条件时，显式指定 `--acceptance fabrication`。

```sh
python main.py generate "$R/physical" "$A" --acceptance joint-function '保住规定行程和装配，针对可回放的越界路径做局部修复，再独立复验。'
```

C2 为可回放的反例返回 `witness_id`。客户端用 `locate_witness` 读取对应的关节和路径，必要时用 `range_extent` 测量沿原路径还能走多远。修改几何后，用 `replay` 检查同一个编号，并用 `verify` 从冻结输入重建。最后，客户端通过 `assess_function` 把功能判断（`pass`、`fail` 或 `inconclusive`）及理由绑定到最终报告的哈希。报告分别保留严格几何检查与功能判断，两者均有各自的证据范围。

## 按需读取关节知识

实体会话中，MCP 的 `manual()` 返回四份基础指南和 `references` 目录。Agent 可以用 `manual(reference="joint_taxonomy")` 单独读取关节分类。其余三个名字是 `retention_strategies`、`assembly_strategies` 和 `fdm_design_priors`。虚拟阶段只提供该阶段的基础指南。旧动作 `joint_options` 已停用。

想在本机看 Agent 实际读到的内容，可以在上面的实体会话冻结后运行下面的命令。

```sh
python main.py call "$R/physical" "$A" manual '{"reference":"joint_taxonomy"}'
```

每次读取都会在 `audit.jsonl` 记录请求和返回内容的摘要，不消耗编译次数。可以据此核对某次实验读过哪些资料。读取记录本身不能证明 Agent 采用了其中的建议，选型理由请看 `plan.design`。参考文档与代码一起冻结，修改后请新建会话。

## 代码分工

[launch.py](launch.py) 配置独立工作目录、只读客户端和 MCP。[server.py](server.py) 提供 MCP 接口、返回文字与图像。[session.py](session.py) 检查权限、快照、预算和审计记录，分发 C1 合成和 C2 验证与修订操作。[cli.py](cli.py) 只处理命令行。直接运行开发命令可以调试算法，论文实验应另存受限客户端记录。

## 行程优先的对照实验

宿主在冻结前可设置 `guidance`。默认 `guided` 返回 C1 设计建议、C2 独立验证证据和局部修订工具。`c2_only` 只给基础几何查询、建模接口、C2 检查和相同的外观测量，允许 Agent 自行修订。为便于复现，保留实验标识 `c2_only` 和 `manual().optimization` 字段。后者在完整组提供 [C2 修订指南](../skills/refinement.md)。两组都必须按相同的输入、行程、编辑权限和预算独立重建。

具体命令和结果口径见 [实验说明](../examples/loop/README.md)。
