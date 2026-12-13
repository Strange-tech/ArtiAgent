# ArtiAgent

把已有虚拟关节转换为能装配、能沿目标轨迹运动、能限制额外运动的实体连接。也可以先从图片生成虚拟模型。两步都用 Blender 原生 Python 建模。宿主先从原件计算缺失约束、候选安装位置和尺寸区间。Codex 据此选择具体结构并编写 Blender 模型。宿主再独立检查、保存反例并记录每次修改。

## 按论文读代码

| 先看哪里 | 回答什么问题 | 关键入口 |
| --- | --- | --- |
| [C1 合成](synthesis/README.md) | 原件已经限制了哪些运动，哪里还有空间加材料？ | [`analysis.py`](synthesis/analysis.py) 组织路径探测、安装位置搜索和机构排序。Agent 读取证据并写 `design.py` |
| [C2 验证与修订](verification/README.md) | 能否装配并走完规定行程？若能绕过限位，怎样修订并复验？ | [验证](verification/validation.py) 记录证据，[反馈](verification/feedback.py) 汇总可回放路径，[修订工具](verification/refinement/README.md) 帮助 Agent 选择改法 |

[modeling](modeling/README.md) 运行隔离的 Blender，导出网格、URDF 和预览。[generation](generation/README.md) 连接 Codex CLI，冻结输入和验证条件。`main.py` 只启动命令行。`assets/` 存数据，`outputs/` 存每次独立运行。

Agent 读四份短指南，分别是[建模](skills/modeling.md)、[机构选择](skills/mechanism_design.md)、[制造检查](skills/fabrication.md)和[反例引导的修订](skills/refinement.md)。可以直接写 `bpy` 和 `bmesh`，无需选模板或切换后端。

实体设计阶段，Agent 按需查阅[关节分类](skills/references/joint_taxonomy.md)、[防脱](skills/references/retention_strategies.md)、[装配路径](skills/references/assembly_strategies.md)和 [FDM 尺寸与校准](skills/references/fdm_design_priors.md)。例如，转轮已有轴孔时，先检查它能否侧倾或沿轴滑出，再决定补支撑还是补止退。选型依据写入每个候选的 `plan.design`。

## 关节生成和检查

- **C1** 依据目标自由度、局部几何和操作方式选择结构。[机构分类和用法](skills/references/joint_taxonomy.md)覆盖 21 类结构与 3 个补充导向模板。受限会话可用 `joint_template()` 查看参数，用 `asset()` 将角色网格导入 Blender。
- **C2** 独立读取编译后的实体，执行[结构专项检查](verification/joint_protocols/README.md)和[多坐标行程检查](synthesis/multi_dof.md)。几何、接触驱动、装配制造和实物测量分别报告。柔顺、磁力和载荷相关的估计均标明适用范围。
- [A1 共印校准](verification/README.md#a1-共印校准)提供带实测表的试片。缺少实测时可复核数字条件，保留未测项。

## 在本机运行

在项目根目录执行。沿用本机 `artiagent` 环境即可。新环境需要安装 `requirements.txt`，运行 MCP 另需 `requirements-generation.txt`。Blender 单独安装，可用 `BLENDER_BIN` 指定可执行文件。目前原生建模依赖 macOS 的 `sandbox-exec`，缺少隔离时拒绝执行。可选的动力学和切片另需引擎及配置。

```sh
conda activate artiagent
python -m pip install -r requirements.txt -r requirements-generation.txt
python main.py --help
mkdir -p outputs
RUN=$(mktemp -d "$PWD/outputs/demo-XXXXXXXX")
python -m generation.smoke "$RUN/smoke"
```

这条离线示例无需模型账户。它通过 MCP 建一个双件转轴，做 C1 查询，编译两次并全量验证。预期能转动，也能沿轴滑脱，所以最终应为 `blocked`。末尾 JSON 给出报告、反例和交互预览。想读完整输入可打开 [examples/generation](examples/generation)。

已有 URDF 时直接跳过图像生成。在同一个终端中把路径和关节名换成自己的。

```sh
python main.py prepare /path/to/model.urdf --work "$RUN/source"
python main.py query "$RUN/source" '{"domain":"source","op":"local_geometry","joint":"pivot","radius_mm":12}'
```

`prepare` 输出关节名、源网格、`design.py` 和初始 `plan.json`。初始文件还需要实体连接和装配计划。开发时可以修改这两个文件，再运行 `python main.py compile "$RUN/source"` 和 `python main.py verify "$RUN/source"`。正式实验请按[受限实验指南](generation/README.md)先冻结输入。训练或对比时保持相同的测试、预算和许可区域。

## 在建模前查看 C1

按[受限实验指南](generation/README.md)对实体任务执行 `freeze`，系统会自动把逐关节分析写入会话的 `seed/synthesis.json`。假设实体会话目录是 `$R/physical`，可以离线重算并查看结果。

```sh
python main.py synthesize "$R/physical/seed"
python main.py synthesize "$R/physical/seed" --joint pivot
python main.py synthesize "$R/physical/seed" --full
```

把 `pivot` 换成实际关节名。也可以传入已有候选目录，按该目录的许可区域重新分析原始几何。命令不修改模型、不调用 Codex。分析方法和适用条件见 [C1 说明](synthesis/README.md)。

受限 Codex 通过 `manual()` 和 `generation(action="inputs", arguments={})` 获得摘要。需要证据时调用 `joint_analysis(joint="pivot")`，也可使用独立的带类型查询工具。原有 `generation(action="query", ...)` 仍可用。

## 如何解释结果

受限实体会话的 `compile` 和 `verify` 会尝试在候选实体上回放 C1 发现的偏离和越界路径。回放按声明归属刚性分组，只提供诊断线索。路径仍通畅时，Agent 可结合目标行程、装配和外观选择修改。回放不会改模型。修改后重新检查原路径，并独立搜索新路径。

只改计划可以复用未变化的几何。任意 Python 代码或输入网格改变时，保守地重建各件。最终 `verify` 跳过增量缓存。报告里的通过只覆盖实际执行的检查。搜索未发现偏移不能证明上界，规定运动无碰撞也不能保证连接可靠。材料、配合、负载、切片和实物验证分别报告。

## 迁移与开发

原顶层优化模块已并入 `verification/refinement/`。独立的路径复现和外观测量在 `verification/` 下。旧实验记录中的 C3 对应现在 C2 的修订环节。

旧入口统一改用 `python main.py`。旧会话绑定了原程序和文档的指纹，保留原记录，新实验从原始 URDF 或图片重新冻结。旧建模脚本需要转换为原生 Python。旧实现可通过 Git 历史查看。实验数据、构建产物和单独维护的 Overleaf 工作树保存在本地。

回归测试用 `python -m unittest discover -s test -v`。测试包括隔离边界、C1 查询、C2 验证、反例修订与复验。请同时查看跳过项和未验证属性。

### 复测已生成的实体

在项目根目录执行 `python main.py c2-evaluate "$BUILD" --slice-a1 --dynamics --fine --output "$RUN/c2-test"`。输入为一次完整构建目录，输出路径须为新目录。独立生成 A1 刀路和自由刚体实测轨迹。配置与证据范围见 [C2 复测指南](verification/README.md#c2-复测既有终稿)。
