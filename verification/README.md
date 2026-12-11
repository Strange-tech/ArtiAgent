# C2 · Physical Constraint Verification

**给定已经生成的实体，几何本身能否约束运动？**

完整构建从 [validation.py](validation.py) 的 `evaluate` 进入 [compiler.py](compiler.py) 的 `compile_design`。先看 [motion_range.py](motion_range.py) 判断行程，再看 [finite_motion](finite_motion/README.md) 查偏移和防脱。实际运行哪些检查取决于冻结的实验合同。

| 论文问题 | 先读哪些实现 | 结果怎么理解 |
|---|---|---|
| Motion Range Fidelity | [motion_range.py](motion_range.py)、[range_axis.py](range_axis.py)、[range_escape.py](range_escape.py) | 检查规定行程和两端越界，区分沿轴限位与耦合绕行 |
| Motion Coverage | [coverage.py](finite_motion/coverage.py)、[motion_coverage.py](motion_coverage.py) | 检查规定运动能否走通。通过后仍可能侧倾或脱落 |
| Bounded Unintended Motion | [unintended_motion.py](unintended_motion.py)、[pose_error.py](finite_motion/pose_error.py)、[search.py](finite_motion/search.py)、[paths.py](finite_motion/paths.py) | 固定测量点，对同一个理想角计算最大点误差。已回放的可达反例提供下界 |
| 额外运动上界 | [bounds.py](finite_motion/bounds.py)、[annular.py](finite_motion/annular.py)、[sleeve.py](finite_motion/sleeve.py) | 对支持的几何类型和指定刚体分组寻求数值上界。未得到上界时保留未知 |
| Connector Retention | [connector_retention.py](connector_retention.py)、[physical.py](finite_motion/physical.py)、[retention.py](finite_motion/retention.py)、[operation.py](finite_motion/operation.py) | 分开记录主动拆卸、使用过程中的意外脱离和人为预先松动后的敏感性 |
| 局部修复是否可能 | [locality.py](finite_motion/locality.py) | 在给定最小间隙和编辑盒等假设下，检查是否存在局部修改无法阻挡的反例。如何扩区交给 [C3](../optimization/README.md) |
| 对阈值的敏感性 | [tolerance.py](finite_motion/tolerance.py) | 用同一组上下界比较多个阈值。1 mm 是实验设定，不能替代任务要求 |

[瞬时自由度](mobility.py)只看给定接触法向允许的瞬时运动。有限运动搜索还考虑有间隙时的连续路径。整圈参考角下的误差与硬限位误差应分别报告。任何数值上界都应同时注明几何假设、自由运动组和参考角范围。

## 先检查规定行程和两端限位

一个风扇要求从 −33° 转到 +46°。如果机头能转整圈，旧的 `motion` 检查仍会通过，因为这段行程确实能走通。现在还要读 `report.json` 中逐关节的 `motion_range`。先看行程，再看连接件防脱和偏轴误差。小幅晃动无法抵消越界。

| 先看哪项 | 要回答的问题 |
|---|---|
| `coverage` | 从装好后的零位出发，能否沿规定轴连续走完整个输入区间？ |
| `lower`、`upper` | 到达端点后，还能沿同一轴多走多少？哪一对零件发生干涉？ |
| `nominal_status` | 只允许沿轴运动、保持原零件分组时，行程和两端是否都满足要求？ |
| `escape` | 侧移、倾斜或组合运动能否绕过挡块？ |
| `status` | 综合证据后，是否找到反例或仍有未决项？ |

`compile` 快速检查轴向行程。`verify` 进一步收紧端点区间，尝试绕过限位。独立搜索还检查已回放路径的行程，原分组下的越界记入 `tree_overtravel`。允许一个连接件独立移动时找到的路径单列为 `free_connector_overtravel`，需要判断这种移动能否在使用中发生。

**有限关节的验收规则。** 规定行程受阻或确认超出任一端公差时记为 `fail`。即使沿轴通过，仍可能绕过挡块。当前没有排除所有绕行的通用证明，未发现越界时总项保留 `unknown`，会阻止完整验收通过。缺件、零位不明或预算耗尽也可能导致未决。其他独立检查仍可继续返回诊断。

### 先声明输入范围的含义

- `bounded` 是有限旋转关节和滑块的默认模式。必须走完原区间。默认两端额外行程均为零，便于严格复核输入。实际容差应按功能在生成前指定。
- `coverage_only` 适合只要求最小行程的任务，例如盖子至少打开 90°。这时不要求它恰好在 90° 停住。
- `continuous` 用于连续旋转。即使原动画只演示小角度，也要检查能否连续转过整圈。没有上下限挡块要求。

宿主在冻结前把以下字段合并到 `constraints.json`。关节名必须与 `source.json` 一致。数组顺序是下端、上端。两个值都表示允许向外多走的非负距离。公差不缩短规定行程。

```json
{
  "independent_c2": {
    "overrides": {
      "tilt": {"range": {"mode": "bounded", "tolerance_deg": [1, 2]}},
      "slide": {"range": {"tolerance_mm": [0.2, 0.4]}},
      "lid": {"range": {"mode": "coverage_only"}}
    }
  }
}
```

例中若 `tilt` 输入为 −33° 到 +46°，就必须能到达这两个端点，且不能低于 −34° 或高于 +48°。示例数值只演示配置。旋转公差用度输入，冻结后和原始证据用弧度。滑块用毫米。

新合同将规则写入 `c2_contract.json` 的逐关节 `range`。更换要求后另建实验并重新冻结，保留旧证据。旧版 v1 合同没有独立的限位配置，复查时按关节类型使用上述默认规则。旧参数 `--hard-stops` 控制计算测点偏移时是否把理想姿态限制在输入范围内。`--tolerance-mm` 控制该偏移的参考阈值。两者均不设置行程公差。

### 只复查已有模型的行程

从仓库根目录在 `artiagent` 环境运行。单件复查把 `SEED` 设为原始输入目录，`BUILD` 设为含 `source.json`、`plan.json` 和装配姿态 STL 的构建目录。批量复查读取配对归档中各案例的 `evaluation.json`，采用每个方法的末次提交。

```sh
python -m verification.range_audit "$BUILD" --seed "$SEED" --output outputs/range-single
python -m verification.range_audit outputs/c1-rerun-ihFp3NaC --output outputs/range-study --workers 3
```

可在命令末尾加 `--rotation-deg 1 2 --slide-mm 0.2 0.4`，同时换一个输出目录。这会为本轮复查统一覆盖相应有限关节的端点公差。原合同和模型不变。此命令只检查静态几何、规定行程与限位绕行，不需要重新生成模型。完整独立验证仍用下文的 `c2-audit` 或 `c2-compare`。

打开输出目录的 `index.html` 查看各端点。页面调节公差只会重新解读已有证据。要按新公差重新搜索，须另跑一次。汇总见 `ranges.csv`、`ranges.json`，单件路径见各子目录的 `range.json`。完整三组对照把行程图放在 `ranges/index.html`。

### 如何读一个端点

- `clear_extra` 是连续可达的额外行程下界。沿 `replay` 中从零位开始的坐标即可重放。旋转角保留圈数。
- `blocked_extra` 是已发现碰撞的位置，给出沿轴首次受阻的上界。接触点可能更早。部分盒形滑块还可得到更紧的 `stop_extra`。数值空缺时不能自行补零。
- `unrestricted` 表示在当前分组下可沿该方向持续运动。例如，整圈无碰撞的旋转可重复。单个端点被挡住不能证明其他路径也过不去。

[range_axis.py](range_axis.py) 检查沿轴区间，[range_escape.py](range_escape.py) 搜索绕行，[motion_range.py](motion_range.py) 合并判定。检查假定零件已就位，其他关节静止，采用名义刚体几何。装配可行性、正常使用中的受力和打印误差仍需单独验证。这次改动限于 C2，未给 C1 新增自动挡块生成，也未给 C3 新增限位修复策略。

## 构建与制造检查

| 模块 | 已检查的内容 | 边界 |
|---|---|---|
| [geometry.py](geometry.py)、checks、solids | 实体有效性、连通性、零位相交、声明的间隙 | 局部表面间隙仍需单独检查 |
| [motion_coverage.py](motion_coverage.py) | 沿指定关节轴自适应检查运动路径 | 一次移动一个关节，其余保持零位 |
| [assemblability.py](assemblability.py)、thread_motion | 按给定顺序检查直线安装、螺旋旋入、退出和轴向防脱 | 不自动搜索全部装配顺序，未模拟弹性卡扣 |
| preservation | 比较指定编辑区域外的体积差 | 未提供 edit_region.json 时标记未知 |
| [manufacturability.py](manufacturability.py)、manufacturing | 朝向、壁厚采样、接触面、排板、分件 STL、3MF、可选切片 | 薄边可能误报，平面接触不等于真实首层附着 |
| physics | 独立 simulate 命令用 MuJoCo 检查用户声明的自由刚体、固定件、摩擦和载荷 | 仅限显式基本体，常规编译不会自动推断代理或提升验收结论 |

## 扩展检查

见 [实验指南](../generation/README.md)。原表描述默认编译范围。冻结的 constraints.json 可增加必须执行的 coupled 和 play 检查。独立的 order、contacts、gravity、simulate、preview 仅产生诊断，不能替代 verify。单独运行 play 输出有限路径反例下界，未越界仍为 unknown。旧工作区在新增指纹字段后需重新编译才能使用依赖当前构建的工具。

## 读取证据

每轮创建 `runs/build-*/`。根目录 STL 是装配零位，print/ 中的 STL 是摆放后的打印姿态。失败网格隔离在 rejected/。缺件时继续执行独立检查。通过 query 请求局部剖面、相交体积或异常边，并查看返回的 PNG。装配运动使用装配坐标，壁厚位置使用打印坐标。

compile 按完整 design.py、源网格和 Blender 渲染环境识别可复用的零件。只改计划时可以复用未变的零件。修改任意建模代码或源网格后会重新渲染全部零件，避免遗漏 Python 中的动态依赖。网格及检查条件不变时仍可复用成对查询。验收使用 verify 重新渲染并计算全部检查。两者都输出摘要及完整报告路径。status 只读历史记录，无法证明当前编辑后的结果。

退出码 1 表示执行失败或有阻碍，2 表示还有未知项，0 表示报告中没有失败或未知。只有当前版本的 verify 返回 automatic_checks=validated，才可声明规定范围内的自动检查通过。print_ready 仍为 false。任何实物结论需独立证据。

切片需要 BAMBU_STUDIO_BIN、BAMBU_MACHINE_JSON、BAMBU_PROCESS_JSON、BAMBU_FILAMENT_JSON。只重新排板可执行 `python -m verification.repack "$BUILD" --bed 256 256 256 --auto --provisional`。请按真实设备修改尺寸，确认尺寸后去掉 --provisional。重新排板保留原验证结论。

查询返回的 current 比较 design.py、计划、源描述、约束、编辑范围、修复记录和输入网格的指纹。旧报告缺少指纹时返回 null。外部库、切片配置等变化仍需主动重新验证。退出码表针对 compile 和 verify。physical_simulation 单独报告，未接入求解器时保持 unknown。

## 生成前检查与配对复验

从仓库根目录在 artiagent 环境运行。以下 W 是已有工作区，NEW 是尚不存在的新路径。

```sh
python main.py preflight W
python main.py preflight W --output NEW
python main.py verify NEW --no-views
```

第一条只读。第二条复制输入和候选设计，在副本中执行保守修复。prepare 和受限生成的宿主也会处理源网格。修复只尝试合并相近的边界顶点、消除退化或重复面、缝合边上的 T 形接点及修正绕序。接缝位移预算为 0.003 mm。修复前文件和哈希保存在 source_original，逐件结果在 source_quality.json。修复后仍需复核。接缝位移预算仅约束局部操作，整网格 Hausdorff 误差尚未证明。额外检查有向体积是否超过包围盒体积，以筛出部分重复覆盖的闭合网格。通过这一必要条件仍可能存在自相交。

受限生成的 inputs 在第一次建模前返回 preflight。存在 edit_region.json 时，先在各零件静止坐标扣掉所有编辑盒，再比较剩余材料的相交体积。零位和每个活动关节的九个等间隔姿态均纳入筛查，每个零件对记录找到的首个冲突。当相交体积超过两个链接合计允许修改量和碰撞容差时，返回零件对、姿态、相交盒与超额体积。结论以当前输入实体和冻结的目标运动为条件。没有反例时 feasible 为 null。该筛查不替代成品的连续扫掠。没有编辑区域时跳过保护区部分。源链接无效时明确列出，并跳过涉及它的碰撞推断，其他有效链接继续检查。

- geometry 和 components 按闭壳嵌套、方向和材料连通性计数。内腔单列，腔中独立实体仍算断件。
- motion 保留原有碰撞判据。每对零件的查询上限按需从 1024 提升至 4096、16384、65536，细分深度依次为 13、16、18、20。sweeps 记录实际查询数和升级历史。耗尽预算或接触无法分辨时仍为 unknown。此预算只针对规定运动。
- preservation 保留原始 added_mm3、removed_mm3 和 raw_status。超限时另用 Blender 原样导出作为校准参考，比较候选和参考的区域外对称差。若只在校准后通过，reference 为 unchanged_blender_export，严格尺寸要求仍由 export_fidelity 阻断。

对包含每例 review.json 的可信本地归档，可以逐例独立重建。原设计、计划和约束保持冻结。仅在可信归档上使用，此命令会调用本机建模程序。

```sh
python -m verification.revalidate ARCHIVE NEW_BATCH --jobs 2
python -m verification.compare_runs NEW_BATCH/* --output comparison.csv
```

可用 --cases 选择样本，用 --raw 建立不做新预处理的对照。复验调用与 verify 相同的全量验证器，省略预览图。正常完成复验不代表设计通过，逐项结论以 report.json 为准。比较程序检查报告指纹、设计与约束一致性及修复记录。

## 分段装配、固定连接与自适应编辑范围

宿主可在 freeze 的合同中加入 `"adaptive_region": {}`。宿主先冻结原地标，再按原始零位与每轴九个姿态寻找受保护材料的重叠。将重叠体积映射回两个零件各自的静止坐标，候选盒向外扩 padding_mm（默认 0.8 mm），选择累计新增开放材料比例较小的一侧。最多重复 rounds（默认 12）轮。每个链接额外开放的原材料体积不超过原件的 max_fraction（默认 0.30）。这个上限不约束空域大小，也不保证全局最小改动。原合同和扩展合同分别记录。未解决的冲突和无效输入仍会阻断。生成客户端不能扩大编辑范围。

固定连接支持将固定子链接并入父链接对应的同一个打印件。预处理按近邻表面尝试生成桥接实体，默认 bridge_mm 为 5。生成器可以读取 region_policy.json 的 fixed 条目，通过 asset(bridge_asset) 导入桥接网格并与两侧材料求并，并在 plan.fused 中声明子链接到输出件的映射。保持检查对合并后的原材料并集和该组授权区域计算，原窗口下也单独计算。验证要求成品材料连通并与两侧源材料均有正体积交集。局部保真、薄壁和载荷另计。独立零件的固定连接缺少证明时为未决。

带自适应合同的生成默认启用 auto_route，也可以在普通计划中逐步启用。先检查原直线路径，必要时搜索轴向撤出长度、侧向离开及绕世界轴转动的候选。显式 route 可指定多段平移和旋转。每段用位移上界细分检查，最终射线必须通到全部已装件包围盒之外。螺纹旋入段独立保留。order 在倒序拆件中搜索安装顺序。报告中的路线按退出方向记录，安装时反向回放。手部、工具、弹性和摩擦不在此路径检查内。搜索失败仅针对检查过的候选。

当固定接口的接触采样点共线时，桥接盒覆盖采样端点之间的整段，避免只连接一端留下非流形边。桥接仍受材料预算和第三方干涉检查约束，不能保证覆盖所有未采样的接触。

顺序搜索 order 在同一次调用内复用相同几何和轨迹的成对结果。time_limit_s 默认 180 秒，可设为 0 到 900 秒。它是软时限，在候选与距离查询之间检查。超时返回 unknown 和 time_limit_reached，不撤销已有证据，也不改变独立验收的预算。

运行期间可直接查看当前构建的 progress.json。stage 表示当前阶段，transitions 记录每次切换时的累计秒数，updated_unix 记录最后一次阶段切换。装配按步骤、运动和反例搜索按关节更新。单次几何查询过程中不刷新。finished 表示编译阶段结束，最终结论仍须查看 report.json 和当前会话验收。

## C2 独立验证

新版入口为 [independent.py](independent.py)。常规快速编译保留基础诊断。完整 verify 会自动运行独立搜索并在构建目录的 independent 下写入证据。受限 generate 若仅进行过 compile，会在客户端结束后对仍与最终版本匹配的构建做一次宿主侧验证，输出到会话的独立子目录。它不会改变生成次数、自动修改机构或代替完整 verify。

### 单个存档

从项目根目录执行。SEED 是原始工作区或会话 seed，包含 source.json、inputs 和可选编辑区。BUILD 是已有分件 STL、source.json 和 plan.json 的构建目录。输出使用独立目录。

```sh
python main.py c2-audit "$SEED" "$BUILD" --output outputs/my-c2-check --seeds 0 1 2
```

汇总在 summary.json，逐关节证据在 joint-*-seed-*.json，打开 index.html 查看全部可回放路径。单件命令退出码 1 表示存在必测失败，2 表示未决。允许连接件独立移动的额外压力测试单列。没有全局上界或正常使用证据时不能判定整机通过。

### 三组对照

```sh
python main.py c2-compare outputs/c1-rerun-ihFp3NaC --output outputs/my-c2-study --workers 4
```

读取各 case 的 evaluation.json、首次会话末次提交和同一原始 seed。冻结 SHA-256 指纹、规定行程、误差参考值、材料点和预算。不读旧路径作为搜索输入。再次运行可复用匹配的搜索证据。修改源或参数后应使用新目录。比较命令退出码反映实验执行情况，科学结论见 README.md、joints.csv 和 comparison.json。index.html 可离线旋转、缩放、切换关节与种子、回放原分组或增加独立连接件后的路径。

### 代码阅读顺序

1. [contract.py](contract.py) 从源几何固定测点。生成会话可在宿主 constraints.json 的 independent_c2 中指定 seeds、budget、attempts、tolerance_mm、hard_stops。overrides 可按关节指定受保护的 landmarks_mm 和 tolerance_mm。默认完整验证用种子 0，独立对照用 0、1、2。没有足够的受保护点时请提供明确的功能点。当前要求测点仍在对应子件表面。
2. [inventory.py](inventory.py) 结合归属、几何邻近、轴线和装配关系推断独立连接件。检查两向直线移除，记录证据和不确定项。未发现独立件不排除一体化连接失效。
3. [objective.py](finite_motion/objective.py) 对转动使用共同角度，对滑动使用共同位移。默认分开看偏轴误差和规定行程。若要把端点之外的姿态也计入测点误差，可启用 --hard-stops。独立的行程检查仍按冻结规则执行。
4. [new_search.py](finite_motion/new_search.py) 先利用已检查的规定轨迹建立多个起点，再平衡高误差和较少访问的区域。[ns_proposals.py](finite_motion/ns_proposals.py) 将候选刚体运动投影到多个局部接触约束上。线性化只负责提议，接受路径仍需几何检查。
5. [multi_paths.py](finite_motion/multi_paths.py) 允许一个运动子树和一个独立连接件。检查相对运动，复算候选路径。[ns_edges.py](finite_motion/ns_edges.py) 沿边自适应细分，记录尚未排除的局部误差、首次越限区间和经过复核的路径捷径。有限预算不保证找到所有路径、精确首个违规时刻或最短反例。
6. [witness_view.py](witness_view.py) 用实际分件和回放变换生成对照动画。最近表面对是诊断线索，不能直接推断是导致违规的唯一原因。

旧 search、physical、bound 等研究入口继续可用。独立搜索的固定组判定仅在同一次完整构建中存在同一目标、分组、测点及允许角域的有效上界时才可能通过。独立件运动没有施加操作力或被动性条件。需要另外验证实际啮合、正常使用防脱、材料和制造条件。

### STEP 铰链的开度与绕行检查

`python main.py c2-step-range DESIGN` 接受带 FunCAD 场景描述的同轴 STEP 刚体。它从实体接触定位开度，生成偏移候选并连续回放。几何查询和运动区间界在 [step_motion.py](step_motion.py)，候选路径和必经角度检查在 [step_range.py](step_range.py)，局部编辑与有界姿态偏差的复核在 [step_preservation.py](step_preservation.py)。输入范围与实验命令见[工具箱示例](../examples/funcad/README.md)。
