# C2 · Counterexample-Guided Verification and Refinement

**几何能否支持预期运动？哪些动作能绕过限位，修改后还走得通吗？**

| 环节 | 入口 | 职责 |
| --- | --- | --- |
| 独立验证 | [validation.py](validation.py) 和 [independent.py](independent.py) | 从当前几何和冻结要求出发，先检查规定行程与装配，再搜索额外运动。验证器不改模型 |
| 提取与回放 | [range_witnesses.py](range_witnesses.py) 和 [witnesses.py](witnesses.py) | 记录能复现的路径及其 `witness_id`，在修改后检查原路径 |
| 给出反馈 | [feedback.py](feedback.py) 和 [guidance.py](refinement/guidance.py) | 在已有报告上追加外观测量、历史对照和修订建议。建议不覆盖独立检查结论 |
| 修订与复验 | [refinement/](refinement/README.md) | Agent 选择是否改装配路径、局部连接或周边零件。修改后重新编译，最终对选定版本独立复验 |

例如，盒盖能按规定角度打开，稍微抬起后却可以绕过止挡。Agent 可调整现有止挡，先复查目标行程和装配，再重放抬升路径并搜索其他绕行。原路径受阻只能说明这条路径已被挡住。

## 验证证据

### 根据机构选择局部往返试验

在已有构建上运行以下命令。规划和仿真各用一个新目录。对于已声明单输入联动关系的机构，验证器读取原合同。对于已有联动路径但还没有驱动声明的旧模型，参考[剪叉台示例](../examples/closed_loop/README.md)补充 `--mechanisms`。

```sh
python main.py c2-evaluate "$BUILD" --adaptive-plan --output "$RUN/plan"
python main.py c2-evaluate "$BUILD" --adaptive --output "$RUN/probes"
```

[选点程序](physics/critical.py)先找有限行程端点、从动件换向、停歇段、传动比突变、重力负载峰值和方向变化，再寻找不同零件表面的间隙谷值。连续旋转关节按周期处理。短行程可从中间分别向两端测试，长行程会在缺少内部特征时补测中段。若同一对零件多次出现相同相对姿态，优先测靠近行程中部的一处，其他位置列入 `other_occurrences_unverified`。采样分辨率、峰值显著性和合并距离只用于安排试验。未采到的状态仍可能出现问题。

[起点检查](physics/local_geometry.py)按原始运动学摆放每个实体，核对碰撞和初始间隙。施力前先加载重力。驱动件靠近目标并到达后，立即反向施力。每段都要求在施力后到达目标，并有接触记录。重力提前越过目标、数值中断或时间用尽都会在报告中说明。多轴关节仍使用原有的多轴试验。

- `adaptive/selection.json` 记录各驱动件选了哪些起点及原因。程序对每次局部测试使用新的初始状态。
- `adaptive/window-*/` 保存起始变换、接触仿真、实际载荷及逐段比较。可调用 [local_screen.replay](physics/local_screen.py) 重读轨迹，或用 `gravity_control(window_directory, new_directory)` 按相同步长和采样时刻单独观察重力作用。
- `sampled` 表示已经记录了所选局部动作。必须结合从动件实际位移读数判断传动效果。`partial` 和 `unknown` 需查看逐段原因。若已请求的局部测量完成，命令返回 0，未完成时返回 2。局部试验不计入完整周期，也不证明限位有效或实物可靠。

受限会话可通过 `ARTIAGENT_FREE_DYNAMICS=adaptive` 选择局部诊断。普通复验保留原来的全程协议。使用 `--dynamics --bidirectional --cycles 1` 单独复核完整往返。若另有分步解锁、保角或弹性操作要求，还需各自的操作试验。

### 单输入闭链机构

剪叉升降台需要同时观察手轮、滑块、剪叉臂和顶板。按[闭链示例](../examples/closed_loop/README.md)冻结驱动件和联动路径。C1 负责推荐驱动件并标明从动坐标。C2 在三处分别取证。

1. [联动扫掠](mechanism.py)让全组沿冻结路径同步变化，并检查与周围零件的干涉。远端输出要有实测配合间隙支持的零件连接路径。覆盖规定行程不能证明机构不会越程。
2. [接触驱动](physics/free_trial.py)固定底座，其余实体保留六个自由度。逐渐加载重力后，只对驱动件施加力或力矩。从动件通过实体接触运动，组外独立关节保留自己的测试。输出保留每次试验的实际载荷、重试步长和中止原因。
3. [轨迹复核](mechanism_trace.py)按手轮实际转角查理想姿态。先看施力前的变化 `settling_change`，再比较驱动后的实际增量 `end_minus_start` 和理想增量 `expected_end_minus_start`。`peak_tracking_error` 包含初始偏移，`peak_response_error` 仅比较施力后的增量。数值均为采样观测，只有明确的任务公差才触发偏差超限判断。

完整验证会将有证据的观测帧登记为 `witness_id`。用 `locate_witness` 查看输入量、零件、实际姿态与理想姿态，再用 `replay` 解码原始记录。超时前的有效采样标记为 `measurement_only`，不能据此判定机构卡死。修改后需重新运行 `verify`。新版本的运动表现必须由新的接触试验确认。

### 五类物理约束

#### 调节与保持姿态

`joint_use` 固定每个关节的功能。生成者在 `plan.joint_operations` 中选择操作方式。完整验证和草稿编译均返回 `categories.constraint_integrity.operation`。对已保存且声明了使用协议的构建执行 `python main.py c2-evaluate "$B" --operation --output "$R/operation"` 可单独复核。未声明用途的旧构建不会被当成具备锁定能力。

可选的 [MuJoCo 预紧敏感性试验](physics/loaded.py) 使用 `--loaded-hold`，可与 `--fine` 合用。生成时显式设置 `ARTIAGENT_LOADED_HOLD=1` 也会在完整复验时请求此项。只支持所有活动关节均直接用螺丝压紧、两侧平面承压且夹持行程可测的机构。每颗螺丝的头和杆之间保留一个轴向弹性自由度，打印件之间没有虚拟关节。以名义零位、已贴合的承压面和螺纹邻近接触位置为初始条件，单独比较 0、0.01、0.05 mm 的假设伸长和 500 N/mm 的试验刚度。载荷会随接触和弹性形变变化，记录两端的漂移和螺丝张力。默认 60 ms 仅用于观察短时响应。初始张力、合缝方向、切分面、压力分布与摩擦均需实物校准。没有模拟手拧过程、长期维持或振动。标准与加密数值差异大时尤其要保留未知。

[荷载](physics/gravity_load.py) 由下游实体质量、重心和名义姿态计算。角度保持任务将绝对重力矩采样峰值与冻结的附加抵抗力矩 `external_torque_nm` 相加。[夹持检查](physics/clamp_geometry.py) 分别检查承压面、闭合路径与螺纹侧隙。轴肩提前顶住、缺少压紧面和未知的预紧力需要不同的处理。局部就位探针未验证多个关节同时锁紧。

[预紧筛查](physics/operation.py) 在夹持面贴合且螺纹具备反力后，将轴向压缩与卸载换算为剩余夹紧力。只计一个承压面的摩擦力矩，用最靠近轴心的承压力臂给出条件估算。主机可选的 `preload_screen` 只设置 `friction`、`stiffness_n_mm`、`compression_mm` 和 `loss_mm` 探针数组。这些探针不代表实物标定或拧紧建议。无预紧的 MuJoCo 驱动、倒置和被动漂移仍是独立对照，不可当作锁紧后的行为预测。机械定位需另测啮合范围与强度，自由运动不要求保角。

在 `report.json` 的 `categories` 中查看以下五类证据。复测旧构建时要区分来自旧报告的检查和本次实际执行的测量，未执行项保留未知。

| 分类 | 主要问题 |
| --- | --- |
| `geometry_validity` | 零件是否完整，有无断裂或穿模 |
| `motion_range_fidelity` | 能否走完指定行程，两端是否按要求限位 |
| `constraint_integrity` | 非目标位移、跨关节耦合、重力改变时的防脱，以及松手后的姿态变化 |
| `assemblability` | 分件装配或一体打印有无可行路线和对应证据 |
| `manufacturability` | 切片走线保真度、支撑、成形误差引起的间隙变化 |

从仓库根目录运行，`B` 指向同时含有各件 STL、plan.json、source.json 和原始 report.json 的构建目录。

### 复查局部切削与切片走线

新的 `compile` 和 `verify` 会生成 `local_cut_quality` 和 `slicing_fidelity`。在完整构建目录中保留 `report.json`、`source.json`、各零件 STL、布尔记录、`plan.json`、`print/layout.json` 和切片后的 3MF。已有存档可以离线复测，无需调用模型或重新切片。

```sh
python main.py slice-fidelity "$B" > local-audit.json
```

若构建已移动，可加 `--inputs` 指向冻结的原始 STL 文件夹。输出到构建目录之外，以免改变会话审计摘要。退出码 0 代表本次有足够数据且未检出持续差异，1 代表检出局部切削残片与走线不符，2 代表需复核或证据不全。实际判断须区分 C1 的建议和 C2 的走线证据。

- [注册](manufacturing/registration.py) 统一处理共印件、打印旋转与排板旋转。用嵌入 3MF 的模型顶点进行双向比对。若模型、摆放、切片设置或 G-code 摘要不符，将结果留为未知。
- [走线](manufacturing/toolpaths.py) 解析正向挤出的直线、圆弧和标注线宽，排除移动、擦拭、冲刷和支撑。逐层把线段视作带圆端的挤出轨迹。它不预测材料实际扩散。
- [切片比对](manufacturing/fidelity.py) 逐层采样 CAD 中截面的外轮廓、孔边和共印件间的相向间隙。仅比较模型轮廓，稀疏填充区不会被当作实心区域。以外墙线宽 w 为尺度，在轮廓上至多每 0.5w 采样一次，对保守筛选出的候选点复查到线段的距离。记录距轨迹覆盖区超过 0.4w 且相邻采样累计弧长至少 1.5w 的区域。在同层相向的共印面间，对长度不超过 3w 的局部线段取五点筛查走线填隙。层间桥接、其他方向的接触和真实粘连另需验证。
- `single_layer` 保留孤立层观测。`review` 表示相邻层持续出现的轮廓或间隙差异，需要结合功能判断。`missing_cut_stock` 要求轮廓缺失与 C1 的片状残边内部探针在至少两层相互印证。这里的 `fail` 只表示建模与走线不一致。未发现持续偏差也不能证明可打印、强度足够、间隙已标定或首次能活动。

### 其他独立复测

```sh
R=$(mktemp -d "$PWD/outputs/recheck-XXXXXXXX")
python main.py c2-evaluate "$B" --robustness --fine --output "$R/check"
```

可单独选择 `--inversion`、`--holding`、`--tolerance`。在生成阶段设置 `ARTIAGENT_ROBUSTNESS=1` 会在完整验证时追加三项测量。单独运行上面的命令不重新切片，不包含主动驱动的多周期实验。测量完成只表示得到了读数。遇到穿透保护等数值问题要查看逐条 outcome，不能把截断轨迹当作完整证据。

* [重力方向与防脱](physics/environment_trial.py) 固定根件，从相同装配位置分别沿六个方向静置释放 0.24 秒。取消虚拟关节约束。连接件初始未越界而在完整轨迹末端沿重力方向完全越过所有主体，记录为脱落反例。主件还需越过其他零件。first_clear_s 是首次完全越过的采样时间。局部脱座可能更早，未见完全分离不能排除脱座。这里没有模拟手动翻转的惯性。
* [带载保角](physics/holding.py) 从目标区间中点或连续转动的零位释放 0.30 秒。对照组仅受重力，另两组分别施加正负 0.001 N·m 或 0.10 N。比较末端漂移、峰值和相对重力对照的变化。每次仅加载一个关节，其余零件可自由响应。自由转轮和定位支架需要不同的功能解释。摩擦、预紧、承载能力和磨损需要实物标定。
* [制造公差](tolerance.py) 在装配完成、规定运动、安装路径采样中找最近表面对。默认每个配合面分别假设增加或减少 0.05、0.10、0.15 mm 的材料，可用 `--offsets-mm` 指定正的幅值。两面均增厚时，用最小间隙减去两倍单面偏差。负值提示潜在干涉，正值只覆盖采样位置。减薄仅估算间隙增大，不模拟松脱。这里的偏差是假设工况，与真实打印机的误差分布及关节行程容差分开。

当 STL 无法作为实体载入时，[主体诊断](stock_loss.py) 从原始网格中区分封闭实体与破损表面。检查 `render/<part>` 的 `stock_diagnosis`，对照原件最大跨度、最大残余实体跨度、重复三角面和原始材料保留率。保留率取全部有效残余实体与原件的相交体积除以原件体积。开放残片、来源不明确或旧构建对应的输入版本不一致时，保留率返回空值。诊断结果不参与切片或动力学仿真，也不会修补模型。

完整构建从 [validation.py](validation.py) 的 `evaluate` 进入 [compiler.py](compiler.py) 的 `compile_design`。先看 [motion_range.py](motion_range.py) 判断行程，再看 [finite_motion](finite_motion/README.md) 查偏移和防脱。实际运行哪些检查取决于冻结的实验合同。

| 论文问题 | 先读哪些实现 | 结果怎么理解 |
|---|---|---|
| Motion Range Fidelity | [motion_range.py](motion_range.py)、[range_axis.py](range_axis.py)、[range_escape.py](range_escape.py) | 检查规定行程和两端越界，区分沿轴限位与耦合绕行 |
| Motion Coverage | [coverage.py](finite_motion/coverage.py)、[motion_coverage.py](motion_coverage.py) | 检查规定运动能否走通。通过后仍可能侧倾或脱落 |
| Bounded Unintended Motion | [unintended_motion.py](unintended_motion.py)、[pose_error.py](finite_motion/pose_error.py)、[search.py](finite_motion/search.py)、[paths.py](finite_motion/paths.py) | 固定测量点，对同一个理想角计算最大点误差。已回放的可达反例提供下界 |
| 额外运动上界 | [bounds.py](finite_motion/bounds.py)、[annular.py](finite_motion/annular.py)、[sleeve.py](finite_motion/sleeve.py) | 对支持的几何类型和指定刚体分组寻求数值上界。未得到上界时保留未知 |
| Connector Retention | [connector_retention.py](connector_retention.py)、[physical.py](finite_motion/physical.py)、[retention.py](finite_motion/retention.py)、[operation.py](finite_motion/operation.py) | 分开记录主动拆卸、使用过程中的意外脱离和人为预先松动后的敏感性 |
| 局部修复是否可能 | [locality.py](finite_motion/locality.py) | 在给定最小间隙和编辑盒等假设下，检查是否存在局部修改无法阻挡的反例。扩区方法见[修订工具](refinement/README.md) |
| 对阈值的敏感性 | [tolerance.py](finite_motion/tolerance.py) | 用同一组上下界比较指定的任务容差。默认只报告偏离量 |

[瞬时自由度](mobility.py)只看给定接触法向允许的瞬时运动。有限运动搜索还考虑有间隙时的连续路径。整圈参考角下的误差与硬限位误差应分别报告。任何数值上界都应同时注明几何假设、自由运动组和参考角范围。

## 先检查规定行程和两端限位

一个风扇要求从 −33° 转到 +46°。如果机头能转整圈，旧的 `motion` 检查仍会通过，因为这段行程确实能走通。现在还要读 `report.json` 中逐关节的 `motion_range`。先看行程，再看连接件防脱和偏轴误差。小幅晃动无法抵消越界。

| 先看哪项 | 要回答的问题 |
|---|---|
| `coverage` | Motion Coverage。运动件从给定位置出发，能否连续覆盖目标区间？连续转轴需走满一圈。 |
| `containment` | Motion Containment。沿规定轴，`bounded` 表示两端均有阻挡证据，`unrestricted` 表示存在无界方向或可反复转满整圈。连续转轴不评端点。 |
| `conditional_on_seating` | 为真时，存在零位几何问题。运动测量以模型中的位置为条件，不能当成装配证据。 |
| `axial_limit_status` | 根据冻结合同中的逐端公差给出的沿轴判断。两个止挡存在时仍可能离目标位置很远。 |
| `coupled_containment` | 原分组下 `witness` 表示已复现绕行越程，`unknown` 表示搜索未能决定，`not_run` 表示未进行搜索。 |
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

新合同将规则写入 `c2_contract.json` 的逐关节 `range`。更换要求后另建实验并重新冻结，保留旧证据。旧版 v1 合同没有独立的限位配置，复查时按关节类型使用上述默认规则。`--hard-stops` 控制计算测点偏移时是否把理想姿态限制在输入范围内。

默认只报告测点偏离量。回放得到的 `fixed_mm` 是已找到的可达偏离下界，允许连接件独立运动的结果另列。没有测量时留空。`measured` 只表示取得证据，不参与成败判定。搜索步长 `search_scale_mm` 仅用于采样。只有任务明确给出偏离限值时，才设置 `--tolerance-mm` 或逐关节的 `tolerance_mm`。两者均不设置行程公差。

### 只复查已有模型的行程

从仓库根目录在 `artiagent` 环境运行。单件复查把 `SEED` 设为原始输入目录，`BUILD` 设为含 `source.json`、`plan.json` 和装配姿态 STL 的构建目录。批量复查读取配对归档中各案例的 `evaluation.json`，采用每个方法的末次提交。

```sh
python -m verification.range_audit "$BUILD" --seed "$SEED" --output outputs/range-single
python -m verification.range_audit outputs/c1-rerun-ihFp3NaC --output outputs/range-study --workers 3
```

可在命令末尾加 `--rotation-deg 1 2 --slide-mm 0.2 0.4`，同时换一个输出目录。这会为本轮复查统一覆盖相应有限关节的端点公差。原合同和模型不变。此命令只检查静态几何、规定行程与限位绕行，不需要重新生成模型。完整独立验证仍用下文的 `c2-audit` 或 `c2-compare`。

打开输出目录的 `index.html` 查看各端点。页面调节公差只会重新解读已有证据。要按新公差重新搜索，须另跑一次。汇总见 `ranges.csv`、`ranges.json`，单件路径见各子目录的 `range.json`。完整三组对照把行程图放在 `ranges/index.html`。

### 接触与证据范围

零位布尔交集的体积残差需结合厚度判断。[solids.py](solids.py) 仅在交集退化为无厚度接触面时接受微小残差，不能确定的立体交集保留未决。同一运动组内的静态干涉单列在 `internal_rest_issues`。跨组穿透、损坏或缺失的必需零件仍会阻止确认可达性。几何和装配报告独立保留。

先对规定路径做自适应间隙检查。对未决的平移，[endpoint_contact.py](endpoint_contact.py) 用三角形分离轴计算相交时间窗，要求区间内部没有边界接触，且中间姿态不存在包含。旋转的孤立端点接触由 [rotation_contact.py](rotation_contact.py) 尝试用支持平面证明，剩余角度仍须通过连续扫掠。持续摩擦贴合、无法证明的内段、预算耗尽都可能未决。接触端点以外仍须另作越程检查。

### 复验已有模型

`python -m verification.replay_motion manifest.json reports --jobs 4` 读取冻结的装配坐标 STL，按同一输入合同复验几何、行程、两端限位、绕行和装配路径。可用 `--cases` 选择标签或单个 ID。清单字段见 [replay_motion.py](replay_motion.py)。输出保留文件指纹，拒绝覆盖旧报告，不执行建模源代码。共印无后装步骤不代表已验证首次活动。此入口不重跑切片或动力学。

### 如何读一个端点

- `clear_extra` 是连续可达的额外行程下界。沿 `replay` 中从零位开始的坐标即可重放。旋转角保留圈数。
- `blocked_extra` 是已发现碰撞的位置，给出沿轴首次受阻的上界。接触点可能更早。部分盒形滑块还可得到更紧的 `stop_extra`。数值空缺时不能自行补零。
- `unrestricted` 表示在当前分组下可沿该方向持续运动。例如，整圈无碰撞的旋转可重复。单个端点被挡住不能证明其他路径也过不去。

[range_axis.py](range_axis.py) 检查沿轴区间，[range_escape.py](range_escape.py) 搜索绕行，[motion_range.py](motion_range.py) 合并判定。检查假定零件已就位，其他关节静止，采用名义刚体几何。装配可行性、正常使用中的受力和打印误差仍需单独验证。

## 构建与制造检查

| 模块 | 已检查的内容 | 边界 |
|---|---|---|
| [geometry.py](geometry.py)、checks、solids | 实体有效性、连通性、零位相交、声明的间隙 | 局部表面间隙仍需单独检查 |
| [motion_coverage.py](motion_coverage.py) | 沿指定关节轴自适应检查运动路径 | 一次移动一个关节，其余保持零位 |
| [assemblability.py](assemblability.py)、thread_motion | 按给定顺序检查直线安装、螺旋旋入、退出和轴向防脱 | 不自动搜索全部装配顺序，未模拟弹性卡扣 |
| preservation | 比较指定编辑区域外的体积差 | 未提供 edit_region.json 时标记未知 |
| [manufacturability.py](manufacturability.py)、manufacturing | 朝向、悬垂面积、接触面、排板、分件 STL、3MF、可选切片 | 平面接触不等于真实首层附着 |
| [physics](physics/) | 完整 verify 对装配 STL 做自由刚体接触试验。独立 simulate 仍支持手工基本体 | 逐关节施载，记录投影行程、偏移和穿入。无动力学认证或自动打印放行 |

## 扩展检查

见 [实验指南](../generation/README.md)。原表描述默认编译范围。冻结的 constraints.json 可增加必须执行的 coupled 和 play 检查。独立的 order、contacts、gravity、simulate、preview 仅产生诊断，不能替代 verify。单独运行 play 输出有限路径反例下界，未越界仍为 unknown。旧工作区在新增指纹字段后需重新编译才能使用依赖当前构建的工具。

## 读取证据

每轮创建 `runs/build-*/`。根目录 STL 是装配零位，print/ 中的 STL 是摆放后的打印姿态。失败网格隔离在 rejected/。缺件时继续执行独立检查。通过 query 请求局部剖面、相交体积或异常边，并查看返回的 PNG。装配运动使用装配坐标，排板使用打印坐标。

compile 按完整 design.py、源网格和 Blender 渲染环境识别可复用的零件。只改计划时可以复用未变的零件。修改任意建模代码或源网格后会重新渲染全部零件，避免遗漏 Python 中的动态依赖。网格及检查条件不变时仍可复用成对查询。验收使用 verify 重新渲染并计算全部检查。两者都输出摘要及完整报告路径。status 只读历史记录，无法证明当前编辑后的结果。

退出码 1 表示执行失败或有阻碍，2 表示还有未知项，0 表示报告中没有失败或未知。只有当前版本的 verify 返回 automatic_checks=validated，才可声明规定范围内的自动检查通过。print_ready 仍为 false。任何实物结论需独立证据。

内置 A1 预设或显式机型、工艺、耗材三份 JSON 均可切片。只重新排板可执行 `python -m verification.repack "$BUILD" --bed 256 256 256 --auto --provisional`。请按真实设备修改尺寸，确认尺寸后去掉 --provisional。重新排板保留原验证结论。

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

固定连接支持将固定子链接并入父链接对应的同一个打印件。预处理按近邻表面尝试生成桥接实体，默认 bridge_mm 为 5。生成器可以读取 region_policy.json 的 fixed 条目，通过 asset(bridge_asset) 导入桥接网格并与两侧材料求并，并在 plan.fused 中声明子链接到输出件的映射。保持检查对合并后的原材料并集和该组授权区域计算，原窗口下也单独计算。验证要求成品材料连通并与两侧源材料均有正体积交集。局部保真和载荷另计。独立零件的固定连接缺少证明时为未决。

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

## 原位打印与混合路线

`plan.assembly` 的每一步对应一个打印单元。普通步骤仍表示分件打印、依次装入。
例如下面的路线先放下支架，再将同盘同姿态打印的壳体和转子作为一个整体装入。

```json
{"assembly":[{"part":"bracket"},{"part":"housing","print_with":["rotor"],"insert":[0,0,-1]}]}
```

若整机原位打印，只保留包含全部构件的一步。各件仍须分别建模并覆盖源关节；
排板将同一单元的壳体放入一个多壳网格，共享刚体变换。组内不能指定互相矛盾的打印方向。
在宿主的 `fixed_plan.print_in_place_gap_mm` 里填入与实际工艺相符的最小净空；
缺少值时，间隙检查返回未知。宿主可用 `fixed_plan.separate_installation_required: true`
禁止原位打印。混合路线支持刚性子组件分段装入，整组旋拧目前返回未知。

自定义切片使用 `BAMBU_MACHINE_JSON`、`BAMBU_PROCESS_JSON`、`BAMBU_FILAMENT_JSON`
指定的匹配预设。建议使用已核对的完整预设。macOS 默认发现标准安装路径，也可设置
`BAMBU_STUDIO_BIN`。只生成本地切片，不向打印机提交任务。未配置时仍可生成预览。设置 `ARTIAGENT_SKIP_SLICING=1` 可明确禁止启动切片器，切片项记为未知。
每次完整构建的 `report.json → fabrication_route` 汇总装配、几何、排板及切片证据。
原位打印还检查组内各实体的最近净空和规定行程。切片成功不能预测材料粘连、桥接下垂或首次释放。

实测原位件后，宿主可用 `ARTIAGENT_PRINT_TRIALS_JSON` 指定独立的试件记录文件。
以报告给出的 `trial_key` 为键，例如：
```json
{"<trial_key>":{"specimen_id":"<实际试件编号>","support_removed":true,"first_release":true,"full_travel":true}}
```
使用实际打印该切片的试件，检查同一整机的所有共印单元、可清理支撑（或无支撑）、
首次活动与规定行程。在同一工艺与安装条件下记录实际结果，失败填 false，未测字段留空。
键绑定源关节、所有输出网格、组装步骤、工艺、切片配置与每块板的 G-code。
检查器在复验中读取宿主的试件观察；Agent 在计划里的自述不作为实测证据。
该记录不证明承载、疲劳、寿命或批次良率。功能判断与路线判断分别记录；
严格制造模式要求完整路线证据。默认 joint-function 模式单列数字门槛与实物证据，最后还需客户端评定。只复算数字门槛时不能代替该评定。

### A1 共印校准

```sh
python main.py clearance-coupons --output outputs/a1-trial --slice-a1
```

检查 `print/plate-01.3mf` 以及本地切片预览。两排分别检查竖轴转动间隙和桥下滑块释放，单侧名义间隙 0.15 至 0.50 mm。观察表与实际切片配置绑定。按输出目录里的 README 记录首次活动与全程，把 observations.json 的内容交给宿主写入下一次冻结合同的 `fixed_plan.co_print_calibration`。每排从最大间隙向下统计连续实测成功的档位，以两排较大的最低档作筛查。任一档缺测或有一件不通过便停止向下推断。整件的首次活动依然独立核查。

`fabrication_route.gates` 保留严格状态。只有组内所有配对都已测量、无重叠、净空为正、实际切片及工艺配置齐全、仅缺实测校准时，才将共印工艺间隙留在 `specimen_pending`。原合同规定的接口间隙、装配、排板、目标行程和接触驱动仍逐项检查。工艺不匹配应先核对配置，反例应回到对应的几何或操作步骤。任何真实试件的相反证据都需单独处理。

[机构专项检查与实物记录](joint_protocols/README.md) 使用完整网格摘要绑定试件。用 `python main.py c2-evaluate "$BUILD" --joint-protocols --output "$R/roles"` 对已有声明重测。多自由度输入和分级运动参见[多坐标运动](../synthesis/multi_dof.md)。

## C2 复测既有终稿

在项目根目录激活 artiagent 环境。`BUILD` 指向带有 `source.json`、`plan.json`、`report.json`、装配坐标 STL 的单次构建目录。每次使用新的输出目录，不修改设计、原报告或冻结实验。

```sh
OUT=$(mktemp -d "$PWD/outputs/c2-XXXXXXXX")
python main.py c2-evaluate "$BUILD" --slice-a1 --dynamics --fine --output "$OUT/nominal"
python main.py c2-evaluate "$BUILD" --dynamics --fine --drive-past-s 0.2 --output "$OUT/continued"
python main.py c2-evaluate "$BUILD" --dynamics --bidirectional --cycles 3 --fine --slice-a1 --output "$OUT/cycles"
```

仅需切片或仿真时可分别选用。新报告保存输入 SHA-256、单盘刀路位置、有效配置和逐关节读数。退出码 0 表示本次所请求的刀路已核对、投影行程已观测，1 表示切片错误，2 表示未决、缺件或未走完全程。该入口不替代原有的几何、限位、装配、防脱和实物检查。

### A1 切片

`--slice-a1` 从本机 Bambu Studio 的 BBL 配置库解析 A1 0.4 mm、Bambu PLA Basic @BBL A1、0.20mm Standard @BBL A1 和 Textured PEI Plate。保留指定打印姿态和共印单元，按 256 × 256 × 256 mm 重新排板，禁用切片器的自动旋转和重新排板。不自动添加支撑。检查每盘 G-code 挤出、模型墙、首层打印单元清单、边界、重量和实际生效的参数。共印单元可能含多个壳体，首层清单无法证明每个内部细节都被切出。

设 `ARTIAGENT_BAMBU_PRESET=a1-pla` 可在常规编译中选择同一预设。macOS 默认读取标准应用路径，其他路径可用 `BAMBU_STUDIO_BIN`。使用自定义三份 JSON 时先取消内置预设。缺件不启动切片。单独复测和启用内置预设后的诊断切片可与支撑等检查并行给出证据，保留全部原始问题。原位件仍需实物验证首次释放。不会连接打印机。

### 自由刚体动力学

完整 `verify` 默认请求双向、每个起始方向连续三个周期的自由刚体试验。宿主可以在启动受限会话前设置正整数 `ARTIAGENT_DYNAMICS_CYCLES`，例如 10。自由体仿真进程默认最多等待 900 秒。耗时较长的模型可在运行前设置 `ARTIAGENT_DRIVE_TIMEOUT_S=3600`。该值只控制宿主等待时间，不改变物理步长、周期、行程或判定条件。草稿编译保持轻量。独立复测 `c2-evaluate --dynamics` 由命令参数控制，默认保留旧的单次行程协议，追加 `--bidirectional --cycles 10` 可执行十周期复测。

多关节试验在 `physical_simulation.cross_joint` 按驱动关节和起始方向汇总。每次只对一个关节施力，所有连接件均按各自参考件测量，`remote` 表示该件不在受驱关节两侧。未声明销轴或螺纹的共用附属件采用相邻受驱关节的投影轴，否则按源顺序选择首个关联轴。查看 `frame_joint`、`incident_joints` 和 `basis`，不要把投影直接当成退扣。

对直线装入的独立附件，C2 另外记录质心在所属件坐标系中沿反插入方向的投影。正值表示向外移动。`reverse_insert_range_mm` 和 `reverse_insert_peak` 包含两次回程之间的峰值，`cycle_reverse_insert_mm` 记录各次回程末读数。侧滑式挡盖可以沿槽退出而几乎没有关节轴向移动。这项测量不代表已经脱扣，仍应复核实际搭接和退出路线。


`trials[].passive_joints` 在各自的父件坐标系内给出非受驱关节的转角或位移、初始沉降、偏移、倾斜和极值帧号。角度为度，距离为毫米。有限关节另报两端越程，连续轴没有端点。完整周期末记录在 `cycle_ends`，中断时保留已观测帧并标明未决。被动观测基于保存帧的采样，峰值、松退和行程分别解释，不作统一偏差阈值判定。该汇总不改变求解器或 `traversed` 的含义。

- 连续轴分别从静止正转和反转，每圈为 360°。同方向各圈不复位，两个方向从同一原始姿态分别启动。反转按源轴记录负角度。
- 有限行程在两端之间往返。初始位姿位于区间内部时，双向协议分别先去下端或上端，再去另一端并回零。初始位姿就是端点时只存在一个可行起始方向，按去程和回程计一周期。持续加载只用于真实端点。
- `direction` 指第一次施力的方向。只有每个要求的行程段和回程都到达，才能报告对应的完整行程。覆盖行程和连接件保持分别解读。每圈末的 `frame` 索引指向同一试验的 `trace`。螺纹件按其接收件坐标系测量，轴向正值表示朝拆出方向移动。其余附属件优先使用声明的销轴，缺少声明时使用关联主件和源关节轴。详见 `connectors` 中的 `reference`、`basis` 与 `axis`。观察逐圈变化及相对扭转，不设统一的防脱阈值。

完整 `verify` 默认在实体齐全时执行。草稿 `compile` 不自动执行。宿主可设 `ARTIAGENT_FREE_DYNAMICS=fine` 加密，或用 `0` 关闭。需 C++17 编译器和含 MuJoCo、NumPy、SciPy 的 Python。先查 `ARTIAGENT_MUJOCO_PYTHON`，再查同级 mujoco 环境，最后使用当前解释器。缺少依赖或不能明确映射实体时返回 unknown。结果写入 `physical_simulation`，不更改原有静态验收。

- 只固定根部实体。每个其余分件含螺纹紧固件都保留 6 个自由度。无虚拟铰链、滑轨、焊接、横向纠偏或强制位姿。源轴给出施力和读数方向，端点仅用于切换方向或结束。多关节模型从同一装配位姿分别施载，其余关节随动。
- 用 STL 体积、质心和惯量，按均匀实心 PLA 1260 kg/m³ 估计。重力沿负 Z，摩擦系数取 0.25。该估计没有重建实际刀路的空腔、填充、螺纹预紧和材料变形。指定驱动件的机构和局部试验先用 120 ms 渐增重力，再以全重力沉降 120 ms。普通单轴试验自由沉降约 45 ms。随后沿父体当前轴向施加有界的速度反馈力或力矩。默认旋转请求 4 rad/s，平移请求 110 mm/s。加载能力参考惯量和下游重力臂。
- 每步用双向网格采样与三角形 BVH 构造接触，交给 MuJoCo 求解。模型文件 `bodies.xml` 仅含惯量、自由体和禁用碰撞的几何标识。须结合 `mesh_samples.npz`、`inputs.json` 和 `physics/free_trial.py` 才能重现接触，单独加载 XML 不会产生网格接触。
- 标准步长 0.4 ms，加密步长 0.2 ms，最小初始间隙低于 0.05 mm 时再减半。接触时间常数始终取 2.5 个时间步。单轴试验通常取全装配最小初始间隙的一半与 0.2 mm 中的较小值作为穿透保护线。间隙不超过 0.00001 mm 时沿用 0.10 mm 保护线，局部试验还受局部初始间隙的一半限制。实际触发保护的接触对可能与最小间隙所在的零件对不同。
- 每件保留全部顶点，另采 2500 或 6500 个表面点。为捕捉槽口与轴面等狭窄接触，在相邻面法线夹角至少 30° 的凸边上等距补点，标准间距至多 0.2 mm，加密间距至多 0.1 mm。`inputs.json` 中的 `edge_pitch_mm` 和各实体的 `edge_samples` 记录间距和新增点数。峰值穿透是有限采样观测，仍可能漏掉探针之间的接触。
- 单轴驱动试验仅在施力前触发穿透或单步位移保护时，才会从原姿态将步长逐次减半重试，最小至 0.025 ms。所有尝试共享原有时间预算和保护阈值。进入驱动后保持该步长，已施力的试验和匹配重力对照均不重试。保护仍触发、缺少接触链、求解器异常或超时均保留为未决。横向偏移和倾角不设统一的功能偏差门槛。
- `dynamics/trials.json` 中顶层 `dt_s` 是起始步长，各方向的 `integration.dt_s` 是实际使用的末次步长，`integration.attempts` 记录每次尝试的阶段、步长、峰值、保护线及终止原因。用 `settling_peak_penetration_mm` 单独查看施力前的峰值，避免把沉降变化计入驱动行程。
- `traversed` 仅表示受力运动的相对转角或平移覆盖了请求区间。接触链按整段试验累计，不能证明时刻保持连接。运动唯一性、硬限位、长期防脱和承载需另证。`--drive-past-s` 允许在有限端点继续同方向驱动 0 到 1 秒，观测值不是物理上界。每步统计极值，回放约每 8 ms 一帧。

### Replaying fixed geometry with C2

Use `verification.revalidate.replay(seed, verify_result, destination)` for an
archived full build. It checks the old build tree and frozen revision and compares
each STL digest after replay. Use a fresh destination. A replay measures digital
eligibility via `generation.assessment.function_targets`. The previous client's
signed functional decision cannot be reassigned to a new report.

* Multi-axis geometry uses conservative interval bounds on moving triangle
  pairs and adaptively subdivides unresolved regions. A positive certified gap
  is a lower bound over the tested coordinate box. A sampled minimum alone
  cannot certify that box. Budget exhaustion stays unknown.
* The free-body MuJoCo worker applies bounded forces or torques on the active
  input coordinates. It probes each axis and coupled corners with opposite
  schedules. Only the root is fixed. Saved poses are decoded independently by
  `physics.multi_trace`. Successful waypoint crossings do not bound all unintended
  motion. No common millimetre cutoff is applied.
* For `positive_lock`, use a full dynamics run to test discrete engagement.
  The face-tooth probe measures approach, release, indexing and re-seating under
  hand load, then applies both torque signs. The unstaged trial remains a
  separate control. Released pawls give no proof of elastic engagement.
* Fixed-only inputs have no prescribed travel. For unfused keyed carriers,
  the verifier checks attachment paths, fastening, extraction with and without
  the retainer, signed pure rotations and passive releases in six gravity
  directions. This is finite evidence under self-weight. Play, loaded stiffness,
  long-term loosening, magnetic force and snap recovery require separate evidence.
* Plate-local Bambu sidecars retain error codes, warning messages, named print
  units and build-height intervals. A successful slice and deposition fidelity
  are separate gates. `function_targets.diagnostics` distinguishes conflicts in
  the tested model, unsupported behavior, numerical limits, exhausted budgets
  and missing observations. No evidence category automatically grants a pass.

### 弹性卡合验证
冻结合同中 `snap_task` 为 ball、pull 或 squeeze，`snap_profile` 为宿主给定的工艺及材料记录。结构如 [示例](../synthesis/snap_profile.example.json)。旧任务保持原流程。分件打印，两件保持局部 +Z 朝上，使用 A1 的 PLA Basic 派生预设。CLI 将关节填充扩大到整件，核对切片文件和温度指令，不改 Bambu Studio 的全局配置。

- [snap_contact.py](physics/snap_contact.py) 保留刚体装配作为对照。对分离出的柔性臂以外的实体检查整个直线扫掠路径。独立提取每瓣的实际径向干涉和剩余让位空间。对两臂释放机构额外检查左右边缘的平行切面。记录压入、就位、释放和退出序列。按压模式先从两侧内压，锁肩越过后由喉口引导滑动。冻结约束由主机提供，未声明的自由形状、斜轴和未识别臂保持未决。
- [snap_beam.py](physics/snap_beam.py) 在各准静态位置最小化平面弯曲能，以单边位移约束近似接触，保留大转角运动学。等效臂宽取中面面积除以代表厚度，刚度取 EI。轴向力由离散能量梯度和一阶摩擦功估计，按压力为各臂合计。陡肩力峰与采样间隔有关，查看 force_sensitivity。摩擦区间的读数只反映参数敏感性。模型使用单一弹性模量，不求解泊松收缩、层间剥离、完整三维壳体、永久变形、磨损或疲劳。
- report.json 的 snap_contact 对应每次构建绑定的网格和轨迹摘要。snap-trace.json 含逐帧梁节点、力和应变。遇到未开槽底环阻塞时，后续压入数据仅表示假设越过该处后的局部响应。不得把可逆卸载解释为测得的回弹率。初次接触区间是沿指定路径的采样结果。没有标定或指定使用载荷时，实物承载和防脱能力仍未知。
- 已有完整构建可以用 `python main.py c2-evaluate BUILD --output OUTPUT --joint-protocols` 重算。形状复查、固定件保持、运动、制造路线和实物标定分别记录。

## Elastic joint trials

- For the two-arm axial release coupon, use `python -m verification.manufacturing.snap_calibration template reference.json new-lot` and then `python -m verification.manufacturing.snap_calibration analyze new-lot`. Match coupon geometry, print direction and process to the reference. Use the total change in jaw spacing and one inline force reading. Fit the first three loading points, hold out the maximum and record the unloading branch. Only the tested arm pair is covered.
- For a single `positive_lock` joint of type `indexing_gear` or `ratchet`, the optional host constraint `pawl_probe` binds `joint`, `profile` (same structure as `synthesis/snap_profile.example.json`) and `spec`. Supply `outward` and `toward_root` as unit vectors orthogonal to each other and the axis. Specify `section_z_mm` along the axis, `root_mm` along the arm from the contact station, and `nose_half_mm` for the section search, relative to the joint origin. Use `mode=keeper` for a prescribed deflection, `finger` for its free-stroke equivalent force or `preloaded` for geometric engagement without external pressure. The first two take `press_at_mm` and `stroke_mm`. The optional `steps` selects 32 to 512 intervals per pitch.
- Read `operation.joints[].elastic_pawl` on compile, verify or offline operation analysis. The trace records the sampled reversible elastic response. Treat abrupt reverse slopes as unresolved. This calculation cannot certify holding torque, fatigue, printed fit or first release. Existing independent holding checks remain in force.
- `verification.manufacturing.pawl_coupons.build` takes an unused output path, a list of `(family, rotor_stl_path, section_z_mm, valley_angle_deg)` and the host material profile. It transfers a single measured tooth pitch to a flat open-axle test fixture for the two 16-tooth studies. Its longer leaf and near-vertical tooth contact have different boundary conditions from the archived assemblies. Measure lock and release independently.
