# 从 URDF 开始的有限运动验证

从项目根目录进入 artiagent 环境。以下是离线开发实验，不调用生成模型。保留每次结果时使用新的输出目录。

```sh
conda activate artiagent
python main.py benchmark assets/Articraft-10K --work outputs/my-motion-run --budget 16000 --seed 0
```

同一目录重跑会校验原压缩包和已导入的几何指纹，复用几何并更新报告。每个样本的 prepared 目录可以直接交给后续 fabrication 的 freeze --source。先处理初始穿模和无效实体，再进行正式比较。原压缩包保持不变。

- summary.json 汇总整机，joints.csv 按关节列出。pair_only 只看父子件，不能并入整机统计。
- 每个样本有 preflight.json 和各转轴的 joint-NN.json。后者包含材料点、合成姿态单元检查、实际搜索证据和回放。合成检查通过只说明误差计算符合预期。
- 使用 URDF visual，米转毫米，统一旋转到项目 Z 朝上的坐标系。保留原尺寸。圆柱离散为 128 边，球体使用三级细分。小体积交叠也会记录，分析时应复查离散误差。不会自动补洞、缩小零件或删除发生碰撞的组件。
- 当前只评价 revolute 和 continuous。测一根轴时，子树整体运动，其余零件固定。忽略载荷、材料变形和摩擦。虚拟轴只定义目标，不强制施加到实际运动上。

## Phase 1 的误差

给定同一组静止材料点 P，求一个共同理想角，使最差点的位移最小。每个点在给定误差下对应圆周上的允许角区间。将它们与允许范围 J 求交，再二分误差。返回数值上下端、共同角度和最差点。区间没有采用向外舍入。单姿态上端不能当作整个可达集的上界。

I 为必须覆盖的角度，默认读 URDF。J 默认为整圈，只有明确要求硬限位才收窄。角度用弧度，跨周期用递增的展开区间。相差整圈的姿态等价。tracking_mm 保留给覆盖验证。benchmark 默认只记录可达偏离量。只有任务提供 tolerance_mm 才判断是否超出该值。nominal_samples 仅提供规定姿态的穿模证据，允许补偿位移时的覆盖仍未知。

```sh
python main.py pose-error '{"landmarks_mm":[[0,0,0],[1,0,0],[0,1,0]],"origin_mm":[0,0,0],"axis":[0,0,1],"pose":[[1,0,0,0],[0,1,0,0],[0,0,1,2],[0,0,0,1]]}'
```

正式实验在宿主合同 tests 中加入如下条目。未指定材料点时，freeze 从原始子件编辑区之外取最多 26 个方向的极值点并存入冻结合同。若候选之间零件名称稳定，显式指定 moving，尤其要说明螺丝是否跟随。自选材料点应随设计保持不变。当前不自动证明这些点仍有材料支撑，需配合局部保持检查。受限生成可用 history 和 select 回到旧候选，按预先声明的准则选择并独立 verify。原有冻结会话应使用其原版 SDK。

```json
{"op":"search","args":{"joint":"tilt","moving":["head"],"required_rad":[-0.45,0.45],"allowed_rad":[-0.45,0.45],"seed":0,"budget":16000}}
```

## Phase 2 的路径

从装配零位出发，尝试沿规定轴到达多个内部角度。每个成功起点保留完整前缀。搜索交替尝试平移、倾转、组合增量和多段延伸，利用最近表面对提出修正，也保留随机探索。guided=false 关闭法向修正。budget 限制 FCL 距离查询，attempts 限制扩展次数，盒对检查另计。预检和回放另计。比较不同方法时应统一指标、预算和随机种子。

每段用世界坐标旋转向量 rotvec_rad 绕当前枢轴转动，枢轴同步平移 shift_mm。一般网格先排除初始实体重叠，再用中点间隙和最大点速率递归覆盖整段。无法排除接触时放弃该段。对于纯平移，轴对齐盒并集或保守包围盒若能沿全程分离，允许贴面滑动。此分支用有理数比较输入浮点坐标，回放时独立求各坐标轴内部重叠的时间区间。其他段调用原有逐对路径检查器复核。此处只研究刚体几何。

- first_failure 是搜索最先发现的越界端点及其成本。witness 是已发现下界最大的端点，附带路径、分段证据、关键点及首次越界时间区间。时间单位是段序号加段内比例。两者可能不同。
- measured 表示记录了可达偏离量。只有任务明确指定 tolerance_mm 时，才报告是否存在超限路径。unknown 表示证据不足。单独的搜索不能给出全局上界。脱开后的大位移包括自由移动，不能解释为接合状态下的松旷量。
- 对刚编译的工作区使用 python main.py search WORK JSON 和 python main.py replay WORK JSON。回放需要 joint、moving、landmarks_mm、tolerance_mm、allowed_rad 和 path。独立诊断省略材料点时，search 从候选网格取点，只适合单次检查。
- 对历史构建使用 python main.py benchmark-build BUILD JSON --output FILE，可加 --baseline 跑旧 54 路探测。贴面起始时跳过耗时且依赖正间隙的旧基线。旧指标与共同角度指标不同，两者的下界差异不能单独归因于搜索策略。

复现论文台灯及两轮历史消融需要本机保存的构建文件。

```sh
python -m verification.finite_motion.regression \
  --figure-build outputs/pixar_fresh_1208/fab/runs/build-hlp9w8kx \
  --sessions outputs/{tool-ablation-fMQwIcVS,native-ablation-VXSEzhOO}/{A,B,C,D} \
  --work outputs/my-motion-run
```

## Connector retention under operating inputs

Run from the project root in the artiagent environment. W must contain a current complete build. The CLI returns 0 for pass, 1 for failure and 2 for unresolved checks. Read the JSON even for nonzero exits.

```sh
python main.py disassembly "$W" '{"part":"pivot"}'
python main.py retention_path "$W" '{"part":"pivot","operation_profile":{"hold_s":1,"gravity_m_s2":[[-9.81,0,0]]}}'
python main.py physical "$W" - < input.json
```

Use the existing physical request (joint, landmarks_mm, tolerance_mm, and optional search settings). Add the following fields. Freeze them in the host test contract for optimization. The 1 mm limit below illustrates an axial screen and needs a functional justification for a specific application.

```json
{
  "connectors": [{"part":"pivot","max_withdrawal_mm":1.0}],
  "operation_profile": {
    "gravity_m_s2":[[-9.81,0,0],[9.81,0,0],[0,9.81,0],[0,-9.81,0]],
    "hold_s":1,
    "cycle":{"period_s":3,"cycles":2,"dt_s":0.001,"grid_mm":0.15,
             "friction":0.30,"density_kg_m3":1240,"samples":600,"paired_control":true}
  }
}
```

- Disassembly commands the connector along an extraction axis or inverse helix followed by translation. A clear path establishes removability for that path alone. Tool access, strength and removal torque remain open. A blocked path leaves other service paths open. The older axial_escape and thread_pull checks remain separate geometric interface screens. Legacy complete_separation reports from commanded motion need reclassification.
- Retention starts at the declared seated pose. Insufficient initial engagement fails. For each acceleration vector in assembly coordinates, hold all other parts stationary and check contact-free fall from rest up to loss or complete separation. A strictly clear segment within hold_s is a conditional failure under uniform gravity, zero preload and no adhesion. First contact ends this argument. No profile or no witness leaves retention unknown. A capture bound can pass only its stated material-point criterion with obstacles fixed. An assumed external lock supplies no evidence.
- For pins supply outward and optionally origin_mm. For threads the outward direction opposes insertion. Optional criteria include max_withdrawal_mm, max_unwind_turns (threads), or bands_mm and min_overlap_mm. Bands give two increasing intervals along the outward axis at seating. Their translated overlap is an axial proxy under tilt. Define criteria before testing. Whole-body separation can occur later than functional loss. Deliberately loosening the screw via release_fractions is reported under imposed_release_sensitivity and cannot establish an operating failure.
- Cycles require physical with an exact checked stroke and a receiver on the stationary side. Each trial starts afresh at rest. One connector has six free rigid degrees of freedom. Other joints are held. The prescribed driver approaches the low limit from zero in half a period if necessary and then traverses the range sinusoidally. The optional stationary control has the same duration and acceleration. No connector torque or screw constraint is imposed. Loads required to drive the main part are unrestricted. Trials do not simulate simultaneous motion of several hinges.
- The optional worker uses MuJoCo, NumPy and SciPy in ARTIAGENT_MUJOCO_PYTHON or the sibling mujoco environment. The host uses VTK for voxelization. Fixed and driven surfaces are voxelized separately in the joint frame. Signed distances use a half-cell correction. At each time step vertices plus deterministic surface samples on the connector query the two fields. Up to 16 contacts per group use finite-difference normals and friction. Only the connector is free. Inertia assumes uniform density. Zero preload, finite sampling, contact compliance, penetration, missing wear and uncalibrated friction limit interpretation. Check grid, samples and step sensitivity. Inspect peak_penetration_mm and contact_steps (fixed, driven). Exiting the grid or solver trouble is inconclusive. The trace is subsampled, while peaks and first crossings are evaluated every step. Integrated axial spin approximates winding under small tilt.
- A sampled crossing is a candidate for refinement and physical replication. No sampled crossing cannot certify retention. Only a scoped enclosure can rule out untested paths. The trial log retains the operation, pose and first threshold crossing. The repair tool can propose a local stop on a confirmed gravity path, checking attachment, nominal travel and insertion. It reruns frozen inputs and rejects lost or regressed scenarios. Interrupting free fall leaves post-contact behavior open. Cycle crossings guide review or parameter trials. Preserve any required service path with a separate frozen disassembly test.

### First-exit bounds and local repair limits

Use `bound` through the CLI or MCP with the frozen joint, moving group,
landmarks_mm, tolerance_mm, allowed_rad and method "annular". Optional stations
defaults to 61. This mode needs no manual material probes. Physical evaluation
tries it when automatic independent guide cages do not pass. A host may also
require it explicitly in tests. Use the same landmarks and travel in comparisons.

The solver samples the shaft along the supplied axis and looks for two embedded
balls surrounded by fixed surface points. Repeated mesh radii suggest ring
centers. Winding, boundary distances and connected overlapping interiors
validate the material samples. Two opposing axial obstacles must prevent the
ring from crossing either axial limit for any twist. All three limits are tested
at a hypothetical first exit, allowing simultaneous tilt, translation and
twist. The returned local frame, selected obstacle points, margins, ring and
per-landmark bounds are numerical evidence. Only a single moving rigid group
is free. Results assume valid nominal solids, the stated rigid grouping and
floating-point geometry. A missing guide, open end, poor sampling or loose
bound leaves compliance unknown. A finite U above tolerance cannot prove failure.

Use `locality` with the same joint arguments plus box_mm, gap_mm and optionally
a replay path. The verifier tests continuous accessibility and a strict error
lower bound before reporting conditional infeasibility. On each interpolated
edge it bounds corner motion by the endpoint maximum plus a second derivative
remainder. The result excludes only edits confined to that box with the same
groups, fixed landmarks and minimum opposite-group clearance everywhere on new
material. Declared interface gaps alone do not imply this condition.

A host can add the following optional growth entry to the frozen contract.
The key is a joint with one matching search test. Box indexes start at zero.

```json
{"growth":{"hinge":{"box":0,"max_extra_mm":40,"max_steps":2}}}
```

After a complete compile request `region_probe` or `expand_region` with
`{"joint":"hinge","axes":"xz"}`. The latter grants a bounded expansion only
after reproducing a conditional obstruction. The host sets all thresholds.
The size proposal uses the lever radius and gap as a heuristic and enforces
the cap relative to the initial box. Permission is scoped to the two link
owners (including their fused material). Grants persist across history
selection and fresh verification. Inspect active_edit_region, audit events,
the original preservation score and all new checks. Recompile after any
grant. Granting space does not create a feasible mechanism.

### Hollow sleeve on a stationary shaft

The default method `auto` compares `annular` with `sleeve` and returns the
tightest finite upper bound. The latter needs no CAD labels. It clips mesh
triangles to axial slabs, removes every radial interval attained by a boundary
triangle, and checks the remaining connected bands for material. This verifies
a fixed solid core, moving circumferences at two stations, and overlapping
moving and stationary annular material near both ends. Its discovery currently
uses the axial extrema of the moving part. Shoulders inside a longer body can
escape detection. Unknown is the safe result.

At a first transverse exit, a point on the moving circumference projects
towards the shaft center. Its projected radius lies between the tilted and
untilted radii. The algorithm requires the point to lie strictly inside the
fixed core, including in height. At an axial exit the most advanced point of
an entire end circle enters a verified stationary band. The circle also
limits tilt combined with axial drift. The largest error uses one common
twist and includes a penalty if the allowed arc excludes some twists.
Inspect the recorded core interval, guide radii, axial slack, stops and
landmark bounds. This numerical result assumes closed valid solids and
a fixed shaft. Re-run for every changed design and report the allowed arc.

Growth-enabled compilations return fixed_group_bracket in each complete search
record. The raw search result stays intact. pre_growth_preservation scores the
starting edit domain separately. Test angular overtravel explicitly. A pair of
stops can block gross overshoot while leaving the endpoint error above tolerance.

When the general straight withdrawal sweep for a threaded fastener is unresolved,
the compiler checks positive solid overlap at a few translations within one
lead, starting from disjoint solids. A blocking sample includes its travel,
overlap volume and original unresolved result. The sample is not a first-contact
estimate. No overlap at those samples leaves withdrawal unresolved. This check
has no bearing on self-loosening or intentional helical disassembly.
