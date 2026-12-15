# 单输入闭链机构

[scissor.json](scissor.json) 是双级剪叉台的合同片段。将它和已有的宿主合同合并后，在新的工作目录冻结。原合同的 `tests[0]` 必须已经包含本例的 17 个联动姿态。保留原始网格、可编辑区域、制造设置和其他测试。

```sh
python -c 'import json,sys; base,patch=(json.load(open(p)) for p in sys.argv[1:]); assert "mechanisms" not in base; print(json.dumps(dict(base, **patch), indent=2))' "$ORIGINAL_CONTRACT" examples/closed_loop/scissor.json > "$RUN/closed-loop.json"
python main.py freeze "$RUN/physical" --source "$SOURCE" --contract "$RUN/closed-loop.json"
```

`$SOURCE` 指向含 `source.json` 与 `inputs/` 的已准备输入，`$RUN` 使用新的实验路径。完整流程见[受限实验指南](../../generation/README.md)。合同由宿主提供，生成端不能在 `plan.json` 中更改这些条件。

## 在已有 STL 上复验

将 `$BUILD` 指向含装配坐标 STL、`plan.json`、`source.json`、`constraints.json` 和 `report.json` 的原始构建目录。输出目录必须是原构建之外的新路径。

```sh
python main.py c2-evaluate "$BUILD" \
  --mechanisms examples/closed_loop/scissor.json \
  --dynamics --bidirectional --cycles 1 \
  --output "$RUN/scissor-check"
```

`--mechanisms` 文件只能包含 `mechanisms` 列表，不能替换存档中的测试路径或更改已有机构声明。若存档已包含声明，运行 `--dynamics` 时可以省略该文件。单用 `--mechanisms` 可以只复测规定路径，此时接触传动仍未验证。

- 查看 `report.json` 中的 `prescribed_motion` 和 `mechanism_checks`，核对重新计算的几何、路径、配合与装配。行程覆盖和两端限位分开记录。
- 查看 `dynamics/inputs.json` 中的 `drive_targets`。只驱动各组的输入和组外独立关节。各组从动件仍参与接触计算和轨迹测量。
- 仿真返回数据后，`dynamics/trials.json` 保存原始帧，`dynamics/tracking.json` 将实际驱动位置对应的理想姿态与测得姿态比较。用 `settling_change` 查看施力前的变化，用 `driven_range` 查看相对施力起点的活动范围。

联动检查的 `mechanism_status` 汇总规定运动与双向轨迹测量。仅有几何覆盖、单向测量、驱动中断或缺少从动件证据时，若无其他已证冲突，结果为 `unknown`，命令退出码为 2。退出码 0 只说明请求的测量完成。打印、持载和全局限位仍需分别核查。

## 设计意图

剪叉台的 `wheel` 是唯一输入。横梁位移 `feed`、台面高度变化 `elevation` 和八个剪叉转角都应随它运动。横梁上的螺纹需要与丝杠啮合。台面与底座之间的高度差只是观测量，实际连接由剪叉臂和导轨提供。单独固定横梁再拧丝杠会发生干涉，判定行程时应观察沿同一条联动路径的动作。

- 每组需要唯一的 `name`、`topology` 值 `closed_loop`、一个 `driver`、至少一个被测从动坐标 `outputs`，以及从零开始的 `coupled_test` 索引。各组的活动坐标不得重叠。
- 测试格式为 `{"op":"coupled","args":{"waypoints":[...]}}`。姿态应给出全部参与坐标的值。角度用弧度，位移用毫米，均相对于装配姿态。可用 `{}` 表示全零位。至少两个姿态，且必须包含共同零位。驱动坐标严格递增或递减，各参与坐标应覆盖原始完整行程。就同一分支进行回程时，由验证器反向读取路径。
- `followers` 可以省略，默认包括该路径中除驱动以外的所有变化坐标。显式列出时必须完整。其他独立关节使用原协议。当前支持有界的 `revolute` 和 `prismatic`。多圈传动需使用展开的有限角度范围。
- `virtual_outputs` 只能标注已列入 `outputs` 的远端测量坐标。源模型两个零件在装配位的包围盒距离须大于合同的最大配合间隙。这是保守筛选，无法证明永久分离或真实连接。所有声明的实体界面仍独立检查。
- 可选 `drive_limits` 只接受有限正数。例如 `{"max_effort":0.08,"speed":2.0}` 表示旋转驱动的最大力矩 0.08 N·m 和目标速度 2 rad/s。平移驱动对应 N 和 mm/s。可以只提供其中一项。示例数值不代表实测能力，也不作为默认任务限制。
- 可选 `tolerances` 以组内坐标为键。每项可提供 `position_mm` 或 `rotation_deg`，也可以同时提供。只有任务给出准许偏差时才设置。行程、装配、制造与意外脱落各自检查。

## 证据范围

C1 的 `mechanism_suggestions` 对原有联动测试也会给出建议。若存在唯一的单调坐标，或唯一的整圈旋转与共向或反向平移呈恒导程关系，可把该坐标列为候选。多个解释同时成立时保留候选列表。导程符号遵循源坐标方向。剪叉台数据对应 −4 mm/圈。相关性不能证明驱动方向、闭环约束或唯一运动。只有明确的机构声明才能切换验收方式。

C2 分开报告规定轨迹的几何检查、只驱动输入件的自由刚体接触试验，以及被测输出相对于理想运动的误差。需要分别核查数值收敛、实际施力、目标行程和返程。若驱动前就中止，应保留缺失的动力学证据，不可据此判定机构卡死。
