# 从虚拟关节到实体机构

在 Mac 的终端中运行，无需打开聊天窗口。先进入项目并激活环境。

```sh
cd ~/Desktop/ArtiAgent
conda activate artiagent
bash generation/run_urdf.sh
```

无参数时读取本机已有的 `outputs/ten-native-Dq74oGD0/07/virtual/model.urdf` 和 [07 阅读灯合同](lamp07.contract.json)。如果这份实验数据不在本机，按下一节传自己的两个文件。每次都会新建目录，终端第一行显示位置。默认只执行本地准备、冻结和 C1 分析，核对 shoulder、tilt 的位置和行程，不调用模型也不产出新机构。

确认输入后再单独执行以下命令。它会从同一原始输入新开一个完整实验，要求已有可用的 Codex CLI 登录、Blender、Bambu Studio 和 MuJoCo 环境。相关输入、提示及工具反馈会发送到 OpenAI，使用你的 Codex 额度。

```sh
bash generation/run_urdf.sh --run
```

## 换成自己的物体

1. 准备单根树 URDF，每个 link 有 visual。mesh 用可访问的本地路径，保留相对目录，提前处理 package://。支持 fixed、revolute、continuous 和 prismatic。有限转动和直线关节都要写 lower 与 upper。位置用米，角度用弧度。
2. 先执行下面几行，检查 source.json 中的 joints、origin_mm、axis 和 limits。导入器按 Y 向上处理，转换为 Z 向上的毫米坐标，三个坐标依次为 x、负 z、y，再乘以 1000。Z 向上的源文件需先核对姿态，否则重力方向可能不对。转动行程仍为弧度。

```sh
U="/绝对路径/物体/model.urdf"
mkdir -p outputs
R=$(mktemp -d "$PWD/outputs/prepare-XXXXXXXX")
python main.py prepare "$U" --work "$R/source"
cat "$R/source/source.json"
cp generation/lamp07.contract.json "$R/contract.json"
echo "$R/contract.json"
```

3. 编辑复制出的合同。用自己关节附近的最小和最大坐标替换 `edit_region.boxes_mm`，按实际打印设置填写 `fixed_plan` 和 `gap_mm`。删除不适用的 `independent_c2.overrides` 项，或按模型的实际关节名和用途逐一指定。有限转动可用 `range.tolerance_deg` 指定两端容差，直线关节用 `tolerance_mm`，连续转动不应套用这两个限位。阅读灯的数值只适合该示例。
4. 同步更新顶层 `joint_use` 的关节名及用途。需要调好后保角的转轴设 `{"intent":"hold_angle"}`，自由运动设 `{"intent":"free_motion"}`。无需状态检查的旧任务可省去该字段。操作方式由生成模型填写，主机固定用途和附加力矩。
5. 先执行第一行，留意 Independent verification unavailable 等提示。有提示时先检查合同，避免在缺少独立验收依据时消耗额度。确认后执行第二行。

```sh
bash generation/run_urdf.sh "$U" "$R/contract.json"
bash generation/run_urdf.sh --run "$U" "$R/contract.json"
```

## 实验怎么进行

* `prepare` 转换模型，`freeze` 固定原件、任务要求、代码和项目指南的指纹。C1 分析见本次实验的 `session/seed/synthesis.json`。运行期间修改参与指纹计算的文件会让旧会话失效。
* `generate` 在临时目录启动受限的 Codex CLI。模型用项目的 manual 和 MCP 接口查证据、提交 design.py 和 plan.json，调用编译和 C2，按需修改并请求 verify。默认请求 A1、PLA Basic、0.20 mm Standard、十周期运动和环境复测。配置了检查也要确认它实际完成。
* 限制针对生成子会话。启动器关闭命令行执行、网页搜索和子代理，要求只用项目接口。Blender 原生建模代码另在 macOS 沙箱内执行。模型仍使用远程推理。可用 `python -m generation.inspect_client` 对临时 HOME 下的首轮工具清单做本机回环测试，不能由此推出真实会话全程已隔绝用户侧 skill 信息。
* `review` 校验审计记录。复制本次完整实验打印的路径到变量 RUN。在另一个终端用 `tail -f "$RUN/session/audit.jsonl"` 观察已完成的调用，按 Ctrl+C 只结束查看。运行结束后看 `review.json` 的当前版本、完整报告路径、功能判断和自动检查。查 `result.json` 的 `evidence.independent_c2` 看生成结束后的独立复核。只有客户端日志时检查 `client.log` 和 `session/codex-*.jsonl`。
* 本入口用 `--acceptance joint-function`。本轮 Agent 确认几何有效、仿真支持预期用途且 `function_targets.eligible_for_pass` 为真，即可正常结束。实物验证缺失单独记录。仍需查看严格制造报告，包括局部壁厚风险。详情见[功能验收](README.md#按关节功能验收)。

已有构建只想测倒置、带载和公差，按 [C2 复测说明](../verification/README.md) 运行，无需重新启动 Codex。
