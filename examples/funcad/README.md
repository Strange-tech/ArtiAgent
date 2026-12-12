# STEP 工具箱的限位修复

这个本地开发实验直接读取 FunCADBench BM01 的原始 STEP 文件、scene.json 和 template_adjustment.json。输入场景需要以 mm 表示，具有一个沿世界 +X 打开的转轴，其余连接为固定连接。C2 根据源场景划分刚体，仅放开转动副的理想约束。修订工具按接触几何产生候选。默认用确定性规则选型，也可以将复验后的候选交给 Agent 看图选择。依赖见本机 artiagent 环境中的 CadQuery、OpenCascade、NumPy、SciPy。

在仓库根目录运行，令输出目录指向一个新位置。

```sh
conda activate artiagent
design=outputs/funcad-bm01-stop-bypass/cases/13/01/design
result=outputs/funcad-bm01-refinement/my-run
python main.py refine-step-stop "$design" "$result"
python -m examples.funcad.visualize "$result"
```

打开输出目录中的 replay.html 即可自动对比。网页直接使用两版 STEP 的网格和截面。近接触处的最后一帧停在已验证可达的位置。result.json 另列出相邻的接触区间。正常开合模式沿原路返回，逆向重放使用相同刚体几何。

- 单独调用 `python main.py c2-step-range "$design"` 会输出 C2 报告。找到反例时退出码为 1，有限搜索用尽或未决时为 2。只检查规定开度附近有实际碰撞的正向限位。
- `refine-step-stop` 重新执行完整流程。可重复指定 `--replay path.json` 传入其他路径，每个文件包含 path 数组，每行是角度、X、Y、Z 位移，单位为度和毫米。先在原件确认这些路径，随后在修复件重放。before.json 和 after.json 同时保留旧路径、全新搜索及未决计数。
- 连续回放使用旋转包围盒、实际 B-rep 距离和运动位移界。无法确定的接触返回 unknown。首次碰撞先通过采样定位，再二分并独立确认开盖路径。开度容差取自输入。
- 对修复件，C2 还寻找小于开度上限的一处必经角度，在该姿态验证一个挡片材料点深入固定限位实体。只要允许的姿态偏差不足以把该点移出固定材料，任何连续的该域内开盖路径都无法越过此角度。默认平移范数上限 0.8 mm，绕输入铰链原点的残余转角上限 0.5°。若该点位于平行销轴的实际直边上，还可沿边选取另一个材料点抵消轴向位移。domain 给出可与径向偏移同时发生的独立轴向位移范围。边界为数值刚体几何结论，材料和受力需另外实测。

实际数据见 outputs/funcad-bm01-refinement/verified。论文图应区分原提交的动力学结果、本实验的刚体几何复验和实物测量。

### 比较修改原挡杆和添加挡肩

`--selection review` 会准备原挡杆移位、改为 D 形、沿原杆形成连续接触面、局部挡肩四类方案。安装座损失或阻挡余量不足会淘汰初选。通过初选的几何分别导出并送入同一 C2。结果写入 review.json，局部截面和整机相机叠图在 options/ 各候选下。像素差取决于相机和分辨率。

```sh
python main.py refine-step-stop "$design" "$result" --selection review
python main.py serve-step-review "$result"
```

第二条命令是供 MCP 客户端启动的 stdio 服务。Agent 依次调用 manual、inspect_repair 和 choose_repair；最后一步需要说明形态与材料的取舍。成功选择的 STEP、证据和决定在 selected/，可用 `python -m examples.funcad.visualize "$result/selected"` 生成自动播放页面。未指定 review 时，程序先筛掉 C2 未通过项，再比较固定视角的外轮廓，轮廓近似持平时依次比较新增的轴向截面变化位置、可见变化和材料改变量。此排序是设计偏好。
