# 从虚拟关节到多轴几何复验

常规 URDF 的 `revolute`、`continuous`、`prismatic` 沿用原流程。需要多个自由度时，可在 URDF 中保留一个 `fixed` 或 `floating` 占位关节，另用 `motion.json` 定义各坐标的行程。也接受同类型关节标签。已有的单轴运动不会被覆盖。

| 类型 | 坐标顺序 | 默认轴，均在 URDF 关节局部坐标系内 |
| --- | --- | --- |
| `universal` | 转、转 | X、Y |
| `spherical` | 转、转、转 | X、Y、Z |
| `cylindrical` | 移、转 | 同一根轴，默认 Z |
| `planar` | 移、移、转 | 面内两正交方向及法向，默认 X、Y、Z |

## C1 · 输入与建模

例如，阅读灯支架的万向节叫 `tilt`。下列 `motion.json` 规定两根转轴分别可调约 ±20° 和 ±10°。

```json
{
  "tilt": {
    "type": "universal",
    "axes": [[1,0,0], [0,1,0]],
    "limits": [[-0.349,0.349], [-0.175,0.175]]
  }
}
```

平移用毫米，转动用弧度。每个区间有限、长度为正且包含零。轴向量须为单位向量，三轴须构成右手正交系。圆柱关节两根轴相同。平面与圆柱关节省略 `axes` 时，可用 URDF 的 `axis` 指定法向或共轴方向。轴的排列影响结果。例如万向节采用内禀旋转 `R1(q1) @ R2(q2)`。平面运动先绕枢轴旋转，再沿固定面内方向平移。球铰的矩形角度域只描述指定姿态集合，在中间角为 ±90° 时欧拉参数出现奇异性。

```sh
python main.py prepare model.urdf --motion-spec motion.json --work "$SOURCE"
python main.py freeze "$RUN" --source "$SOURCE" --contract contract.json
python main.py synthesize "$RUN/seed" --joint tilt
```

沿用[运行指南](../generation/README.md)指定可编辑区域、工艺和目标间隙。C1 报告局部材料、可用通道、组合目标姿态的碰撞，以及静止位附近可以沿哪些非目标方向自由移动。探针的长度只决定测量尺度。原生 Blender 的 `author` 也接受上述字段，此时轴和 `origin_mm` 使用装配后的 Z 向上世界坐标。多轴导出包含 `model.urdf` 与 `motion.json`，两者要一同保留。

中间件可在 `plan.json` 中声明。假设 `fork_in` 属于父链接，`cross` 和 `fork_out` 都属于子链接。以下声明让十字轴仅跟随第一根转轴，输出叉臂跟随完整的两轴运动。

```json
{"joint_stages": {"tilt": {"cross": 1}}}
```

数字表示从第一项开始跟随几个坐标。三环手腕可将中间环、内环分别设为 1 和 2。至少保留一个跟随完整运动的子件。每个运动组内部假设刚性相连，连接是否可靠仍需验证。

## C2 · 复验与回放

```sh
python main.py c2-dof "$BUILD" --subdivisions 2
```

`BUILD` 包含 `source.json`、`plan.json` 和装配坐标下的分件 STL。命令检查静止几何和规定行程。完整编译及独立复验也会检查同一组运动。逐关节固定其他关节，检查整个坐标区间的笛卡尔积，同时检查中间件之间的相对运动。

- 先检查原位、单轴极值和组合角点。发现实体穿透时，`findings` 给出部件、坐标、变换、重叠体积和位置。`requested_path` 描述从零位到碰撞姿态的请求路径，未断言碰撞之前的每个姿态都可达。
- 通过三角面片到枢轴或轴线的径向距离与轴向投影界证明全程分离。仍未决时，细分运动域，在各子域用中心姿态的表面距离减去最坏点位移。旋转位移至多为枢轴半径乘角变化，平移位移至多为各坐标变化量之和。只有每对运动组的完整区域都取得正间隙下界，才报告规定运动覆盖通过。
- `subdivisions` 从 1 到 6，每对零件最多查询 `256 × 2^subdivisions` 个姿态。切触或预算耗尽保留为 `unknown`。多轴同时运动还可在宿主测试中声明 `{"op":"coupled","args":{"waypoints":[{},{"tilt":[0.2,-0.1]}]}}`。该项只检查给定折线路径。

`motion_range.coverage` 只回答刚体能否按要求运动。越界运动、意外脱出和多轴受力运动没有充分证据时保持未决。柔性变形、螺栓预紧、卡扣装入和实际打印配合需要单独证据。
