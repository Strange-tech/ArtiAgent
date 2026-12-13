# C2 机构专项检查

从项目根目录运行。第二条命令在新目录下写入分件 STL 和 `joint.json`，随后用读回的网格测量。

```sh
python main.py joint-catalog snap_ball
python main.py joint-build snap_ball --options '{"scale_mm":10,"clearance_mm":0.3}' --output outputs/snap-example
```

在 `plan.json` 的 `joint_protocols` 下，以原始关节名为键，将模板角色映射到实际零件名。尺寸单位为 mm，角度范围按源模型使用弧度。

```json
{
  "joint_protocols": {
    "neck": {
      "family": "snap_ball",
      "parts": {"socket": "lamp_arm", "ball": "lamp_head"},
      "parameters": {"scale_mm": 10, "clearance_mm": 0.3}
    }
  }
}
```

## 如何读报告

- `basis=mesh` 来自实际实体。检查连通性、静止干涉与件间距离，并按机构检查轴孔、柔性片截面、抽出路径、齿形、导轨啮合投影或磁铁座。报告给出柔性片截面的切面和包围矩形。斜切时不能把短边直接当作真实厚度。轴孔半径取所有三角形沿轴投影到法平面后到轴心的最小距离。局部直线抽出只考虑声明的零件。主动拆卸路径与使用中意外脱落需另行区分。
- `basis=nominal` 使用 C1 图纸。卡扣采用端载悬臂梁估计根部应变，柔性片采用均匀曲率，Kresling 按两组斜棱的长度变化筛查，波纹管比较母线展开长度。材料恢复、耦合变形和疲劳仍待实测。`drawing_binding` 说明实际网格能否与局部模板完全对应。安装、布尔融合或修改几何后，图纸估计仅供参考。
- 齿轮与棘轮按中面轮廓采样，Hirth 按端面峰线计齿。C2 测量半齿距及下一档的刚体干涉。若指定 `release_stroke_mm`，还会复测 Hirth 抬起后的半齿姿态。档位间的连续过渡与锁止承载仍需额外证据。
- `digital_blockers` 记录实体错误、实测干涉，以及主机明确要求的静止最小间隙或直通线缆半径不足。`specimen_pending` 列出需要实物验证的性质。对磁吸、杆接头、锥形卡入和卡入式球铰，若绑定当前网格的实测轴向拉脱力低于明确的使用载荷，也会阻止通过。估算的剪切或摩擦力仍只作参考。专项报告的 `conditional` 仅表示已完成有限检查。整机仍需核查目标行程、装配路径、防脱、制造与操作状态。

## 绑定实物记录

主机可在冻结的 `constraints.json` 中提供 `joint_evidence`。用完整装配体的 `report.json` 中 `joint_protocols.mesh_sha256` 或 `mesh_digest(meshes)` 取得摘要。摘要包括件名与装配坐标系中的所有三角形。面序、顶点编号和绕序不影响结果，实际坐标变化会使记录失效。主机负责确认试样、工艺、材料与测量条件。摘要本身无法认证实验来源。

下列数据仅演示字段。使用时替换为真实记录。保持力矩下界需覆盖对应操作状态的整段行程以及采样负载。只有上界低于需求时，才能从这组力矩记录推出保持力不足。单点测量、协议不符、区间不全或网格变化会保留未决状态。

```json
{
  "joint_evidence": {
    "elbow": {
      "mesh_sha256": "<完整装配体的 64 位十六进制摘要>",
      "specimen_id": "sample-002",
      "holding": {
        "protocol": "friction_hold",
        "continuous": true,
        "limits_rad": [-0.2, 1.0],
        "lower_torque_nm": 0.012,
        "upper_torque_nm": 0.016
      }
    }
  }
}
```

同一记录可按用途提供 `wire_radius_mm`（要求沿静止轴直通）、`required_gap_mm`（所有角色对的最小间隙）、`positions_deg` 与 `position_tolerance_deg`（零相位分度）、`allowable_strain`（无量纲）、`measured_set_mm`（永久张开量）、`pull_capacity_n` 与 `service_pull_n`（轴向负载）。这些记录只能由主机提供。Agent 的图纸参数不能写入性能结论。
