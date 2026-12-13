"""Generate one indexed plate of independent A1 clearance coupons, without printing."""

import trimesh

from modeling.export import save

from ..manufacturability import export_plates
from .calibration import GAPS, template
from .plates import layout
from .printing import slice_plates


def build():
    plate = []

    def box(extent, center):
        return trimesh.creation.box(extents=extent).apply_translation(center)

    for i, gap in enumerate(GAPS):
        x = (i - 3.5) * 23
        # Radial single-wall gap. The pin and sleeve both start on the bed.
        sleeve = trimesh.creation.annulus(4 + gap, 8, 6, sections=192)
        pin = trimesh.creation.cylinder(radius=4, height=10, sections=192)
        plate.extend([sleeve.apply_translation([x, 14, 3]), pin.apply_translation([x, 14, 5])])
        # The underside of a fixed-height bridge faces the tab. Both side
        # gaps are deliberately large, so this is a vertical release screen.
        blank = box([17, 12, 8], [x, -14, 4])
        channel = box([11, 16, 8], [x, -14, 2])
        frame = trimesh.boolean.difference([blank, channel], engine="manifold")
        slider = box([8, 21, 6 - gap], [x, -14, (6 - gap) / 2])
        plate.extend([frame, slider])
    # Off-centre marker at minimum gap. Keep the two rows identifiable on a loose plate.
    plate.append(box([3, 5, 2], [-94, 14, 1]))
    return trimesh.util.concatenate(plate)


def generate(out, *, slice_a1=False):
    out.mkdir(parents=True, exist_ok=False)
    meshes = {"clearance_ladder": build()}
    plan = dict(parts={"clearance_ladder": "coupon"}, bed_mm=[256] * 3)
    plates, checks = export_plates(out, meshes, plan)
    packed = layout(plates, meshes, plan)
    checks.append(packed)
    if slice_a1 and packed["status"] == "pass":
        checks.extend(slice_plates(plates, [p["file"] for p in packed["plates"]], preset="a1-pla"))
    record = next((r for r in checks if r["stage"] == "slice" and r["status"] == "pass"), {})
    save(out / "observations.json", template(record.get("profile", {})))
    result = dict(
        checks=checks,
        gaps_mm=GAPS,
        print_ready=False,
        scope="Nominal radial XY and overhead bridge gaps. Check each printed piece. Layer rounding applies.",
    )
    save(out / "checks.json", result)
    (out / "README.md").write_text(
        """# A1 共印间隙试片

以小矩形标记所在的一端为起点，两排依次为 0.15、0.20、0.25、0.30、0.35、0.40、0.45、0.50 mm，均为单侧名义净空。桥下间隙会受实际层高取整影响。先在切片预览逐层查看桥下及首层。不要单独排布各个壳体。

圆柱排 radial_xy 逐个检查销能否首次自由转动、转满一周。拱桥排 bridge_z 检查滑块能否首次释放、完整滑出。记录粘连、支撑和异常用力。不要先打磨。多打几组可将同一行复制并分别填写试件编号。填好 observations.json 的 specimen_id、first_release、full_travel 后由宿主加入 fixed_plan.co_print_calibration。使用布尔值 true 或 false，未测两项保留 null。

两排分别取已测至最大间隙且其间全部试件通过的最小档位。完整工艺筛查保守取两者较大值，不能代替成品首次脱开和全程测试。换材料、层高、机型或工艺需重测。仅切片不会生成实测结果。
""",
        encoding="utf-8",
    )
    return result
