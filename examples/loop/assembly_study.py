"""Inspect archived solids without altering any build or C2 verdict."""

from pathlib import Path
import json, sys
import numpy as np
from examples.loop.figures import read, save, plt, INK, SLATE, RED, TEAL
from examples.loop.repair_figures import final, fill
from verification.refinement.assembly_feedback import diagnose, sections, trim_section
from verification.solids import load_volume, solid


def panel(fig, x, y, a, b, center, r):
    ax = fig.add_axes([x, y, 0.202, 0.236])
    fill(ax, b, "#b7cfdf")
    fill(ax, a, "#f7b863")
    fill(ax, a ^ b, RED)
    u, v = center
    ax.set(xlim=(u - r, u + r), ylim=(v - r, v + r), aspect="equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for spine in ax.spines.values():
        spine.set_color("#c2ced6")
    return ax


def run(root):
    fig = plt.figure(figsize=(12, 9))
    fig.text(0.04, 0.943, "Why the split pins catch", size=23, weight="bold")
    fig.text(
        0.04,
        0.9,
        "Each row cuts across the insertion path. Orange is the pin, blue is the socket and red is overlap.",
        size=12,
        color=SLATE,
    )
    for x, s in zip(
        [0.04, 0.285, 0.515, 0.748],
        ["Measured section", "Original tip", "Proposed trim", "Pressed inward"],
    ):
        fig.text(x, 0.845, s, weight="bold", size=13)
    data = {}
    for k, name, y in [
        ("03", "Fan pin", 0.57),
        ("05", "Stand axle", 0.278),
        ("06", "Drawer", 0),
    ]:
        report = final(root / "offline/paired1" / k)
        path = Path(report["directory"])
        plan = read(path / "plan.json")
        meshes = {n: load_volume(path / (n + ".stl"))[0] for n in plan["parts"]}
        diag = diagnose(report, meshes, plan)
        data[k] = diag
        e = diag["collisions"][0]
        a, b = sections({n: solid(m) for n, m in meshes.items()}, e)
        print(k, diag["order"]["state"], e.get("section_options"), flush=True)
        if k == "06":
            panel(fig, 0.055, 0.017, a, b, [0, 5.3], 5.8)
            fig.text(
                0.285,
                0.188,
                "The drawer catches on a different feature",
                size=14,
                weight="bold",
            )
            height = e["overlap_box_mm"][5] - e["overlap_box_mm"][2]
            fig.text(
                0.285,
                0.141,
                f"The red patch is {height:.2f} mm tall where the drawer meets the pawl. The pawl would have",
                size=11,
            )
            fig.text(
                0.285,
                0.110,
                "to move out of the way. This section cannot tell us whether it will spring back.",
                size=11,
            )
            continue
        meta, trimmed, pressed = trim_section(a, b)
        screen = e["split_screen"]
        center = np.array(a.bounds()).reshape(2, 2).mean(0)
        fig.text(0.04, y + 0.201, name, weight="bold", size=15)
        for i, t in enumerate(
            [
                f"Tip width   {screen['tip_span_mm']:.2f} mm",
                f"Opening    {screen['opening_span_mm']:.2f} mm",
                f"Too wide   {screen['excess_mm']:.2f} mm",
                f"Press each half {meta['shift_per_side_mm']:.2f} mm",
            ]
        ):
            fig.text(
                0.04, y + 0.151 - i * 0.041, t, size=11, color=RED if i == 2 else INK
            )
        for i, part in enumerate([a, trimmed, pressed]):
            ax = panel(
                fig, 0.257 + 0.232 * i, y, part, b, center, 4.5 if k == "03" else 3.9
            )
            if i == 0:
                d = np.array(screen["assumed_closure_uv"])
                for sign in (-1, 1):
                    ax.annotate(
                        "",
                        xy=center + sign * 0.4 * d,
                        xytext=center + sign * 2.45 * d,
                        arrowprops=dict(arrowstyle="-|>", color=INK, lw=2),
                    )
            if i:
                txt = (
                    f"{meta['remaining_lip_mm2']:.2f} mm² still projects past the rim"
                    if i == 1
                    else "Clear in this section only"
                )
                fig.text(
                    0.358 + 0.232 * i,
                    y - 0.022,
                    txt,
                    ha="center",
                    size=9,
                    color=TEAL if i == 2 else SLATE,
                )
    fig.text(
        0.285,
        0.058,
        "The two right columns are 2D proposals with a 0.15 mm allowance. Full insertion,",
        size=10,
        color=SLATE,
    )
    fig.text(
        0.285,
        0.034,
        "elastic recovery and retention still need testing. No original part was changed.",
        size=10,
        color=SLATE,
    )
    (root / "assembly-study.json").write_text(json.dumps(data, indent=2) + "\n")
    save(fig, root, "assembly-sections")


if __name__ == "__main__":
    run(Path(sys.argv[1]))
