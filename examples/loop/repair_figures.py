"""Sections from actual exported solids, plus full-verification measurements."""

from pathlib import Path
import csv, math, sys
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.path import Path as DrawPath
from matplotlib.patches import PathPatch
from examples.loop.figures import (
    read,
    panels,
    save,
    INK,
    SLATE,
    TEAL,
    RED,
    FIXED,
    MOVING,
    HARDWARE,
)
from verification.refinement.priority import travel
from verification.solids import solid, load_volume


def final(root):
    audit = read(root / "review.json")
    if not audit["current_verification"]:
        raise ValueError("No verified selection")
    report = read(Path(audit["report"]))
    assert Path(report["directory"]).is_dir()
    return report


def parts(report):
    d = Path(report["directory"])
    j = read(d / "source.json")["joints"][0]
    return [
        (
            load_volume(d / (n + ".stl"))[0],
            FIXED if n == j["parent"] else MOVING if n == j["child"] else HARDWARE,
        )
        for n in read(d / "plan.json")["parts"]
    ]


def section(report, x, z):
    T = np.array([[0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, -z], [1.0, 0.0, 0.0, 0.0]])
    return [(solid(m).transform(T).slice(x), c) for m, c in parts(report)]


def fill(ax, s, color, edge=INK):
    paths = []
    for a in s.to_polygons():
        if len(a) > 2:
            paths.append(DrawPath(np.vstack([a, a[0]]), closed=True))
    if paths:
        ax.add_patch(
            PathPatch(
                DrawPath.make_compound_path(*paths),
                facecolor=color,
                edgecolor=edge,
                lw=0.55,
            )
        )


def measure(report):
    j = next(iter(travel(report).values()))
    scale = 180 / math.pi if j["unit"] == "rad" else 1
    a = report["appearance"]
    counts = lambda k: sum(
        x["status"] == "pass" for x in report["checks"] if x["stage"] == k
    )
    row = dict(
        coverage=j["coverage"],
        range_status=j["status"],
        unit="deg" if scale != 1 else "mm",
        full_turn=j["full_turn"],
        silhouette_pct=a["silhouette_pct"],
        worst_view_pct=a["worst_view_pct"],
        solid_xor_pct=a["solid_xor_pct"],
        assembly_pass=counts("assembly"),
        assembly_steps=sum(x["stage"] == "assembly" for x in report["checks"]),
        wall_pass=counts("wall_samples"),
        walls=sum(x["stage"] == "wall_samples" for x in report["checks"]),
    )
    for side in ("lower", "upper"):
        end = j.get(side) or {}
        for k in ("clear_extra", "blocked_extra"):
            row[side + "_" + k] = (
                None
                if end.get(k) is None or end.get("unrestricted")
                else end[k] * scale
            )
        e = (j.get("escape") or {}).get(side) or {}
        row[side + "_bypass_extra"] = (
            None if e.get("extra") is None else e["extra"] * scale
        )
    return row


def figure(old, new, folder, case):
    fan = case == "03"
    title = (
        "A slot limits the fan head"
        if fan
        else "A small stop changes how the stand can move"
    )
    desc = (
        "The original head could turn a full circle. The revised joint keeps the requested 79.07° arc."
        if fan
        else "The stand still folds through 49.85°. A small pad limits how far it can turn back along the axis."
    )
    x, z = (-31.55, 54.0) if fan else (-11.0, 70.0)
    xlim, ylim = ((-8, 8), (-7.6, 8.4)) if fan else ((1, 15), (-7, 7))
    fig = plt.figure(figsize=(12, 7.2))
    fig.text(0.048, 0.92, title, size=22, weight="bold")
    fig.text(0.048, 0.864, desc, color=SLATE, size=12)
    for x0, title0 in zip(
        [0.05, 0.356, 0.664], ["Object at rest", "Before repair", "After repair"]
    ):
        fig.text(x0, 0.79, title0, size=13, weight="bold")
    ax = fig.add_axes([0.035, 0.40, 0.285, 0.365])
    ax.imshow(
        next(
            panels(
                [parts(new)], [-1.35, -1.6, 0.65] if fan else [0.7, 1.2, 0.42], 670, 590
            )
        )
    )
    ax.axis("off")
    oldsec = section(old, x, z)
    newsec = section(new, x, z)
    for idx, sec in enumerate((oldsec, newsec)):
        ax = fig.add_axes([0.35 + 0.306 * idx, 0.397, 0.274, 0.36])
        for s, c in sec:
            fill(ax, s, np.array(c) / 255.0)
        if idx:
            for (a, _), (b, _) in zip(oldsec, newsec):
                fill(ax, b - a, "#bd492c")
        ax.set(xlim=xlim, ylim=ylim, aspect="equal")
        ax.set_xticks([])
        ax.set_yticks([])
        for spine in ax.spines.values():
            spine.set_color("#cbd5d8")
        ax.plot([xlim[1] - 4, xlim[1] - 2], [ylim[0] + 0.9] * 2, color=INK, lw=2.3)
        ax.text(
            xlim[1] - 3,
            ylim[0] + 1.3,
            "2 mm",
            size=8,
            ha="center",
            bbox=dict(fc="white", ec="none", pad=0.3),
        )
    fig.text(
        0.05,
        0.36,
        "Blue is fixed. Orange moves. Green marks hardware. Red shows added material in the section.",
        color=SLATE,
        size=10,
    )
    fig.text(
        0.05,
        0.327,
        f"Both sections cut the assembled meshes at X = {x:g} mm. White space inside the outline is empty.",
        color=SLATE,
        size=10,
    )
    a, b = measure(old), measure(new)
    j = next(iter(travel(new).values()))
    esc = j["escape"]["lower"]
    shift = np.sum([step["child"]["shift_mm"] for step in esc["path"]], axis=0)
    side = "Y" if abs(shift[1]) > 0 else "Z"
    amount = shift[1] if side == "Y" else shift[2]
    stop = (
        "Both ends stop at about 1.97° extra."
        if fan
        else "Reverse travel falls from 3.72° to 2.13° extra."
    )
    text = [
        ("Travel on the axis", stop, "The whole target interval remains clear.", TEAL),
        (
            "A remaining path",
            f"A {amount:+.2f} mm shift along {side} lets the part turn",
            f"{b['lower_bypass_extra']:.2f}° past the lower limit. This is a lower bound.",
            RED,
        ),
        (
            "Change in outline",
            f"{a['silhouette_pct']:.3f}% before and {b['silhouette_pct']:.3f}% after repair.",
            "Seven views at rest, relative to the virtual input.",
            INK,
        ),
    ]
    for i, (title0, l1, l2, color) in enumerate(text):
        xx = 0.05 + i * 0.308
        fig.text(xx, 0.251, title0, weight="bold", color=color, size=12)
        fig.text(xx, 0.208, l1, size=9.4)
        fig.text(xx, 0.178, l2, size=9.4)
    note = (
        "The head can enter the stand. Both pin insertions still fail. The stand and head now also fail wall screening."
        if fan
        else "The stand can enter the cradle. The axle still fails the rigid insertion test. The original upper detour also remains open."
    )
    fig.text(0.05, 0.093, note, size=10.2, weight="bold")
    fig.text(
        0.05,
        0.047,
        "Development case   /   Rigid geometry with hardware assigned to links   /   3° per end is an exploratory allowance   /   No print test",
        color=SLATE,
        size=9,
    )
    save(fig, folder, "repair-" + case)


def collect(root, version, folder):
    rows = []
    for case in ["03", "05", "06"]:
        old = final(root / "offline/dev1" / case)
        path = root / "offline" / version / case
        new = final(path)
        for label, r in [("before", old), ("after", new)]:
            rows.append(dict(case=case, design=label, **measure(r)))
        if case != "06":
            figure(old, new, folder, case)
    with (folder / "offline-repairs.csv").open("w") as f:
        w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    r = Path(sys.argv[1])
    if sys.argv[2] == "preview":
        for k, v in [("03", "dev6"), ("05", "dev3")]:
            figure(final(r / "offline/dev1" / k), final(r / "offline" / v / k), r, k)
    else:
        collect(r, sys.argv[2], r)
