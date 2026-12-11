"""Figures use recorded final geometry and independently checked outcomes."""

import csv, sys
from pathlib import Path
import numpy as np
from examples.loop.figures import (
    plt,
    panels,
    save,
    INK,
    SLATE,
    TEAL,
    RED,
    FIXED,
    MOVING,
)
from examples.loop.repair_figures import fill, parts
from examples.loop.study_results import choices, read, NAMES, ARMS
from verification.solids import load_volume, solid


def gauge(root):
    base = root / "runs/study1/11"
    seed = base / "guided/session/seed"
    meshes = [
        [
            (load_volume(seed / "inputs" / (v["visuals"][0]["module"] + ".stl"))[0], c)
            for v, c in zip(
                read(seed / "source.json")["links"].values(), [FIXED, MOVING]
            )
        ]
    ]
    meshes.extend(parts(choices(base / a)["selected"]) for a in ARMS)
    fig = plt.figure(figsize=(12, 5.5))
    views = panels(meshes, [0.48, -1.5, 1.15], 820, 460)
    for i, (title, m, image) in enumerate(
        zip(
            [
                "Virtual pivot",
                "C2 only  /  shoulder screw",
                "C1 + C2 + C3  /  split hooks",
            ],
            meshes,
            views,
        )
    ):
        x = 0.012 + i * 0.332
        fig.text(x + 0.012, 0.928, title, color=INK, weight="bold", fontsize=14)
        ax = fig.add_axes([x, 0.504, 0.31, 0.387])
        ax.imshow(image)
        ax.axis("off")
        ax = fig.add_axes([x, 0.128, 0.31, 0.352])
        T = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0]], float)
        for mesh, c in m:
            fill(ax, solid(mesh).transform(T).slice(0.013), np.array(c) / 255)
        ax.set(xlim=(-14, 14), ylim=(-1, 15), aspect="equal", xticks=[], yticks=[])
        for sp in ax.spines.values():
            sp.set_color("#d0dcdf")
        if i == 0:
            ax.plot([0, 0], [-1, 15], "--", color=INK, lw=1)
            ax.plot([-12, -7], [2, 2], color=INK, lw=2)
            ax.text(-9.5, 2.6, "5 mm", ha="center", fontsize=9)
        fig.text(
            x + 0.012,
            0.046,
            [
                "The pointer floats above the dial.",
                "The screw seats from above.",
                "The hooks must pass the narrow bore.",
            ][i],
            color=SLATE,
            fontsize=11,
        )
    save(fig, root, "gauge-comparison")


def matrix(root):
    base = root / "runs/study1/held-out"
    rows = list(csv.DictReader((base / "comparison.csv").open()))
    lookup = {(r["case"], r["arm"], r["selection"]): r for r in rows}
    assert len(lookup) == 28
    fig = plt.figure(figsize=(12, 7.8))
    from matplotlib.patches import FancyBboxPatch

    fig.text(0.025, 0.93, "What changed after revision?", size=22, weight="bold")
    fig.text(
        0.025,
        0.877,
        "Read each pair from left to right. The first square shows the initial attempt and the second shows the selected design.",
        size=12,
        color=SLATE,
    )
    cols = ["geometry", "coverage", "nominal", "assembly", "interfaces", "range"]
    titles = ["Solids", "Travel", "Stops", "Install", "Gaps", "Range"]
    palette = {
        "pass": ("#d6efe7", TEAL, "P"),
        "fail": ("#ffe3d9", RED, "F"),
        "unknown": ("#e8edf1", SLATE, "?"),
        "na": ("#ffffff", SLATE, "–"),
        "missing": ("#eee7f5", "#674083", "M"),
    }

    def state(r, key):
        if r["availability"] != "assessed":
            return "missing"
        if key == "nominal" and r["mode"] == "continuous":
            return "na"
        return r[key] if r[key] in palette else "unknown"

    for a, arm in enumerate(ARMS):
        start = 0.134 + 0.438 * a
        fig.text(
            start,
            0.81,
            ["C2 only", "C1 + C2 + C3"][a],
            weight="bold",
            size=16,
            color=INK,
        )
        for j, title in enumerate(titles):
            x = start + 0.068 * j
            fig.text(x + 0.029, 0.761, title, ha="center", size=10.5, weight="bold")
            for i, k in enumerate(NAMES):
                y = 0.687 - i * 0.073
                for h, s in enumerate(["first", "selected"]):
                    bg, fg, txt = palette[state(lookup[k, arm, s], cols[j])]
                    xx = x + 0.030 * h
                    fig.add_artist(
                        FancyBboxPatch(
                            (xx, y),
                            0.027,
                            0.048,
                            boxstyle="round,pad=0.0001,rounding_size=.003",
                            transform=fig.transFigure,
                            fc=bg,
                            ec="none",
                        )
                    )
                    fig.text(
                        xx + 0.0135,
                        y + 0.024,
                        txt,
                        ha="center",
                        va="center",
                        size=11,
                        weight="bold",
                        color=fg,
                    )
                if a == j == 0:
                    fig.text(
                        0.025,
                        y + 0.024,
                        NAMES[k],
                        va="center",
                        size=12,
                        weight="bold",
                        color=INK,
                    )
    fig.text(
        0.025,
        0.17,
        "P   Pass          F   Failure          ?   Unresolved or not evaluated          –   No stop required",
        size=11,
        color=INK,
    )
    fig.text(
        0.025,
        0.108,
        "Travel checks the requested sweep. Stops test the two seated endpoints. Range also considers paths around the stops.",
        size=11,
        color=SLATE,
    )
    fig.text(
        0.025,
        0.062,
        "Install checks the declared rigid assembly. We measure gaps at the declared interfaces. All final designs stayed within the edit regions.",
        size=11,
        color=SLATE,
    )
    save(fig, root, "paired-matrix")


def fan(root):
    """Compare the last failed placement and verified plan using identical solids."""
    import hashlib
    from examples.loop.study_results import events, archived

    d = root / "runs/study1/03/guided"
    old, new = [
        archived(d / "session", e["result"])
        for e in events(d)
        if e["op"] in ("compile", "verify")
    ][-2:]

    def hashes(r):
        return {
            p.name: hashlib.sha256(p.read_bytes()).hexdigest()
            for p in Path(r["directory"]).glob("*.stl")
        }

    assert len(hashes(old)) == 4 and hashes(old) == hashes(new)
    prior = next(
        x for x in old["checks"] if x["stage"] == "assembly" and x["part"] == "head"
    )
    current = [x for x in new["checks"] if x["stage"] == "assembly"]
    assert (
        prior["insertion"] == [0, 0, -1]
        and current[0]["insertion"] == [0, -1, 0]
        and all(x["status"] == "pass" for x in current)
    )
    b = Path(new["directory"])
    a, h = [solid(load_volume(b / (n + ".stl"))[0]) for n in ("stand", "head")]
    dz = prior["travel_mm"]
    hit = a ^ h.translate([0, 0, dz])
    assert hit.volume() > 0
    x = (hit.bounding_box()[0] + hit.bounding_box()[3]) / 2
    frame = np.array([[0, 1, 0, 0], [0, 0, 1, -54], [1, 0, 0, 0]], float)
    body = a.transform(frame).slice(x)
    head = h.transform(frame).slice(x)
    fig = plt.figure(figsize=(14, 4.36))
    fig.text(0.015, 0.904, "Right pivot", weight="bold", size=15, color=INK)
    ax = fig.add_axes([0.007, 0.17, 0.225, 0.68])
    ax.imshow(next(panels([parts(new)], [1.42, -1.6, 0.65], 670, 606)))
    ax.axis("off")
    fig.text(
        0.015, 0.088, "The orange tab belongs to the head.", size=10.5, color=SLATE
    )
    for i, (title, part) in enumerate(
        [
            ("From above", head.translate([0, dz])),
            ("From the side", head.translate([8, 0])),
            ("Seated", head),
        ]
    ):
        left = 0.249 + i * 0.25
        fig.text(left, 0.904, title, weight="bold", size=16, color=INK)
        ax = fig.add_axes([left, 0.186, 0.225, 0.65])
        fill(ax, body, np.array(FIXED) / 255)
        fill(ax, part, np.array(MOVING) / 255)
        overlap = body ^ part
        if i == 0:
            assert overlap.area() > 0
            fill(ax, overlap, "#ce2823", edge="#ce2823")
            ax.annotate(
                "Overlap",
                xy=(0, 3.9),
                xytext=(-9.8, 8.5),
                weight="bold",
                color="#ac221e",
                size=11,
                arrowprops=dict(arrowstyle="->", color="#ac221e", lw=1.4),
                bbox=dict(fc="white", ec="none", pad=1.5),
            )
        else:
            assert overlap.area() < 1e-6
        if i < 2:
            u, v = ((0, dz), (0, dz - 4.8)) if i == 0 else ((7.2, -5.35), (1.1, -5.35))
            ax.annotate(
                "",
                xy=v,
                xytext=u,
                arrowprops=dict(arrowstyle="-|>", color=INK, lw=2.4, mutation_scale=18),
            )
        if i == 2:
            ax.plot([-10, -5], [-8.8] * 2, lw=2.3, color=INK)
            ax.text(-7.5, -8.25, "5 mm", ha="center", size=9)
        ax.set(aspect="equal", xlim=(-12, 12), ylim=(-10.2, 11.4), xticks=[], yticks=[])
        for sp in ax.spines.values():
            sp.set_color("#cadaed")
        fig.text(
            left,
            0.088,
            [
                f"The tab hits the stand {dz:.2f} mm up.",
                "The tab clears the stand.",
                "Both pins can now be installed.",
            ][i],
            size=10.5,
            color=SLATE,
        )
    save(fig, root, "fan-route")


def lid(root):
    """Show a replayed bypass beside a hypothetical collision at exactly the same angle."""
    import json
    from verification.finite_motion.paths import transform
    from .figures import pose

    d = root / "runs/study1/12/c2_only"
    r = choices(d)["selected"]
    b = Path(r["directory"])
    j = read(b / "source.json")["joints"][0]
    motion = read(d.parents[1] / "held-out/12/c2_only/selected/summary.json")["joints"][
        0
    ]["motion_range"]
    hit = motion["escape"]["upper"]
    assert hit["replay"]["status"] == "clear" and motion["coverage"] == "pass"
    pivot = np.array(j["origin_mm"])
    path = hit["path"]
    t = np.eye(4)
    for step in path:
        t = transform(t, pivot, step["child"])
    assert np.allclose(t, hit["replay"]["pose"]["child"])
    lift = np.array(path[1]["child"]["shift_mm"])
    assert np.allclose(lift, [0, 0, 0.15])
    a, h = [solid(load_volume(b / (n + ".stl"))[0]) for n in ("tray", "lid")]
    raised = h.transform(t[:3])
    seated = raised.translate((-lift).tolist())
    contact = a ^ seated
    assert contact.volume() > 0 and (a ^ raised).volume() < 1e-7
    stats = dict(
        replayed_angle_deg=np.degrees(hit["travel"]),
        lift_mm=lift.tolist(),
        seated_overlap_mm3=contact.volume(),
        raised_overlap_mm3=(a ^ raised).volume(),
        path=path,
        scope="The seated pose is hypothetical. Only the raised path was replayed clear. No upper bound or claim about force.",
    )
    (root / "lid-path.json").write_text(json.dumps(stats, indent=2) + "\n")
    frame = np.array([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0]], float)
    wall = a.transform(frame).slice(0.01)
    fig = plt.figure(figsize=(12, 4.65))
    view = next(panels([pose(parts(r), j, j["limits"][1])], [-1.7, -1, 0.75], 750, 600))
    ax = fig.add_axes([0.008, 0.17, 0.319, 0.66])
    ax.imshow(view)
    ax.axis("off")
    fig.text(0.024, 0.90, "Target pose", size=16, weight="bold")
    fig.text(
        0.024, 0.075, "The lid opens through the requested 105°.", color=SLATE, size=11
    )
    for i, m in enumerate([seated, raised]):
        left = 0.346 + i * 0.329
        fig.text(
            left,
            0.90,
            ["Fixed axis at 108.03°", "Lifted axis at 108.03°"][i],
            size=16,
            weight="bold",
        )
        ax = fig.add_axes([left, 0.17, 0.302, 0.66])
        sec = m.transform(frame).slice(0.01)
        fill(ax, wall, np.array(FIXED) / 255)
        fill(ax, sec, np.array(MOVING) / 255)
        if not i:
            fill(ax, sec ^ wall, "#c02424", edge="#c02424")
        ax.plot([37.55, 38.05], [10.81, 10.81], color=INK, lw=2)
        ax.text(
            37.8,
            10.92,
            "0.5 mm",
            ha="center",
            size=9,
            bbox=dict(fc="white", ec="none", pad=0.7),
        )
        ax.set(
            aspect="equal",
            xlim=(37.35, 40.85),
            ylim=(10.56, 13.48),
            xticks=[],
            yticks=[],
        )
        for sp in ax.spines.values():
            sp.set_color("#cbd5d8")
        fig.text(
            left,
            0.075,
            [
                "The red overlap rules out this pose.",
                "Lifting the lid by 0.15 mm clears the stop.",
            ][i],
            color=SLATE,
            size=11,
        )
    save(fig, root, "lid-bypass")


def slider(root):
    base = root / "runs/study1/13"
    seed = base / "guided/session/seed"
    items = [
        [
            (load_volume(seed / "inputs" / (v["visuals"][0]["module"] + ".stl"))[0], c)
            for v, c in zip(
                read(seed / "source.json")["links"].values(), [FIXED, MOVING]
            )
        ]
    ]
    reports = [choices(base / a)["selected"] for a in ARMS]
    items.extend(parts(r) for r in reports)
    fig = plt.figure(figsize=(12, 6))
    views = panels(items, [0.48, -1.4, 1.3], 820, 380)
    frame = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0]], float)
    cut = np.array([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0]], float)
    for i, (group, image) in enumerate(zip(items, views)):
        x = 0.018 + 0.33 * i
        fig.text(
            x,
            0.922,
            [
                "Virtual slider",
                "C2 only  /  dovetail",
                "C1 + C2 + C3  /  recessed guide",
            ][i],
            weight="bold",
            size=13,
        )
        ax = fig.add_axes([x, 0.59, 0.302, 0.306])
        ax.imshow(image)
        ax.axis("off")
        bodies = [(solid(m), np.array(c) / 255) for m, c in group]
        side = [m.transform(frame).project() for m, c in bodies]
        outline = side[0]
        for z in side[1:]:
            outline = outline + z
        if not i:
            original = outline
        changed = (outline - original) + (original - outline)
        pct = 100 * changed.area() / original.area()
        if i:
            view = next(
                v
                for v in reports[i - 1]["appearance"]["views"]
                if v["view"] == [0, 1, 0]
            )
            assert abs(pct - 100 * view["change_mm2"] / view["source_mm2"]) < 0.005
        ax = fig.add_axes([x, 0.441, 0.302, 0.13])
        fill(ax, outline, "#d4e1e6")
        fill(ax, changed, RED, edge=RED)
        ax.set(xlim=(-59, 59), ylim=(-3, 20), aspect="equal")
        ax.axis("off")
        fig.text(
            x,
            0.415,
            "Original side outline"
            if not i
            else f"{pct:.2f}% of the side outline changes",
            size=11,
            color=SLATE,
        )
        ax = fig.add_axes([x, 0.085, 0.302, 0.29])
        for m, c in bodies:
            fill(ax, m.transform(cut).slice(0.01), c)
        ax.set(xlim=(-22, 22), ylim=(-3, 20), aspect="equal", xticks=[], yticks=[])
        for sp in ax.spines.values():
            sp.set_color("#cadaed")
        fig.text(
            x,
            0.028,
            [
                "Section through the cursor",
                "The rail changes the side outline.",
                "The guide extends into the ruler.",
            ][i],
            size=11,
            color=SLATE,
        )
    save(fig, root, "slider-shape")


if __name__ == "__main__":
    root = Path(sys.argv[1])
    gauge(root)
    fan(root)
    lid(root)
    slider(root)
    if "--all" in sys.argv:
        matrix(root)
