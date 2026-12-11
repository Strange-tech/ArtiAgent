"""Publication figures from actual meshes. Use the same camera and scale for a pair."""

from pathlib import Path
import json
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image
import trimesh
from verification.views import project
from verification.solids import unit

INK = "#173449"
TEAL = "#08776f"
RED = "#bd502d"
SLATE = "#556876"
FIXED = (111, 153, 180)
MOVING = (240, 157, 75)
HARDWARE = (46, 165, 143)
plt.rcParams.update(
    {"font.family": "DejaVu Sans", "pdf.fonttype": 42, "text.color": INK}
)


def read(path):
    return json.loads(path.read_text())


def pose(items, joint, q):
    output = []
    for m, c in items:
        m = m.copy()
        if c == MOVING:
            a = unit(joint["axis"])
            if joint["type"] == "prismatic":
                m.apply_translation(a * q)
            else:
                m.apply_transform(
                    trimesh.transformations.rotation_matrix(q, a, joint["origin_mm"])
                )
        output.append((m, c))
    return output


def panels(groups, eye, width=750, height=440):
    z = unit(eye)
    x = unit(np.cross([0, 0, 1], z))
    frame = np.array([x, -np.cross(z, x), z])
    allpts = np.vstack([m.vertices for g in groups for m, c in g]) @ frame.T
    scale = 0.91 * min(
        np.array([width, height]) / np.maximum(np.ptp(allpts[:, :2], axis=0), 1e-6)
    )
    center = (allpts.min(0) + allpts.max(0)) / 2

    def transform(v):
        return (v @ frame.T - center) * scale + [width / 2, height / 2, 0]

    for items in groups:
        image = Image.new("RGB", (width, height), "white")
        project(image, items, transform)
        yield np.asarray(image)


def save(fig, folder, name):
    for ext in ["png", "pdf"]:
        fig.savefig(
            folder / (name + "." + ext),
            dpi=180,
            facecolor="white",
            metadata={"Creator": "ArtiAgent"},
        )
    plt.close(fig)


def sources(root, folder):
    fig = plt.figure(figsize=(12, 9))
    fig.text(0.045, 0.95, "Four new tests of joint travel", size=23, weight="bold")
    fig.text(
        0.045,
        0.91,
        "Virtual input meshes at two prescribed poses. The orange part moves relative to the blue part.",
        size=12,
        color=SLATE,
    )
    for i, (case, name, limits, eye) in enumerate(
        [
            ("11", "Sector gauge", "−55°   to   +75°", [0.1, -0.65, 1.5]),
            ("12", "Card case", "0°   to   105°", [0.9, -1.4, 1.15]),
            ("13", "Sliding marker", "−32   to   +32 mm", [0.15, -1, 1.5]),
            ("14", "Spool", "Continuous rotation", [1, -1.4, 1.05]),
        ]
    ):
        d = root / "sources" / case
        j = read(d / "spec.json")["joints"][0]
        items = [
            (trimesh.load_mesh(d / "virtual" / (j[k] + ".stl")), c)
            for k, c in [("parent", FIXED), ("child", MOVING)]
        ]
        angles = j["limits"] if i != 3 else [0, np.pi / 6]
        x = 0.045 + 0.477 * (i % 2)
        y = 0.84 - 0.39 * (i // 2)
        fig.text(x, y, case + "    " + name, size=16, weight="bold")
        fig.text(x, y - 0.034, limits, size=12, color=TEAL)
        for k, im in enumerate(
            panels([pose(items, j, t) for t in angles], eye, 650, 580)
        ):
            ax = fig.add_axes([x + 0.221 * k, y - 0.319, 0.214, 0.264])
            ax.imshow(im)
            ax.axis("off")
            fig.text(
                x + 0.105 + 0.221 * k,
                y - 0.335,
                (["Lower limit", "Upper limit"] if i != 3 else ["Rest", "After 30°"])[
                    k
                ],
                ha="center",
                size=10,
                color=SLATE,
            )
    fig.text(
        0.045,
        0.023,
        "All four virtual sweeps cleared. These inputs contain no physical joint hardware. Scale is fixed within each pair.",
        size=10,
        color=SLATE,
    )
    save(fig, folder, "virtual-inputs")


if __name__ == "__main__":
    import sys

    sources(Path(sys.argv[1]), Path(sys.argv[2]))
