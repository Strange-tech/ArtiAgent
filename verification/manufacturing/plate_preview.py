"""Orthographic plate drawing from the actual placed solids."""

from html import escape

import manifold3d as md
import numpy as np


def draw_plate(path, bed, margin, placed):
    w, h = bed[:2]
    unit = max(w, h) / 320.0
    labels = []
    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="800" viewBox="0 0 {w} {h + (len(placed) + 1) * 16 * unit}">',
        f'<rect width="{w}" height="{h}" fill="#f1f4f7"/>',
        f'<rect x="{margin}" y="{margin}" width="{w - 2 * margin}" height="{h - 2 * margin}" fill="none" stroke="#768595" stroke-dasharray="3 3" stroke-width=".45"/>',
    ]
    for i, (name, m) in enumerate(placed, 1):
        obj = md.Manifold(
            md.Mesh64(np.array(m.vertices), np.array(m.faces, dtype=np.uint64))
        )
        contours = obj.project().simplify(0.04).to_polygons()
        curves = "".join(
            "M" + " ".join(f"{x:.3f},{h - y:.3f}" for x, y in poly) + "Z"
            for poly in contours
        )
        lines.append(
            f'<path d="{curves}" fill="#6ba9c7" stroke="#164760" stroke-width=".3" fill-rule="evenodd"><title>{escape(name)}</title></path>'
        )
        x, y, _ = m.bounds.mean(0)
        labels.extend(
            [
                f'<circle cx="{x}" cy="{h - y}" r="{6 * unit}" fill="#16354a"/>',
                f'<text x="{x}" y="{h - y + 3 * unit}" text-anchor="middle" fill="white" font-size="{9 * unit}">{i}</text>',
                f'<text x="{6 * unit}" y="{h + (i * 16 + 3) * unit}" font-size="{11 * unit}">{i}   {escape(name)}</text>',
            ]
        )
    lines.append(
        f'<rect y="{h}" width="{w}" height="{(len(placed) + 1) * 16 * unit}" fill="white"/>'
    )
    path.write_text(
        "\n".join(
            lines
            + ['<g font-family="sans-serif" fill="#16354a">']
            + labels
            + ["</g></svg>"]
        )
    )
