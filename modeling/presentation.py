"""Orthographic stills of the final parts, in the same order as the assembly plan."""

import numpy as np
from PIL import Image, ImageColor, ImageDraw


COLORS = (
    "#245570", "#1A998A", "#EEA53D", "#485C83", "#4F80AA", "#DB7463",
    "#4F80AA", "#DB7463", "#568CB8", "#E48B75", "#568CB8", "#E48B75",
)


def _separate(bounds):
    """Preserve the layout where possible and separate overlapping screen rectangles."""
    rest = bounds.mean(axis=1)
    size = bounds[:, 1] - bounds[:, 0]
    gap = np.max(size) * 0.085
    # Keep modest spacing for parts already far apart. Compact stacks need
    # more horizontal room for arms, pins and other overlapping hardware.
    extent = np.maximum(np.ptp(rest, axis=0), gap)
    spread = np.clip(np.max(size) * 2 / extent, 1.2, [6.3, 2.8])
    centers = (rest - rest.mean(axis=0)) * spread + rest.mean(axis=0)
    # Place the large parts first. For each overlap consider all four ways
    # to clear it and keep the nearest available spot in the projection.
    placed = []
    for i in np.argsort(-size.prod(axis=1), kind="stable"):
        if placed:
            delta = (size[placed] + size[i]) * .5 + gap
            others = centers[placed]
            lo, hi = others - delta, others + delta
            grid = np.vstack((centers[i], lo, hi))
            points = np.stack(np.meshgrid(grid[:, 0], grid[:, 1]), axis=-1).reshape(-1, 2)
            inside = ((lo < points[:, None, :]) & (points[:, None, :] < hi)).all(axis=2)
            free = points[~inside.any(axis=1)]
            centers[i] = free[np.argmin(np.linalg.norm(free - centers[i], axis=1))]
        placed.append(i)
    return centers - rest


def still(meshes, output, *, exploded=False):
    """Project in assembly coordinates. Offsets are display-only, never assembly instructions."""
    from verification.views import project

    forward = np.array([.82, -1., .60])
    forward /= np.linalg.norm(forward)
    right = np.cross([0, 0, 1], forward)
    right /= np.linalg.norm(right)
    basis = np.column_stack((right, np.cross(forward, right), forward))
    parts = list(meshes.values())
    bounds = []
    for mesh in parts:
        xy = mesh.vertices @ basis[:, :2]
        bounds.append([xy.min(axis=0), xy.max(axis=0)])
    bounds = np.array(bounds)
    offsets = _separate(bounds) if exploded else np.zeros((len(parts), 2))
    shifted = bounds + offsets[:, None, :]
    low, high = shifted[:, 0].min(axis=0), shifted[:, 1].max(axis=0)
    center = (low + high) / 2
    scale = 3000 / max(high - low)
    size = tuple(int(round(v / 2)) * 2 for v in ((high - low) * scale + 310))
    canvas = Image.new("RGB", size, "white")

    def screen(q):
        return (q - center) * [scale, -scale] + np.array(size) / 2

    if exploded:
        draw = ImageDraw.Draw(canvas)
        for start, end in zip(screen(bounds.mean(axis=1)), screen(shifted.mean(axis=1))):
            length = np.linalg.norm(end - start)
            for dist in np.arange(0., length, 22.):
                segment = start + np.array([[dist], [min(dist + 12, length)]]) * (end - start) / length
                draw.line(segment.ravel().tolist(), fill="#A8B9C5", width=3)

    items = []
    for i, (mesh, offset) in enumerate(zip(parts, offsets)):
        if exploded:
            mesh = mesh.copy().apply_translation(basis[:, :2] @ offset)
        items.append((mesh, ImageColor.getrgb(COLORS[i % len(COLORS)])))

    def transform(vertices):
        coords = vertices @ basis
        coords[:, :2] = screen(coords[:, :2])
        return coords

    project(canvas, items, transform)
    canvas.resize(tuple(v // 2 for v in size), Image.Resampling.LANCZOS).save(output)
