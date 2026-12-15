"""Matched, unannotated studio views of two complete C2 assemblies."""

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import gaussian_filter

from ..finite_motion.paths import vec
from ..finite_motion.search import group
from ..solids import unit
from .stop_patch import pose


_SIZE = 352
_SS = 2
_GAP = 16


def _camera(direction, center, width):
    normal = unit(direction)
    vertical = [0, 0, 1] if abs(normal[2]) < .98 else [0, 1, 0]
    right = unit(np.cross(vertical, normal))
    return dict(center_mm=center.tolist(), toward_viewer=normal.tolist(),
                up=np.cross(normal, right).tolist(), width_mm=float(width))


def _basis(camera):
    n, up = camera["toward_viewer"], camera["up"]
    return np.array([np.cross(up, n), -np.asarray(up), n])


def _raster(vertices, faces, depth, tone):
    """Vectorized triangle depth test, with bounded batches of candidate pixels."""
    size = _SIZE * _SS
    tri = vertices[faces]
    lo = np.ceil(tri[:, :, :2].min(1)).clip(0, size).astype(int)
    hi = np.floor(tri[:, :, :2].max(1)).clip(-1, size-1).astype(int)
    normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    # Screen Y points down. Outward faces toward the viewer wind clockwise.
    keep = (hi >= lo).all(axis=1) & (normals[:, 2] < -1.e-10)
    if not keep.any():
        return
    a, b, c = tri[keep].transpose(1, 0, 2)
    u, v = b-a, c-a
    det = normals[keep, 2]
    n = -normals[keep] / np.linalg.norm(normals[keep], axis=1, keepdims=True)
    diffuse = np.maximum(0., n @ unit([-.5, -.85, .7]))
    sheen = np.maximum(0., n @ unit([-.3, -.4, .85])) ** 18
    light = 142 + 65*diffuse + 24*sheen - 21*n[:, 1] + 9*n[:, 2]
    start = lo[keep]
    extent = hi[keep] - start + 1
    counts = np.prod(extent, axis=1)
    offsets = np.r_[0, counts.cumsum()]
    for base in range(0, int(offsets[-1]), 160000):
        pixels = np.arange(base, min(offsets[-1], base + 160000))
        i = np.searchsorted(offsets, pixels, side="right") - 1
        dy, dx = np.divmod(pixels-offsets[i], extent[i, 0])
        x, y = start[i, 0]+dx, start[i, 1]+dy
        dx, dy = x-a[i, 0], y-a[i, 1]
        r = (dx*v[i, 1]-dy*v[i, 0])/det[i]
        s = (dy*u[i, 0]-dx*u[i, 1])/det[i]
        hit = (r >= -1.e-9) & (s >= -1.e-9) & (r+s <= 1+1.e-9)
        z = (a[i, 2] + r*u[i, 2] + s*v[i, 2])[hit]
        index = (y*size+x)[hit]
        np.maximum.at(depth, index, z)
        visible = depth[index] == z
        tone[index[visible]] = light[i[hit][visible]]


def _panel(scene, camera, moving=(), transform=None):
    size = _SIZE * _SS
    depth = np.full(size*size, -np.inf)
    tone = np.full(size*size, 255.)
    view = _basis(camera)
    for part, mesh in scene[0].items():
        v = np.asarray(mesh.vertices)
        if part in moving:
            v = v @ transform[:3, :3].T + transform[:3, 3]
        p = (v - camera["center_mm"]) @ view.T * (size / camera["width_mm"])
        p[:, :2] += (size-1)*.5
        _raster(p, mesh.faces, depth, tone)
    # Soft contact shading based on the visible depth field.
    depth = depth.reshape(size, size)
    tone = tone.reshape(size, size)
    obj = np.isfinite(depth)
    depth[~obj] = depth[obj].min(initial=0.) - size
    for sigma in (2, 9):
        blur = gaussian_filter(depth, sigma)
        tone[obj] -= 21*np.clip((blur[obj]-depth[obj])/sigma, 0., 1.)
    gray = Image.fromarray(tone.clip(0, 255).astype('uint8'))
    return gray.resize((_SIZE, _SIZE), Image.Resampling.LANCZOS)


def render_pair(first, second, joint, destination):
    """Top A, bottom B. Fit shared cameras to both designs, never to one row."""
    pair = first, second
    j = next((j for j in first[2]["joints"] if j["name"] == joint), None)
    if j is None or first[2]["joints"] != second[2]["joints"]:
        raise ValueError("Require the same named source joint in both assemblies")
    for meshes, plan, _ in pair:
        if not meshes or meshes.keys() != plan["parts"].keys():
            raise ValueError("Complete assemblies required")
    p = vec(j["origin_mm"])
    bounds = np.vstack([m.bounds for meshes, _, _ in pair for m in meshes.values()])
    low, high = bounds.min(axis=0), bounds.max(axis=0)
    center = (low+high)/2
    axis = unit(j["axis"]) if j["type"] != "fixed" else np.array([0., -1., 0.])
    # Prefer the exposed end of the pivot; make the profile perpendicular to it.
    if np.dot(p-center, axis) < 0:
        axis = -axis
    up = [0, 0, 1] if abs(axis[2]) < .95 else [0, 1, 0]
    side = unit(np.cross(up, axis))
    top = unit(np.cross(axis, side))
    overview = _camera([.52, -1., .32], center, 1)
    frame = _basis(overview)
    span = (high-low).max()
    if not np.isfinite(span) or span <= 0:
        raise ValueError("Invalid assembly bounds")
    # Project the full shared world bounding box with a margin on every edge.
    overview["width_mm"] = float(np.max(np.abs(frame[:2]) @ (high-low)) * 1.08)
    width = .46*span
    cameras = dict(assembly=overview, joint=_camera(axis + .84*side + .26*top, p, width),
                   side=_camera(side+.03*top, p, width))
    poses = {k: dict(joint=joint, pose="rest") for k in cameras}
    omitted = None
    limits = None
    if j["type"] in ("revolute", "prismatic") and j.get("limits") is not None:
        limits = np.asarray(j["limits"], float)
        if limits.shape != (2,) or not np.isfinite(limits).all() or limits[1] < limits[0]:
            raise ValueError("Invalid joint limits")
    if limits is not None and limits[1] > limits[0]:
        q = float(max(limits, key=abs))
        matrix = pose(j, q)
        shift = matrix[:3, :3] @ p + matrix[:3, 3] - p
        cameras["endpoint"] = _camera(axis+side-.12*top, p+shift/2,
                                       width+np.linalg.norm(shift))
        poses["endpoint"] = dict(joint=joint, pose="prescribed", position=q,
                                 unit="mm" if j["type"] == "prismatic" else "rad",
                                 child_subtree_matrix=matrix.tolist())
    else:
        omitted = "No single bounded rotation or translation endpoint"
    sheet = Image.new("L", (50+(_SIZE+_GAP)*len(cameras), 48+(_SIZE+_GAP)*2), 255)
    draw = ImageDraw.Draw(sheet)
    font = ImageFont.load_default(size=22)
    for i, (name, camera) in enumerate(cameras.items()):
        x = 50 + i*(_SIZE+_GAP)
        draw.text((x+_SIZE/2, 24), name, fill=60, font=font, anchor="mm")
        for row, scene in enumerate(pair):
            y = 48 + row*(_SIZE+_GAP)
            if i == 0:
                draw.text((25, y+_SIZE/2), "AB"[row], fill=40, font=font, anchor="mm")
            args = (group(scene[1], scene[2], j, None), matrix) if name == "endpoint" else ()
            sheet.paste(_panel(scene, camera, *args), (x, y))
    sheet.save(destination, format="PNG")
    return dict(views=list(cameras), cameras=cameras, poses=poses, endpoint_omitted=omitted)
