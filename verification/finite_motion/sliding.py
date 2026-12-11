"""Contact-inclusive translation using exact boxes or conservative enclosures."""

from fractions import Fraction

import numpy as np


def box_bounds(mesh):
    # A closed convex mesh with just the eight corners fills the box exactly.
    if len(mesh.vertices) != 8 or not mesh.is_volume or not mesh.is_convex:
        return None
    lo, hi = mesh.bounds
    if (
        not np.all((mesh.vertices == lo) | (mesh.vertices == hi))
        or len(np.unique(mesh.vertices, axis=0)) != 8
    ):
        return None
    if not np.all(np.any(np.ptp(mesh.triangles, axis=1) == 0, axis=1)):
        return None
    return mesh.bounds.tolist()


def boxes(mesh):
    if "source_boxes_mm" in mesh.metadata:
        return mesh.metadata["source_boxes_mm"]
    one = box_bounds(mesh)
    return [one] if one else None


def exact(v):
    return tuple(Fraction(float(x)) for x in v)


def slide(scene, start, step, *, independent=False):
    """Search uses swept boxes. Replay intersects open penetration time intervals."""
    if (
        not scene.boxes
        or np.any(step["rotvec_rad"])
        or not np.array_equal(start[:3, :3], np.eye(3))
    ):
        return None
    offset = exact(start[:3, 3])
    shift = exact(step["shift_mm"])
    pairs = 0
    for a in scene.moving:
        for b in scene.fixed:
            for lo, hi in scene.boxes[a]:
                for low, high in scene.boxes[b]:
                    pairs += 1
                    separated = False
                    enter, leave = Fraction(0), Fraction(1)
                    for i, d in enumerate(shift):
                        # Open interior overlap iff left < d*t < right.
                        left = low[i] - hi[i] - offset[i]
                        right = high[i] - lo[i] - offset[i]
                        if independent and d:
                            t0, t1 = sorted((left / d, right / d))
                            enter, leave = max(enter, t0), min(leave, t1)
                            separated = enter >= leave
                        else:
                            separated = max(0, d) <= left or min(0, d) >= right
                        if separated:
                            break
                    if not separated:
                        definite = independent and not (scene.enclosed & {a, b})
                        return dict(
                            status="blocked" if definite else "unknown",
                            reason="box_interior_overlap"
                            if definite
                            else "swept_boxes_overlap",
                            parts=[a, b],
                            box_pairs=pairs,
                        )
    return dict(
        status="clear",
        method="open_slab_replay" if independent else "separated_swept_boxes",
        box_pairs=pairs,
        enclosures=sorted(scene.enclosed),
        gap_lower_mm=0.0,
        contact_allowed=True,
    )
