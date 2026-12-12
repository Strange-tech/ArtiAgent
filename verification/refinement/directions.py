"""Witness-conditioned opportunities for contact. Never treats empty space as a stop."""

import numpy as np

from verification.finite_motion.locality import corners, displacement
from verification.finite_motion.paths import transform


def extend(box, seed, cap, increments):
    if not isinstance(increments, dict) or not increments:
        raise ValueError("Supply positive face increments, e.g. {'+x':20,'-z':12}")
    new = np.array(box, float)
    for face, amount in increments.items():
        if (
            face not in ("-x", "+x", "-y", "+y", "-z", "+z")
            or type(amount) not in (int, float)
            or not 0 < amount <= 2 * cap
        ):
            raise ValueError("Invalid face or extent")
        i, k = int(face[0] == "+"), "xyz".index(face[1])
        new[i, k] += (2 * i - 1) * amount
    if np.any(new[0] < seed[0] - cap) or np.any(new[1] > seed[1] + cap):
        raise ValueError("Expansion exceeds frozen face cap")
    return new


def options(box, seed, cap, pivot, axis, evidence):
    if evidence.get("status") != "conditionally_infeasible":
        return []
    box, seed = np.asarray(box, float), np.asarray(seed, float)
    path = evidence["path"]
    pose = np.eye(4)
    for step in path:
        pose = transform(pose, pivot, step)
    rows = []
    for i, sign in enumerate([-1, 1]):
        for k in range(3):
            available = cap + sign * (seed[i, k] - box[i, k])
            if available <= 0:
                continue
            face = ("-" if i == 0 else "+") + "xyz"[k]

            def moved(v):
                b = box.copy()
                b[i, k] += sign * v
                return b

            # Only a necessary displacement opportunity. The whole path
            # enclosure includes its curved edges and is monotone for nested boxes.
            if displacement(moved(available), pivot, path) < evidence["gap_mm"]:
                continue
            lo, hi = 0.0, available
            for _ in range(18):
                mid = (lo + hi) / 2
                if displacement(moved(mid), pivot, path) < evidence["gap_mm"]:
                    lo = mid
                else:
                    hi = mid
            b = moved(min(available, max(hi, 0.25 * np.ptp(box[:, k]))))
            pts = corners(b)
            pts = pts[pts[:, k] == b[i, k]]
            delta = pts @ pose[:3, :3].T + pose[:3, 3] - pts
            n = np.linalg.norm(delta, axis=1)
            j = int(n.argmax())
            axial = abs(axis[k])
            family = (
                "spaced bearing lands or recessed sleeve"
                if axial > 0.85
                else "opposed thrust faces or remote arc guide"
                if axial < 0.25
                else "oblique support or combined radial and axial restraint"
            )
            rows.append(
                dict(
                    face=face,
                    available_mm=float(available),
                    below_this_extra_still_excluded_mm=float(lo),
                    example_extra_mm=float(abs(b[i, k] - box[i, k])),
                    opportunity_point_mm=pts[j].tolist(),
                    endpoint_shift_mm=delta[j].tolist(),
                    candidate_family=family,
                )
            )
    return rows
