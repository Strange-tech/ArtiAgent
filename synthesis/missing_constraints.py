"""Finite, replayable source motions to oppose or preserve before synthesis.

At fraction s the local pose has translation s*t and rotation exp(s*[w]x)
about the joint origin. A blocked path excludes just that path. Counting
blocked probes cannot establish the number of degrees of freedom.
"""

from itertools import combinations, product

import numpy as np

from verification.path_probe import sweep
from verification.solids import SurfaceDistances

from .existing_constraints import probe
from .local_geometry import length

AXES = ("tx", "ty", "tz", "rx", "ry", "rz")
KINDS = (
    "radial_guidance",
    "radial_guidance",
    "axial_retention",
    "tilt_restraint",
    "tilt_restraint",
    "anti_rotation",
)


def _sign(i, value):
    return ("+" if value > 0 else "-") + AXES[i]


def _path(label, role, delta):
    return {
        "id": label,
        "role": role,
        "translation_mm": delta[:3].tolist(),
        "rotation_deg": delta[3:].tolist(),
    }


def _couplings(target, limits, scales, clear):
    """Try signed pairs wherever single-axis evidence is missing.

    Include diagonal translation, simultaneous tilt/translation and helical
    paths. Bound the intended component to requested travel. At most 60 paths.
    """
    for i, j in combinations(range(6), 2):
        for u, v in product((-1, 1), repeat=2):
            delta = np.zeros(6)
            delta[i], delta[j] = u * scales[i], v * scales[j]
            if target in (i, j):
                delta[target] = np.clip(delta[target], *limits)
                if not delta[target]:
                    continue
            if all(k == target or _sign(k, delta[k]) in clear for k in (i, j)):
                continue
            yield delta


def _needs(paths, target):
    needs = {}
    for p in paths:
        if p["state"] != "clear" or p["role"] != "off_target":
            continue
        delta = p["translation_mm"] + p["rotation_deg"]
        indices = [i for i, value in enumerate(delta) if value and i != target]
        signs = [_sign(i, delta[i]) for i in indices]
        kinds = sorted({KINDS[i] for i in indices})
        # A free diagonal through a slot does not imply free motion along
        # either coordinate alone. Keep its exact direction pair together.
        if p["id"].startswith("mix"):
            key = tuple(signs)
            kind = "coupled_restraint"
        else:
            key = kind = kinds[0]
        row = needs.setdefault(
            key,
            {"kind": kind, "directions": [], "evidence": [], "candidate_kinds": kinds},
        )
        row["directions"] = sorted(set(row["directions"] + signs))
        row["evidence"].append(p["id"])
    return list(needs.values())


def identify(data, *, translation_mm=1.0, rotation_deg=3.0):
    """Probe amplitudes describe observations, never automatic design tolerances."""
    shift = length(translation_mm, "translation_mm")
    turn = length(rotation_deg, "rotation_deg")
    if turn > 180:
        raise ValueError("Use rotation_deg <= 180 for a local probe")
    result = dict(
        **data.metadata(),
        state="unknown",
        needs=[],
        paths=[],
        target_obstructions=[],
        untested_or_unknown=[],
        limit_overtravel=[],
        probe_scale={"translation_mm": shift, "rotation_deg": turn},
        scope=(
            "Paths start at rest. At fraction s use translation s*t and "
            "the exponential of s times the rotation vector in degrees, "
            "both in the joint frame. Other joints stay fixed. Needs are "
            "observed departures at probe scale, conditional on acceptable play. "
            "Oppose a coupled path as a whole. Its individual components may "
            "be blocked. A blocked path excludes only that path. Overtravel "
            "matters if a physical stop is required. Unknowns, other poses, "
            "unsampled paths, deformation and loads need C2 or tests."
        ),
    )
    kind = data.joint["type"]
    if kind not in ("prismatic", "revolute", "continuous"):
        return dict(result, reason="Expected a prismatic, revolute or continuous joint")
    target = 2 if kind == "prismatic" else 5
    if kind == "continuous":
        limits = np.array([-180.0, 180.0])  # Together these span a full revolution.
    else:
        limits = np.asarray(data.joint.get("limits"), dtype=float)
        if (
            limits.shape != (2,)
            or not np.isfinite(limits).all()
            or not limits[0] <= 0 <= limits[1]
        ):
            return dict(result, reason="Need ordered finite limits containing rest")
        if target == 5:
            limits = np.degrees(limits)
    result.update(
        target_axis=AXES[target],
        target_interval=limits.tolist(),
        target_unit="mm" if target == 2 else "deg",
        continuous=kind == "continuous",
    )
    base = probe(data, translation_mm=shift, rotation_deg=turn)
    for key in ("moving", "stationary", "rest_intersections"):
        if key in base:
            result[key] = base[key]
    if base["state"] != "probed":
        return dict(result, reason=base["reason"])

    paths = result["paths"]
    scales = np.array([shift] * 3 + [turn] * 3)
    clear = set()
    for p in base["probes"]:
        i = AXES.index(p["kind"][0] + p["axis"])
        label = _sign(i, p["amount"])
        delta = np.eye(6)[i] * p["amount"]
        row = _path(label, p["role"], delta)
        row["state"] = p["state"]
        if "witness" in p:
            w = p["witness"]
            row["witness"] = dict(w, fraction=w["amount"] / p["amount"])
        if "unresolved_pairs" in p:
            row["unresolved_pairs"] = p["unresolved_pairs"]
        paths.append(row)
        if p["state"] == "clear":
            clear.add(label)

    pairs = list(product(base["moving"], base["stationary"]))
    distances = SurfaceDistances()
    for sign, limit in zip((-1, 1), limits):
        suffix = _sign(target, sign)
        if limit:
            row = _path("travel" + suffix, "requested", np.eye(6)[target] * limit)
            paths.append(sweep(data.bodies, pairs, distances, row, budget=256))
        if kind != "continuous" and limit:
            # At a zero endpoint the signed local probe already covers this.
            over = limit + sign * scales[target]
            row = _path(
                "beyond" + suffix, "extends_beyond_limits", np.eye(6)[target] * over
            )
            paths.append(sweep(data.bodies, pairs, distances, row, budget=256))

    for delta in _couplings(target, limits, scales, clear):
        label = "mix" + "".join(_sign(i, d) for i, d in enumerate(delta) if d)
        paths.append(
            sweep(
                data.bodies,
                pairs,
                distances,
                _path(label, "off_target", delta),
                budget=64,
            )
        )

    for p in paths:
        if p["state"] == "unknown":
            result["untested_or_unknown"].append(p["id"])
        elif p["role"] == "extends_beyond_limits" and p["state"] == "clear":
            result["limit_overtravel"].append(p["id"])
        elif p["state"] == "blocked" and p["role"] != "off_target":
            # A probe aiming beyond the limit may still hit inside requested travel.
            amount = (p["translation_mm"] + p["rotation_deg"])[target]
            q = p["witness"]["fraction"] * amount
            if limits[0] - 1e-9 <= q <= limits[1] + 1e-9:
                result["target_obstructions"].append(p["id"])
    result.update(state="screened", needs=_needs(paths, target))
    return result
