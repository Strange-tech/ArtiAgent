"""Rank local guide layouts by replaying measured escapes on ideal contact sections.

A hit is conditional on materialising the section and keeping it engaged. The
score predicts which counterexamples to replay in C2. It never certifies a CAD
design, an insertion route, friction or complete constraint of the mechanism.
"""

from itertools import combinations

import numpy as np
from scipy.spatial.transform import Rotation

from .mechanism_contract import (
    resolve_mechanisms as resolve_mechanisms,
    suggest_mechanisms as suggest_mechanisms,
)


def transform(path):
    r = Rotation.from_rotvec(np.deg2rad(path["rotation_deg"])).as_matrix()
    return r, np.asarray(path["translation_mm"], float)


def endpoints(site):
    p = np.tile(site["center_local_mm"], (2, 1)).astype(float)
    p[:, 2] = site["axial_interval_mm"]
    return p


def square_lines(site, pose):
    """Maximum outward displacement is max_i(a_i + b_i*h) for half width h.

    At each axial end, project a rotated square onto each fixed transverse
    axis. The support radius is h times the row's transverse L1 norm.
    """
    r, t = pose
    p = endpoints(site)
    a = np.max(np.abs((p @ (r - np.eye(3)).T + t)[:, :2]), axis=0)
    b = np.abs(r[:2, :2]).sum(axis=1) - 1
    return a, b


def keyed_size(site, poses, gap):
    """Partition the one-dimensional size domain at every change of witness coverage."""
    low, high = site["bounds"]["rail_half_width_mm"]
    lines = [square_lines(site, pose) for pose in poses.values()]
    knots = {low, high}
    for a, b in lines:
        for x, y in zip(a, b):
            if abs(y) > 1e-12:
                h = float((gap + 1e-8 - x) / y)
                if low < h < high:
                    knots.add(h)
    cuts = sorted(knots)
    trials = [low, high] + [(x + y) / 2 for x, y in zip(cuts, cuts[1:])]

    def score(h):
        return sum(float(np.max(a + b * h)) > gap + 1e-8 for a, b in lines), -h

    return max(trials, key=score)


def closure(site, family, pose, half_width=None):
    """Gap consumed at either end of a proposed support, in local mm."""
    r, t = pose
    p = endpoints(site)
    if family == "keyed_slide":
        a, b = square_lines(site, pose)
        return max(0.0, float(np.max(a + b * half_width)))
    drift = p @ (r - np.eye(3)).T + t
    radial = float(np.linalg.norm(drift[:, :2], axis=1).max())
    axial = float(np.abs(drift[:, 2]).max())
    if family == "captured_pivot":
        return max(radial, axial)
    if family == "thrust_faces":
        return axial
    return radial


def separate(a, b, gap):
    """Do not count overlapping envelopes as independent supports."""
    z, w = a["axial_interval_mm"], b["axial_interval_mm"]
    if z[1] < w[0] or w[1] < z[0]:
        return True
    if a["kind"] == "pivot":
        return False
    dist = max(
        abs(x - y) for x, y in zip(a["center_local_mm"][:2], b["center_local_mm"][:2])
    )
    return dist > sum(
        s["bounds"]["rail_half_width_mm"][0] + gap + s["bounds"]["wall_mm"]
        for s in (a, b)
    )


def construction(family, sites):
    ends = [s["evidence"].get("open_ends", []) for s in sites]
    if family == "thrust_faces":
        return "Opposed shoulders on an existing guide. Verify radial engagement and access."
    if family == "journal":
        return "Cylindrical bearing. Reuse or add axial capture separately."
    if family == "captured_pivot":
        if all(ends):
            return "Journal with two thrust faces. Investigate headed pins and a keeper from the indicated ends. Check the last closure."
        return "Journal with two thrust faces. Investigate a split housing or compliant trunnions. Axial access is unresolved."
    if family == "keyed_slide":
        return "Captured rectangular slide. Provide engagement through the stroke. Check insertion and any required end stops."
    return "Round linear guide. Check engagement through the stroke, roll restraint and end retention."


def optional_stops(joint, missing, sites):
    """Locate an axial tab and slot only when overtravel was observed."""
    ids = missing.get("limit_overtravel", [])
    if not ids:
        return []
    if joint["type"] != "prismatic":
        return [
            dict(
                kind="angular_stop",
                paths=ids,
                state="location_unresolved",
                condition="Only if physical angle limits are required. Check swept stop faces separately.",
            )
        ]
    q0, q1 = joint["limits"]
    options = []
    for s in sites:
        a, b = s["axial_interval_mm"]
        w = s["bounds"]["wall_mm"]
        # Sliding tab of length w. Keep room for two fixed stop walls of
        # thickness w. Nominal travel ends at contact, not a running gap.
        lo, hi = a + 1.5 * w - q0, b - 1.5 * w - q1
        if lo <= hi:
            z = (lo + hi) / 2
            options.append(
                dict(
                    site=s["id"],
                    tab_length_mm=w,
                    rest_tab_center_z_mm=[lo, hi],
                    example_center_z_mm=z,
                    example_fixed_faces_z_mm=[z + q0 - w / 2, z + q1 + w / 2],
                )
            )
    return [
        dict(
            kind="tab_in_slot",
            paths=ids,
            options=options,
            condition="Only if hard stops are required. Local Z coordinates reserve axial length for a moving tab and two end walls. Contact at limits is intentional. Check transverse attachment, permitted contact, insertion and retention separately.",
        )
    ]


def rank(joint, missing, sites, gap_interval):
    if joint["type"] not in ("revolute", "continuous", "prismatic"):
        return dict(state="unknown", candidates=[], verified=False,
                    reason="Scalar bearing ranking is unavailable for multi-axis motion. See joint_analysis.")
    lo, hi = map(float, gap_interval)
    ids = {p for need in missing.get("needs", []) for p in need["evidence"]}
    poses = {
        p["id"]: transform(p)
        for p in missing.get("paths", [])
        if p["state"] == "clear" and p["id"] in ids
    }
    result = dict(
        state="unknown",
        candidates=[],
        witness_ids=sorted(poses),
        verified=False,
        optional_stops=optional_stops(joint, missing, sites),
        scope=(
            "Each conditional layout assumes engaged guides along the proposed interval, "
            "with symmetric gaps. Endpoint displacement beyond the gap predicts interception "
            "of that specific witness. Equal gap is contact only. Single square slides optimize half-width for witness coverage. Others use the smallest "
            "screened section. A square slide uses its corners, a journal uses axis drift, "
            "thrust faces use axial drift. These ideal constraints preserve the nominal axis "
            "or slide. Material removal, access, engagement, cap geometry, new escape paths, "
            "travel limits and assembly require separate CAD checks. Only screened_gap_mm has a spatial test. Recheck any gap change. No site found is inconclusive."
        ),
    )
    if missing.get("state") != "screened":
        return dict(
            result, reason="Resolve unknown source motion before selecting constraints."
        )
    if not poses:
        return dict(
            result,
            state="no_witness",
            reason="No measured off-target escape to rank against. Inspect unresolved paths, overtravel and required retention.",
        )
    if not sites:
        return dict(
            result,
            reason="No local envelope found. Inspect sections, offset supports or permitted region changes.",
        )
    slide = joint["type"] == "prismatic"
    families = (
        ("round_slide", "keyed_slide")
        if slide
        else ("journal", "thrust_faces", "captured_pivot")
    )

    size = "rail_half_width_mm" if slide else "shaft_radius_mm"
    layouts = [(s,) for s in sites] + [
        pair for pair in combinations(sites, 2) if separate(*pair, lo)
    ]
    rows = []
    for layout in layouts:
        for family in families:
            # Optimize the single square guide. Paired layouts retain the
            # two minimum sizes used in the non-overlap screen.
            widths = {
                s["id"]: keyed_size(s, poses, lo)
                if family == "keyed_slide" and len(layout) == 1
                else s["bounds"][size][0]
                for s in layout
            }
            values = {
                k: max(closure(s, family, p, widths[s["id"]]) for s in layout)
                for k, p in poses.items()
            }
            hit = sorted(k for k, v in values.items() if v > lo + 1e-8)
            if not hit:
                continue
            # Keep envelope and interception bounds separate. A larger gap
            # also changes obstacle guards and needs a fresh envelope test.
            limiting = min(values[k] for k in hit)
            rows.append(
                dict(
                    family=family,
                    sites=[s["id"] for s in layout],
                    implementation=construction(family, layout),
                    evaluated_core_mm=widths,
                    predicted_intercepts=hit,
                    unresolved=sorted(poses.keys() - set(hit)),
                    closure_mm=values,
                    screened_gap_mm=lo,
                    ideal_gap_for_same_hits_mm=dict(
                        min_inclusive=lo,
                        contract_max_inclusive=hi,
                        interception_max_exclusive=limiting,
                    ),
                    engagement_warning=any(
                        s["evidence"].get("min_equal_rail_overlap_mm", 1) <= 0
                        for s in layout
                    ),
                )
            )
    # Prefer coverage, then fewer anchors and fewer imposed constraints,
    # then a wider usable clearance interval. Keep alternatives per family.
    rows.sort(
        key=lambda a: (
            a["engagement_warning"],
            len(a["unresolved"]),
            len(a["sites"]),
            int(a["family"] in ("captured_pivot", "keyed_slide")),
            -min(hi, a["ideal_gap_for_same_hits_mm"]["interception_max_exclusive"]),
            a["sites"],
            a["family"],
        )
    )
    kept = []
    counts = {}
    for row in rows:
        key = (row["family"], len(row["sites"]))
        if counts.get(key, 0) < 2:
            kept.append(row)
            counts[key] = counts.get(key, 0) + 1
    result.update(
        state="conditional" if kept else "unknown",
        candidates=kept,
        layouts_tested=len(layouts) * len(families),
        with_predicted_intercepts=len(rows),
    )
    if not kept:
        result["reason"] = (
            "No tested layout intercepted a measured escape at the allowed minimum gap."
        )
    return result
