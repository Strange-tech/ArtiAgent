"""Operational evidence. Uniform gravity translates an initially stationary free
body without rotating it up to first contact. A blocked ray says nothing beyond it.
"""

import math

import numpy as np

from .coverage import ZERO, PairPaths
from .paths import Exhausted, edge, vec
from .retention import projected


def profile(raw):
    if raw is None:
        return {}
    if not isinstance(raw, dict) or set(raw) - {"gravity_m_s2", "hold_s", "cycle"}:
        raise ValueError(
            "Only gravity_m_s2, hold_s and cycle are allowed. No direct connector inputs."
        )
    gs = raw.get("gravity_m_s2", [])
    hold = float(raw.get("hold_s", 0))
    if not isinstance(gs, list) or not 1 <= len(gs) <= 12 or not 0 <= hold <= 3600:
        raise ValueError("Specify 1..12 accelerations and a finite dwell duration")
    gs = [vec(g).tolist() for g in gs]
    if any(np.linalg.norm(g) > 100 for g in gs):
        raise ValueError("Excessive acceleration")
    result = dict(gravity_m_s2=gs, hold_s=hold)
    if "cycle" in raw:
        c = dict(
            period_s=2.5,
            cycles=1,
            dt_s=0.001,
            grid_mm=0.15,
            friction=0.3,
            density_kg_m3=1240.0,
            samples=600,
            paired_control=False,
        )
        user = raw["cycle"]
        if not isinstance(user, dict) or set(user) - set(c):
            raise ValueError("Unsupported cycle input")
        c.update(user)
        if not (
            type(c["paired_control"]) is bool
            and type(c["cycles"]) is int
            and 1 <= c["cycles"] <= 1000
            and type(c["samples"]) is int
            and 100 <= c["samples"] <= 8000
            and 0.05 <= c["period_s"] <= 100
            and 0.00005 <= c["dt_s"] <= 0.002
            and 0.04 <= c["grid_mm"] <= 1
            and 0 < c["friction"] <= 2
            and 0 < c["density_kg_m3"] <= 30000
            and (c["cycles"] + 1) * c["period_s"] / c["dt_s"] <= 500000
        ):
            raise ValueError("Invalid cyclic scenario or excessive step count")
        result["cycle"] = c
    return result


def gravity_trial(meshes, part, p, z, spec, g, hold, budget):
    a = 1000 * np.linalg.norm(g)
    out = dict(
        status="unknown",
        operation="held_at_rest",
        gravity_m_s2=g,
        hold_s=hold,
        actuated_parts=[],
        initial_velocity="zero",
    )
    if not a or not hold:
        return dict(out, reason="no_fall_interval")
    d = np.asarray(g) * 1000 / a
    axial = float(d @ z)
    far = (
        max(projected(m, p, d)[1] for n, m in meshes.items() if n != part)
        - projected(meshes[part], p, d)[0]
    )
    events = [(max(0.0, far), "complete_separation")]
    if "max_withdrawal_mm" in spec and axial > 0:
        events.append((spec["max_withdrawal_mm"] / axial, "withdrawal"))
    if "capture" in spec:
        events.append((spec["capture"]["max_drift_mm"], "capture_drift"))
    if "bands_mm" in spec and abs(axial) > 1e-12:
        b, c = spec["bands_mm"]
        margin = (c[1] - b[0] if axial > 0 else b[1] - c[0]) - spec["min_overlap_mm"]
        events.append((margin / abs(axial), "axial_engagement"))
    limit, loss = min(events)
    available = 0.5 * a * hold**2
    if available <= limit:
        return dict(out, reason="insufficient_free_fall_time")
    distance = min(available, limit + 1e-4)
    step = edge(ZERO, d * distance)
    checker = PairPaths(meshes, [part], p, budget)
    if checker.scene.issues:
        return dict(out, reason="invalid_rest")
    # Strict positive clearance excludes support, impacts and friction along the path.
    try:
        proof = checker.check(np.eye(4), step, margin=1e-7)
    except Exhausted:
        return dict(out, reason="distance_budget")
    out.update(check=proof, distance_queries=checker.calls)
    if proof["status"] != "clear":
        return dict(out, reason="contact_or_unresolved_before_loss")
    return dict(
        out,
        status="fail",
        loss=loss,
        path=[step],
        origin_mm=p.tolist(),
        first_boundary_mm=limit,
        elapsed_s=math.sqrt(2 * distance / a),
        observed_withdrawal_mm=distance * axial,
        assumptions="Uniform gravity from rest, other parts stationary, no initial preload or adhesion.",
    )
