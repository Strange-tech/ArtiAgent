"""Dimension cylindrical fits and estimate two-guide bearing spans."""

import math
from math import isfinite


def stock_allowance(fixed_plan):
    """Size guides and stops. Older contracts can supply a different allowance."""
    value = fixed_plan.get("min_wall_mm", 1.0)
    if type(value) not in (float, int) or not isfinite(value) or value <= 0:
        raise ValueError("Expected a positive finite design allowance")
    return float(value)


def journal_fit(shaft_mm, gap_mm, shaft_error_mm, bore_error_mm, max_bore_mm=None):
    """Maximize the worst-case margin to either radial gap limit.

    Error intervals are signed actual-minus-nominal diameters. The optional
    envelope limits the actual bore diameter. Assumes concentric rigid cylinders.
    """
    low, high = map(float, gap_mm)
    s0, s1 = map(float, shaft_error_mm)
    b0, b1 = map(float, bore_error_mm)
    shaft = float(shaft_mm)
    if not all(map(isfinite, (low, high, s0, s1, b0, b1, shaft))) or not (
        0 <= low <= high and s0 <= s1 and b0 <= b1 and shaft > 0 and shaft + s0 > 0
    ):
        raise ValueError(
            "Expected ordered finite intervals, a positive shaft and nonnegative radial gap"
        )
    minimum = shaft + s1 + 2 * low - b0
    maximum = shaft + s0 + 2 * high - b1
    upper = maximum
    if max_bore_mm is not None:
        cap = float(max_bore_mm)
        if not isfinite(cap) or cap <= 0:
            raise ValueError("max_bore_mm must be finite and positive")
        upper = min(maximum, cap - b1)
    result = dict(
        scope="Concentric cylindrical fit only",
        minimum_nominal_mm=minimum,
        maximum_nominal_mm=upper,
    )
    if upper < minimum - 1e-10 or upper <= 0:
        return dict(result, feasible=False)
    bore = min((minimum + maximum) / 2, upper)
    if bore <= 0:
        bore = upper / 2
    gaps = [(bore + b0 - shaft - s1) / 2, (bore + b1 - shaft - s0) / 2]
    return dict(
        result,
        feasible=True,
        bore_mm=bore,
        radial_gap_bounds_mm=gaps,
        minimum_margin_mm=min(gaps[0] - low, high - gaps[1]),
    )


def bearing(spans_mm, radial_gaps_mm, error_mm, min_gap_mm, landmark_mm, tolerance_mm):
    """Two parallel guide planes constrain lateral centerline displacement to disks."""
    if not all(
        math.isfinite(v) and v >= 0
        for v in [error_mm, min_gap_mm, landmark_mm, tolerance_mm]
    ):
        raise ValueError("Nonnegative finite dimensions required")
    rows = []
    for span in spans_mm:
        for gap in radial_gaps_mm:
            if not (0 < span < math.inf and 0 <= gap < math.inf):
                raise ValueError("Invalid span or radial gap")
            if gap - error_mm < min_gap_mm:
                continue
            # Linear interpolation/extrapolation of the two bounded offsets.
            high = gap + error_mm
            bound = high * max(1.0, 2 * landmark_mm / span)
            rows.append(
                dict(
                    span_mm=span,
                    radial_gap_mm=gap,
                    minimum_gap_mm=gap - error_mm,
                    transverse_bound_mm=bound,
                    tilt_deg=math.degrees(math.atan2(2 * high, span)),
                    meets_target=bound <= tolerance_mm,
                )
            )
    rows.sort(
        key=lambda r: (not r["meets_target"], r["transverse_bound_mm"], r["span_mm"])
    )
    return dict(
        best=rows[0] if rows else None,
        candidates=rows,
        scope="Ideal straight centerline at axial distance from midplane. Both guides stay engaged. No axial, mesh, load or retention guarantee.",
    )
