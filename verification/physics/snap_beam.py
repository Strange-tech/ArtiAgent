"""Quasistatic, planar cantilever model for a single slotted snap arm.

Linear rotation elements approximate the inextensible elastica. The strain
energy is EI/2 times the integral of squared curvature. The displacement is
geometrically nonlinear even with linear, perfectly reversible elasticity.
Stations are *material* arc lengths. The host supplies contact bounds, so
these reactions alone are neither interface normal forces on a sloping
surface nor the operator's insertion force.
"""

import math

import numpy as np
from scipy.optimize import minimize, nnls


_SCOPE = (
    "One prismatic, clamped, planar elastic arm with prescribed unilateral "
    "transverse obstacles at material stations. No friction, yield, permanent "
    "set, fatigue, layer separation, shell coupling or stress concentration."
)


def _integrate(angles, spans, fractions):
    """Integrate tangent from the clamp to each station and differentiate y.

    angles holds the rotation increment across each full element. Each row
    of spans clips the elements to one station. A partial element is a
    circular arc, whose chord has direction 'mid' and length span*sinc(half).
    """
    half = 0.5 * fractions * angles
    mid = (np.cumsum(angles) - angles) + half
    sinc = np.sinc(half / np.pi)
    x = spans * sinc * np.cos(mid)
    y = spans * sinc * np.sin(mid)
    # Increment j rotates every downstream chord, plus part of chord j.
    dsinc = np.divide(np.cos(half) - sinc, half, out=-half / 3, where=abs(half) > 1e-5)
    own = 0.5 * fractions * (x + spans * np.sin(mid) * dsinc)
    jac = np.cumsum(x[:, ::-1], axis=1)[:, ::-1] - x + own
    return x.sum(axis=1), y.sum(axis=1), jac


def _equilibrium(s, minimum, elements):
    """All lengths in this solve are scaled by L. Return transverse KKT forces."""
    # Scaled rotation increments keep both large and tiny strokes well-conditioned.
    scale = np.max(minimum / s)
    fraction = np.clip(s[:, None] * elements - np.arange(elements), 0., 1.)
    spans = fraction / elements
    cache = None

    def obstacle(q):
        nonlocal cache
        if cache is None or not np.array_equal(q, cache[0]):
            x, y, jac = _integrate(q * scale, spans, fraction)
            cache = q.copy(), (y - minimum) / (s * scale), jac / s[:, None], x, y
        return cache

    result = minimize(
        lambda q: 0.5 * (q @ q), np.zeros(elements), jac=lambda q: q,
        constraints=dict(type="ineq", fun=lambda q: obstacle(q)[1],
                         jac=lambda q: obstacle(q)[2]),
        method="SLSQP", options={"ftol": 1e-12, "maxiter": 80},
    )
    # SLSQP exit 8 also occurs when the search direction reaches roundoff
    # near a solution. Require independent feasibility, complementarity and
    # stationarity checks for that exit just as for its normal success exit.
    if not result.success and result.status != 8:
        raise ValueError("Beam equilibrium unresolved: " + result.message)
    q, gap, jac, x, y = obstacle(result.x)
    angles = q * scale
    # On this branch y is concave in the nodal angles. Feasibility and
    # non-negative complementary multipliers certify discrete equilibrium.
    theta = np.cumsum(angles)
    if (not np.isfinite(theta).all() or theta.min() < -1e-9
            or theta.max() >= math.pi/2 or gap.min() < -5e-8):
        raise ValueError("Contact or rotation outside the resolved cantilever branch")
    active = gap < 1e-8
    if not active.any():
        raise ValueError("No active constraint at a loaded equilibrium")
    multipliers, error = nnls(jac[active].T, q)
    relative_error = float(error / np.linalg.norm(q))
    if not math.isfinite(relative_error) or relative_error > 1e-5:
        raise ValueError("Unresolved force balance in beam contact")
    # Differentiate EI/(2h) * sum(angle**2) wrt the prescribed stroke.
    forces = np.zeros_like(s)
    forces[active] = elements * scale * multipliers / s[active]
    return angles, x, y, forces, relative_error


def solve_beam(length_mm, thickness_mm, width_mm, young_mpa, constraints, *, elements=12):
    """Minimize bending energy with y(s) >= outward_min_mm at each (s, bound).

    s is measured along the initially straight centerline, from a fixed root.
    The nodes have columns [rest arc length, axial position, outward position]
    in mm. reaction_n sums the nonnegative transverse reactions for ONE arm.
    peak_strain estimates the root outer-fiber strain from moment equilibrium.
    An unloaded straight arm follows from the assumed material law.
    """
    try:
        length, thickness, width, young = map(
            float, (length_mm, thickness_mm, width_mm, young_mpa)
        )
        if not all(math.isfinite(v) and v > 0 for v in (length, thickness, width, young)):
            raise ValueError("Beam dimensions and Young's modulus must be finite and positive")
        if type(elements) is not int or not 2 <= elements <= 256:
            raise ValueError("Expected 2 through 256 beam elements")
        stiffness = young * width * thickness**3 / 12
        if not math.isfinite(stiffness) or stiffness <= 0:
            raise ValueError("Invalid bending rigidity")
        bounds = {}
        for station, delta in constraints:
            station, delta = float(station), float(delta)
            if not math.isfinite(station) or not math.isfinite(delta):
                raise ValueError("Nonfinite contact station or stroke")
            if not 0 < station <= length * (1 + 1e-12):
                raise ValueError("Contact station must lie on the free span (0,L]")
            station = min(station, length)
            if delta >= station:
                raise ValueError("Required deflection reaches or exceeds the available arc length")
            if delta > 0:
                bounds[station] = max(delta, bounds.get(station, 0.))

        contacts = []
        angles = np.zeros(elements)
        root_moment = residual = 0.
        if bounds:
            stations, minimum = np.array(sorted(bounds.items())).T / length
            angles, x, y, forces, residual = _equilibrium(stations, minimum, elements)
            forces *= stiffness / length**2
            root_moment = float((x * length) @ forces)
            contacts = [
                dict(s_mm=float(s * length), force_n=float(f), outward_mm=float(d * length),
                     axial_mm=float(a * length))
                for s, f, d, a in zip(stations, forces, y, x) if f > 0.
            ]

        ds = length / elements
        half = angles / 2
        mid = np.cumsum(angles) - half
        chords = ds * np.sinc(half / np.pi)
        nodes = np.column_stack((
            np.linspace(0, length, elements + 1),
            np.r_[0., np.cumsum(chords * np.cos(mid))],
            np.r_[0., np.cumsum(chords * np.sin(mid))],
        ))
        result = dict(
            status="solved", scope=_SCOPE, elements=elements, nodes=nodes.tolist(),
            energy_nmm=float(stiffness / (2 * ds) * (angles @ angles)),
            peak_strain=root_moment * thickness / (2 * stiffness),
            reaction_n=sum((c["force_n"] for c in contacts), 0.),
            contacts=contacts, balance_relative_error=residual,
        )
        if not np.isfinite(nodes).all() or not all(
            math.isfinite(result[k]) for k in ("energy_nmm", "peak_strain", "reaction_n")
        ):
            raise ValueError("Nonfinite beam response")
        return result
    except (ArithmeticError, ValueError, TypeError, RuntimeError, np.linalg.LinAlgError) as exc:
        return dict(status="unknown", reason=str(exc), scope=_SCOPE)
