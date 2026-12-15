"""Bind frozen material assumptions to in-memory rigid trials only."""

import math


DEFAULT_DENSITY_KG_M3 = 1260.0
DEFAULT_FRICTION = 0.25


def with_snap_material(plan, contract):
    """Never accept a solver configuration from a submitted model."""
    if "_snap_material" in plan:
        plan = {k: v for k, v in plan.items() if k != "_snap_material"}
    if "snap_profile" not in contract and "pawl_probe" not in contract:
        return plan
    profile = (contract["snap_profile"] if "snap_profile" in contract
               else contract["pawl_probe"]["profile"])
    if not isinstance(profile, dict):
        raise ValueError("Expected a frozen snap profile")
    reference = profile.get("material_reference")
    simulation = profile.get("provisional_simulation")
    if not isinstance(reference, dict) or not isinstance(simulation, dict):
        raise ValueError("Missing snap material reference or simulation assumptions")
    rho = reference.get("density_kg_m3")
    mu = simulation.get("friction_coefficient")
    if type(rho) not in (int, float) or not math.isfinite(rho) or rho <= 0:
        raise ValueError("Expected positive finite snap material density in kg/m³")
    if type(mu) not in (int, float) or not math.isfinite(mu) or mu < 0:
        raise ValueError("Expected nonnegative finite snap contact friction")
    values = dict(density_kg_m3=float(rho), friction=float(mu),
                  density_source=reference.get("source", "frozen snap material reference"),
                  friction_source=("snap_profile" if "snap_profile" in contract else
                                   "pawl_probe.profile") + ".provisional_simulation",
                  calibrated=False,
                  scope="Uniform solid density and assumed rigid sliding friction. "
                        "No measured mass, print porosity or contact calibration.")
    return dict(plan, _snap_material=values)
