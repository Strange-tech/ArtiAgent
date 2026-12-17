"""Compare bed poses on the same geometry. Only a fresh, final slice is evidence."""

import os
from pathlib import Path

from modeling.export import save
from ..manufacturability import export_plates, plate_checks
from ..manufacturing.fidelity import inspect_fidelity
from ..manufacturing.support import support_checks


def _slicer_configured(profile):
    return os.getenv("ARTIAGENT_SKIP_SLICING") != "1" and (
        profile is not None or os.getenv("ARTIAGENT_BAMBU_PRESET") == "a1-pla" or
        all(os.getenv(k) for k in ("BAMBU_MACHINE_JSON", "BAMBU_PROCESS_JSON", "BAMBU_FILAMENT_JSON"))
    )


def _layouts(options):
    """Try the geometry leader then up to two more plate configurations.

    Preserve explicit poses and avoid trading a stable footprint for a tip.
    Each trial changes only the rigid orientation of whole print units.
    """
    choices = {}
    for unit, records in options.items():
        best = records[0]
        choices[unit] = [best]
        if not best["explicit"]:
            choices[unit].extend(r for r in records[1:3] if r["fits"] and
                                 (r["stable"] or not best["stable"]))
    for rank in range(max(map(len, choices.values()), default=0)):
        yield {unit: rows[rank if rank < len(rows) else 0]["rotation_xyz_deg"]
               for unit, rows in choices.items()}


def _trial(out, index, units, unit_plan, meshes, plan, angles, cuts, profile):
    trial = out / "pose_trials" / str(index)
    trial.mkdir(parents=True)
    placed = dict(unit_plan, print_rotation_deg=angles)
    folder, checks = export_plates(trial, units, placed)
    plate_checks(folder, units, placed, checks, False, lambda _: None, snap_profile=profile)
    checks.extend(support_checks(meshes, plan, checks))
    slices = [r for r in checks if r["stage"] == "slice"]
    layout = next(c for c in checks if c["stage"] == "plate_layout")
    complete = (bool(layout["plates"]) and not layout["missing"] and not layout["unplaced_size_mm"]
                and len(slices) == len(layout["plates"]) and all(r["status"] == "pass" for r in slices))
    fidelity = inspect_fidelity(out, checks, cuts, plate_dir=folder) if complete else {}
    save(trial / "measurements.json", dict(angles=angles, checks=checks, fidelity=fidelity))
    return dict(
        index=index, angles=angles, complete=complete, layout=layout["status"],
        slice_status=[s["status"] for s in slices],
        errors=[s.get("error") or s.get("reason") for s in slices if s["status"] != "pass"],
        floating_parts=[n for c in checks for n in c.get("floating_parts", [])],
        support_alerts=[w["message"] for c in checks if c["stage"] == "support_feasibility"
                        for w in c["diagnostics"]["messages"]],
        unresolved=[c["stage"] for c in checks if c["status"] == "unknown"],
        failures=[c["stage"] for c in checks if c["status"] == "fail"],
        fidelity=fidelity.get("status", "unknown"),
        repeated_regions=fidelity.get("persistent_regions"),
        affected_parts=sorted({n for p in fidelity.get("plates", []) for f in p["findings"]
                               if f["affected_layers"] > 1 for n in f["parts"]}),
    )


def _rank(row):
    # Missing layer measurements must never win a tie by looking like zero defects.
    count = row["repeated_regions"]
    return (len(row["failures"]) + (row["fidelity"] == "fail"),
            len(row["unresolved"]), len(row["floating_parts"]), len(row["support_alerts"]),
            row["fidelity"] != "pass", count is None, count or 0)


def compare_poses(out, units, unit_plan, meshes, plan, options, cuts, profile, progress):
    """Select only among measured layouts. Keep the initial pose on missing evidence."""
    trials = []
    result = dict(selected=None, trials=trials,
                  scope="Same part grouping and printer profile. Final placement is sliced and checked separately.")
    layouts = list(_layouts(options))
    if len(layouts) < 2 or not _slicer_configured(profile):
        result["reason"] = "No compatible alternate pose or slicing unavailable"
        return result
    for i, angles in enumerate(layouts, 1):
        progress(f"pose_trials/{i}-of-{len(layouts)}")
        try:
            row = _trial(Path(out), i, units, unit_plan, meshes, plan, angles, cuts, profile)
        except (ValueError, RuntimeError, OSError, KeyError, ArithmeticError) as exc:
            row = dict(index=i, angles=angles, complete=False, errors=[str(exc)])
        trials.append(row)
        if row.get("slice_status") == ["unknown"] and row["layout"] == "pass":
            break
    complete = [t for t in trials if t["complete"] and t["layout"] == "pass"
                and t["repeated_regions"] is not None]
    if complete:
        result["selected"] = min(complete, key=_rank)["index"]
        result["all_measured_poses_blocked"] = all(t["failures"] or t["unresolved"]
                                                  or t["fidelity"] != "pass" for t in complete)
    else:
        result["reason"] = "No complete alternate slice with a passing layout. Retained geometric choice."
    return result
