"""Host-only print-in-place evidence. Lengths are single-surface gaps in mm."""

from itertools import combinations
from math import isfinite

from ..incremental import key

GAPS = (0.15, 0.20, 0.25, 0.30, 0.35, 0.40, 0.45, 0.50)
AXES = ("radial_xy", "bridge_z")
VERSION = "A1-release-v1"


def template(profile):
    return dict(
        version=VERSION,
        profile=profile,
        rows=[
            dict(kind=kind, gap_mm=gap, specimen_id="", first_release=None, full_travel=None)
            for kind in AXES
            for gap in GAPS
        ],
    )


def thresholds(trials, profile):
    """Smallest tested gap with a fully observed successful suffix, by coupon."""
    if (
        not isinstance(trials, dict)
        or trials.get("version") != VERSION
        or not profile
        or trials.get("profile") != profile
        or not isinstance(trials.get("rows"), list)
    ):
        raise ValueError("Wrong coupon version or slice profile")
    values = {(a, g): [] for a in AXES for g in GAPS}
    seen = set()
    for row in trials["rows"]:
        if not isinstance(row, dict):
            raise ValueError("Expected an observation")
        k = (row.get("kind"), row.get("gap_mm"))
        if not isinstance(k[0], str) or type(k[1]) not in (float, int) or k not in values:
            raise ValueError("Unknown specimen geometry")
        obs = (row.get("first_release"), row.get("full_travel"))
        if all(v is None for v in obs):
            continue
        sample = row.get("specimen_id")
        if (
            not isinstance(sample, str)
            or not sample.strip()
            or (sample.strip(), k) in seen
            or not all(type(v) is bool for v in obs)
        ):
            raise ValueError("Provide uniquely identified printed specimens and two booleans")
        seen.add((sample.strip(), k))
        values[k].append(all(obs))
    result = {}
    for kind in AXES:
        result[kind] = None
        for gap in reversed(GAPS):
            if not values[kind, gap] or not all(values[kind, gap]):
                break
            result[kind] = gap
    return result


def matches(profile, requested):
    """Reject contradictions in a declared machine, filament or process."""
    if not isinstance(requested, dict) or not isinstance(profile, dict):
        return False
    if any(
        requested.get(k) and requested[k] != profile.get(v)
        for k, v in (
            ("profile", "print_settings_id"),
            ("printer", "printer_model"),
            ("bed_type", "curr_bed_type"),
        )
    ):
        return False
    try:
        if "nozzle_mm" in requested and not all(
            float(v) == requested["nozzle_mm"] for v in profile["nozzle_diameter"]
        ):
            return False
        if (
            "layer_height_mm" in requested
            and float(profile["layer_height"]) != requested["layer_height_mm"]
        ):
            return False
        if requested.get("material") and not all(
            requested["material"] in (v, v.split(" @")[0]) for v in profile["filament_settings_id"]
        ):
            return False
    except (ValueError, TypeError, KeyError, AttributeError):
        return False
    return True


def process_evidence(co, checks, plan):
    expected = {
        (u, frozenset((a, b))) for u, names in co.items() for a, b in combinations(names, 2)
    }
    rows = [r for r in checks if r["stage"] == "co_print_gap"]
    pairs = {(r.get("part"), frozenset(r.get("parts", []))) for r in rows}
    complete = bool(expected) and expected == pairs and len(rows) == len(expected)

    def ok(row):
        g = row.get("surface_gap_mm")
        return type(g) in (float, int) and isfinite(g) and g > 0 and row.get("overlap_mm3") == 0

    slices = [r for r in checks if r["stage"] == "slice"]
    profile = slices[0].get("profile", {}) if slices else {}
    configured = (
        profile
        and all(
            v.get("status") == "pass" and v.get("profile") == profile and v.get("toolpath_sha256")
            for v in slices
        )
        and all(
            profile.get(f)
            for f in (
                "printer_model",
                "nozzle_diameter",
                "filament_settings_id",
                "layer_height",
                "print_settings_id",
            )
        )
    )
    record = dict(
        nominal_clearance="unknown",
        profile=profile,
        process_limit="unknown",
        missing_configuration=[],
        pending_specimen=[],
        next_action="inspect_missing_geometry",
    )
    if not complete or not all(map(ok, rows)):
        if any(r.get("status") == "fail" and not ok(r) for r in rows):
            record.update(nominal_clearance="fail", next_action="resolve_interference")
        return record
    minimum = min(r["surface_gap_mm"] for r in rows)
    record.update(nominal_clearance="pass", minimum_surface_gap_mm=minimum)
    required = plan.get("print_in_place_gap_mm")
    if required is not None:
        record.update(
            process_limit="host",
            required_mm=required,
            next_action="check_first_release" if minimum >= required else "increase_process_gap",
        )
    if not configured:
        record.update(
            missing_configuration=["verified_slice_profile"], next_action="complete_process_profile"
        )
        return record
    if not matches(profile, plan.get("process", {})):
        record.update(
            missing_configuration=["slice_profile_mismatch"], next_action="align_process_profile"
        )
        return record
    trial = plan.get("co_print_calibration")
    if trial is not None:
        try:
            values = thresholds(trial, profile)
        except ValueError as exc:
            record.update(
                missing_configuration=[str(exc)], next_action="match_calibration_to_profile"
            )
            return record
        record.update(coupon_gaps_mm=values, calibration_sha256=key(trial))
        if all(values.values()):
            required = max(required or 0, *values.values())
            record.update(
                process_limit="coupon_screen",
                required_mm=required,
                next_action="check_first_release"
                if minimum >= required
                else "increase_process_gap",
            )
        else:
            record["pending_specimen"].append("coupon_series")
            # A larger gap that already failed is evidence of risk, even if
            # no fully observed successful suffix exists for either axis.
            failed = [
                row["gap_mm"]
                for row in trial["rows"]
                if row.get("first_release") is False or row.get("full_travel") is False
            ]
            if failed:
                record["largest_failed_gap_mm"] = max(failed)
            if any(v and v > minimum for v in values.values()) or any(g >= minimum for g in failed):
                record.update(process_limit="partial_coupon_risk", next_action="review_coupon_risk")
    if required is None and record["process_limit"] == "unknown":
        record.update(
            process_limit="pending_calibration", next_action="measure_coupons_keep_design"
        )
        record["pending_specimen"].append("process_gap")
    return record
