"""Motion-first comparisons. No composite weighted sum and no new C2 pass rules."""

import math

from ..range_witnesses import passed, rows, travel
from ..manufacturing.route import PRINT_SCREENS


def _print_risks(report):
    gates = report.get("fabrication_route", {}).get("gates", {})
    return {k: v for k, v in gates.items() if k in (*PRINT_SCREENS, "slice", "slicing_fidelity", "plate_layout")}


def appearance(report):
    a = report.get("appearance") or {}
    return [
        a.get(k, 1e12) for k in ("silhouette_pct", "worst_view_pct", "solid_xor_pct")
    ]


def end_state(row, side):
    end = row.get(side) or {}
    escape = (row.get("escape") or {}).get(side) or {}
    if (
        escape.get("status") == "fail"
        or side in row.get("tree_overtravel", {})
        or side in row.get("surviving", {})
    ):
        return "fail"
    return end.get("status", "unknown")


def protected_losses(old, new):
    """Record lost evidence per joint and side, even if the total count improved."""
    losses = []
    prior, current = _print_risks(old), _print_risks(new)
    for stage, state in current.items():
        if (prior.get(stage) == "pass" and state != "pass") or (
                state == "fail" and prior.get(stage) != "fail"):
            losses.append(stage)
    for stage in (
        "geometry",
        "preservation",
        "assembly",
        "interface",
        "fixed_joint",
        "export_fidelity",
        "source_preflight",
        "thread_pull",
    ):
        if passed(old, stage) and not passed(new, stage):
            losses.append(stage)
    for name, prev in travel(old).items():
        now = travel(new).get(name)
        if not now or any(
            prev.get(k) != now.get(k) for k in ("required", "tolerance", "unit", "mode")
        ):
            losses.append(name + "/contract")
            continue
        if prev.get("coverage") == "pass" and now.get("coverage") != "pass":
            losses.append(name + "/coverage")
        if prev.get("mode") == "bounded":
            for side in ("lower", "upper"):
                a, b = prev.get(side) or {}, now.get(side) or {}
                bound = a.get("stop_extra")
                if bound is None:
                    bound = a.get("blocked_extra")
                if bound is not None and (b.get("clear_extra") or 0.0) > bound + 1e-9:
                    losses.append(name + "/" + side + "/longer_overrun")
        if prev.get("status") == "pass" and now.get("status") != "pass":
            losses.append(name + "/range")
        for side in ("lower", "upper"):
            if end_state(prev, side) == "pass" and end_state(now, side) != "pass":
                losses.append(name + "/" + side)
    # Preserve the successful steps even if another step already failed.
    for stage in ("assembly", "preservation", "interface"):

        def identities(r):
            return {
                (x.get("part"), x.get("link"), tuple(sorted(x.get("parts", []))))
                for x in rows(r, stage)
                if x["status"] == "pass"
            }

        if identities(old) - identities(new):
            losses.append(stage + "/previous_pass")
    for row in rows(old, "motion"):
        if row["status"] == "pass" and not any(
            r.get("joint") == row.get("joint") and r["status"] == "pass"
            for r in rows(new, "motion")
        ):
            losses.append(str(row.get("joint")) + "/motion")
    return sorted(set(losses))


def motion_key(report):
    targets = travel(report)
    invalid = bool(
        report.get("missing_parts")
        or not report.get("renders")
        or not passed(report, "geometry")
    )
    lost = sum(r.get("coverage") != "pass" for r in targets.values())
    lost += sum(r["status"] != "pass" for r in rows(report, "motion"))
    if rows(report, "motion") and not targets:
        lost += 1
    missing_shape = sum(r["status"] != "pass" for r in rows(report, "preservation"))
    ends = [
        (r, side)
        for r in targets.values()
        if r.get("mode") == "bounded"
        for side in ("lower", "upper")
    ]
    nominal_missing = sum((r.get(s) or {}).get("status") != "pass" for r, s in ends)
    unconfirmed = sum(end_state(r, s) != "pass" for r, s in ends)
    unlimited = sum(bool((r.get(s) or {}).get("unrestricted")) for r, s in ends)
    assembly = sum(
        r["status"] != "pass"
        for k in ("assembly", "interface")
        for r in rows(report, k)
    )
    # Never prefer a missing measurement to a finite bracket. Compare upper
    # brackets only at a common travel scale. They describe on-axis stops only.
    spans = []
    for row, side in ends:
        end = row.get(side) or {}
        u = end.get("stop_extra")
        if u is None:
            u = end.get("blocked_extra")
        lo, hi = row.get("required") or [0, 0]
        spans.append(
            1e9
            if u is None
            else max(0.0, u - end.get("tolerance", 0.0)) / max(hi - lo, 1e-9)
        )
    return [
        int(invalid),
        lost,
        missing_shape,
        nominal_missing,
        unconfirmed,
        unlimited,
        assembly,
        *appearance(report),
        max(spans, default=0.0),
    ]


def score(report):
    from ..manufacturing.route import report_view
    checks = report_view(report).get("checks", [])
    route = report.get("fabrication_route", {})
    # Avoid biasing selection toward a mechanism with fewer specimen-only rows.
    def measured(r):
        if r["status"] != "unknown":
            return True
        if r["stage"] == "fabrication_route" and route.get("digital_status") == "pass":
            return False
        if r["stage"] in route.get("specimen_pending", []):
            return False
        if r["stage"] == "joint_protocols" and report.get("joint_protocols", {}).get("status") == "conditional":
            return False
        return True
    checks = [r for r in checks if measured(r)]
    return motion_key(report) + [
        sum(r["status"] == s for r in checks) for s in ("fail", "unknown")
    ]


# Review bands are percentage points relative to the immutable source.
# They affect draft suggestions only. Keep raw values and all C2 judgments.
SMALL_CHANGE_PP = (0.10, 0.25, 0.25)


def decision(before, after):
    """A draft recommendation only. Preserve tradeoffs for review, never auto-pass."""
    losses = protected_losses(before, after)
    prev, now = motion_key(before), motion_key(after)
    if losses == ["assembly/previous_pass"] and passed(after, "assembly"):
        return dict(
            choice="review",
            lost=[],
            unmatched=losses,
            reason="The new sequence passed but old step IDs changed. Check the new base, split parts, closure and attachment before comparing designs.",
        )
    if losses:
        return dict(
            choice="keep", lost=losses, reason="Previously passing checks regressed."
        )
    if now[:7] > prev[:7]:
        return dict(choice="keep", lost=[], reason="Primary checks worsened.")
    a, b = appearance(before), appearance(after)
    if b[0] >= 1e12:
        return dict(choice="review", lost=[], reason="Appearance is unmeasured.")
    changes = [y - x for x, y in zip(a, b)]
    primary_gain = now[:7] < prev[:7]
    bands = SMALL_CHANGE_PP if primary_gain else (0.0, 0.0, 0.0)
    if any(delta > band + 1e-6 for delta, band in zip(changes, bands)):
        return dict(
            choice="review",
            lost=[],
            change_pp=changes,
            review_bands_pp=bands,
            reason="Inspect the shape tradeoff before selecting this draft. Bands are review preferences only.",
        )
    if now[:7] == prev[:7] and a == b:
        old, new = _print_risks(before), _print_risks(after)
        if old and old.keys() <= new.keys() and any(
                new[k] == "pass" and old[k] != "pass" for k in old):
            return dict(choice="advance", lost=[], reason="Improved measured manufacturing evidence. "
                        "Recheck assembly, retention and motion independently.")
    if now < prev:
        return dict(
            choice="advance",
            lost=[],
            change_pp=changes,
            review_bands_pp=bands,
            reason="Improved the motion-first comparison without a detected protected loss.",
        )
    return dict(
        choice="keep",
        lost=[],
        reason="No primary improvement. Keep the earlier design unless a secondary improvement is independently supported.",
    )


def advice(report):
    tasks = []
    if not passed(report, "geometry") or report.get("missing_parts"):
        return [
            dict(
                action="restore_complete_geometry",
                reason="Fix missing, intersecting or disconnected parts before interpreting stops.",
            )
        ]
    process = report.get("fabrication_route", {}).get("clearance_evidence", {})
    problems = [row for row in report.get("checks", []) if row["stage"] in PRINT_SCREENS
                and row["status"] in ("fail", "unknown")]
    if problems:
        tasks.append(dict(priority=1, action="review_print_strategy",
                          affected=[dict(stage=r["stage"], part=r.get("part"), plate=r.get("plate"),
                                         reason=r.get("reason"), next_action=r.get("next_action"))
                                    for r in problems[:8]],
                          hint="Use print_review to locate affected units. Compare viable poses and groupings "
                               "under the same process. Recheck assembly, retention and travel on a revised plan."))
    if process.get("missing_configuration") or (not problems and process.get("process_limit") == "pending_calibration"):
        tasks.append(dict(priority=2, action=process["next_action"], geometry_edit=False,
                          reason="Request calibration separately. Resolve any digital manufacturing conflicts first."))
    elif process.get("next_action") in {"increase_process_gap", "review_coupon_risk"}:
        tasks.append(dict(priority=1, action=process["next_action"], evidence=process))
    for name, r in travel(report).items():
        if r.get("coverage") != "pass":
            tasks.append(
                dict(
                    priority=0,
                    joint=name,
                    action="restore_full_travel",
                    evidence=[
                        x.get("findings", [])
                        for x in rows(report, "motion")
                        if x.get("joint") == name
                    ],
                )
            )
            continue
        if r.get("mode") != "bounded":
            continue
        for sign, side in ((-1, "lower"), (1, "upper")):
            end = r.get(side) or {}
            esc = (r.get("escape") or {}).get(side) or {}
            if end_state(r, side) == "pass":
                continue
            scale = 180 / math.pi if r["unit"] == "rad" else 1.0
            limit = r["required"][int(sign > 0)]
            tol = r["tolerance"][int(sign > 0)]
            task = dict(
                priority=1,
                joint=name,
                side=side,
                unit="deg" if scale != 1 else "mm",
                contact_window=sorted([scale * limit, scale * (limit + sign * tol)]),
                pair=end.get("blocking_pair"),
                clear_extra=scale * (end.get("clear_extra") or 0.0)
                if "clear_extra" in end
                else None,
            )
            if side in r.get("surviving", {}):
                task.update(
                    action="block_surviving_path",
                    witness=r["surviving"][side],
                    hint="The exact earlier violation still replays. Check engagement along the whole path.",
                )
            elif side in r.get("tree_overtravel", {}):
                task.update(
                    action="inspect_independent_path",
                    witness=r["tree_overtravel"][side],
                )
            elif esc.get("status") == "fail":
                task.update(
                    action="prevent_bypass",
                    path=esc["path"],
                    hint="Keep the stop angle. Increase overlap against this shift or tilt, preferably inside the existing outline.",
                )
            elif end.get("status") != "fail":
                task.update(
                    action="resolve_uncertainty",
                    hint="Inspect contact or refine the sweep before changing geometry.",
                )
            elif end.get("blocking_pair"):
                task.update(
                    action="move_existing_stop",
                    hint="Adjust the implicated face toward the contact window. Preserve the opposite end and the complete sweep.",
                )
            else:
                task.update(
                    action="add_local_stop",
                    hint="Reuse nearby stock or recess a tab. Inspect C1 travel candidates. Avoid changing the main body.",
                )
            tasks.append(task)
    for stage in ("preservation", "interface", "assembly"):
        if any(r["status"] != "pass" for r in rows(report, stage)):
            task = dict(priority=1, action="restore_" + stage)
            if stage == "assembly":
                task["hint"] = (
                    "Inspect the blocked step and its neighbours. See assembly_strategies. "
                    "For loose prints, order and assembly_probe can test access and closure. "
                    "Choose the design change from the evidence."
                )
            tasks.append(task)
    return sorted(tasks, key=lambda x: x["priority"]) or [
        dict(
            action="preserve_and_verify",
            reason="Check remaining bypass, assembly and retention. Do not enlarge parts for an unproven reduction in play.",
        )
    ]
