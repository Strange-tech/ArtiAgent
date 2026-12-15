"""Pairwise visual advice. Never update a physical verdict or select a snapshot."""

from ..evidence import staged_drive
from ..manufacturing.route import report_view
from ..range_witnesses import passed, rows, travel
from .priority import protected_losses


def _physical(report):
    report = report_view(report)
    return dict(report, checks=[c for c in report.get("checks", [])
                                if c.get("diagnostic_only") is not True])


def _evidence(report):
    """Supplement protected_losses with process gates and operation-specific drives."""
    supported, failed, incomplete = set(), set(), set()

    def record(name, state):
        if state == "pass":
            supported.add(name)
        else:
            incomplete.add(name)
            if state == "fail":
                failed.add(name)

    for row in report["checks"]:
        stage = row["stage"]
        joint = row.get("joint")
        record(f"{joint}/{stage}" if joint else stage, row["status"])
    route = report.get("fabrication_route") or {}
    if "status" in route:
        record("fabrication_route", route["status"])
    record("digital_route", route.get("digital_status"))
    for name, state in route.get("gates", {}).items():
        record("route/" + name, state)
    failed.update(report.get("joint_protocols", {}).get("digital_blockers", []))

    sim = report.get("physical_simulation") or {}
    staged = {op["joint"] for op in report.get("operation", {}).get("joints", [])
              if staged_drive(op, sim.get("cycles"))}
    supported.update(name + "/drive" for name in staged)
    for name, outcome in sim.get("summary", {}).items():
        if name not in staged:
            if outcome == "traversed" and sim.get("status", "simulated") == "simulated":
                supported.add(name + "/drive")
            elif outcome == "partial":
                failed.add(name + "/drive")
    # A numerical abort on another trial can mask a partial drive in summary.
    failed.update(t["joint"] + "/drive" for t in sim.get("trials", [])
                  if t.get("outcome") == "partial" and t["joint"] not in staged)
    return supported - incomplete - failed, failed


def _missing(report):
    required = {"geometry", "assembly"}
    for stage in ("interface", "preservation", "fixed_joint", "motion"):
        if rows(report, stage):
            required.add(stage)
    if not rows(report, "fixed_joint") or travel(report):
        required.add("motion")
    missing = {stage for stage in required if not passed(report, stage)}
    if report.get("missing_parts") or not report.get("renders"):
        missing.add("inventory")
    for name, motion in travel(report).items():
        if motion.get("coverage") != "pass":
            missing.add(name + "/coverage")
    return missing


def recommend(before, after, preferred):
    """Return keep/advance/review relative to before. Appearance metrics are descriptive."""
    if preferred not in ("before", "after", "tie"):
        raise ValueError("Expected a preference for before, after or tie")
    before, after = _physical(before), _physical(after)
    old, old_failures = _evidence(before)
    new, failures = _evidence(after)
    lost = set(protected_losses(before, after)) | (old - new) | (failures - old_failures)
    missing = _missing(after)

    def advice(choice, reason):
        return dict(choice=choice, lost=sorted(lost), reason=reason,
                    blockers=sorted(missing | failures))

    if lost == {"assembly/previous_pass"} and passed(after, "assembly"):
        return advice("review", "The installation steps changed. Compare both assembly routes.")
    if lost:
        return advice("keep", "The revision lost physical evidence or introduced a conflict.")
    if failures or missing:
        return advice("review", "Resolve the listed physical checks before visual selection.")
    if preferred == "after":
        return advice("advance", "The revision is visually preferred. Verify it independently.")
    if new - old or old_failures or protected_losses(after, before) or _missing(before):
        return advice("review", "The revision gained physical evidence. Review it before reverting.")
    if preferred == "tie":
        return advice("keep", "No visible preference. Retain the incumbent.")
    return advice("keep", "The incumbent is visually preferred.")
