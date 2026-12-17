"""Validation policy shared by the CLI and local experiments."""

from pathlib import Path
from .compiler import compile_design
from .incremental import revision
from modeling.export import save


def blockers(report):
    from .manufacturing.route import PRINT_SCREENS
    multi = len(report.get("renders", [])) > 1
    # A single static test solid with missing process settings is incomplete.
    # An unresolved route still blocks every mechanism and multipart assembly.
    static_solid = not multi and any(
        row["stage"] == "motion" and row.get("reason") == "No movable source joint"
        for row in report["checks"]
    )
    issues = []
    for c in report["checks"]:
        if c.get("diagnostic_only") is True:
            continue
        stage = c["stage"]
        if c["status"] == "fail" or (
            c["status"] == "unknown"
            and (
                stage in ("geometry", "axial_escape", "thread_pull", "fixed_joint", "motion_range",
                          "output_linkage", "mechanism_tracking", "coupled", "adaptive_motion")
                or (stage in ("fabrication_route", *PRINT_SCREENS) and not static_solid)
                or (stage == "motion" and c.get("reason") != "No movable source joint")
                or (multi and stage in ("assembly", "interface"))
            )
        ):
            issues.append(c)
    if (
        not report.get("renders")
        or report.get("missing_parts")
        or report["status"] == "failure"
    ) and not issues:
        issues.append(dict(stage="incomplete_build"))
    priority = {"geometry": 0, "motion": 1, "motion_range": 2}
    return sorted(issues, key=lambda c: priority.get(c["stage"], 3))


def evaluate(work, *, full=False, visual=True, archived_build=None):
    work = Path(work).resolve()
    snapshot = revision(work)
    kwargs = {} if archived_build is None else {"archived_build": archived_build}
    report = compile_design(work, full=full, **kwargs)
    if full:
        from .independent import full_check

        try:
            row = full_check(work, report, visual=visual)
        except (
            ValueError,
            OSError,
            RuntimeError,
            KeyError,
            TypeError,
            IndexError,
        ) as exc:
            row = dict(stage="independent_c2", status="unknown", reason=str(exc))
        if row is not None:
            report["checks"].append(row)
            if row["status"] == "fail":
                report["status"] = "failure"
            elif report["status"] == "success" and row["status"] == "unknown":
                report["status"] = "incomplete"
        from .external import categories

        report["categories"] = categories(report)
        save(Path(report["directory"]) / "report.json", report)
        save(work / "report.json", report)
    if snapshot != revision(work):
        raise RuntimeError(
            "Inputs changed during validation. Recompile the current revision."
        )
    if visual:
        from .views import diagnostics

        report["visual_feedback"] = diagnostics(work, report, None)
        save(Path(report["directory"]) / "report.json", report)
        save(work / "report.json", report)
    return report
