"""Classify digital blockers without treating a missing instrument as a collision."""
from collections import Counter


def staged_drive(op, cycles=None):
    """An engaged endpoint is not a released drive. Require the entire alternate test."""
    lock = op.get("discrete_lock") or {}
    n = lock.get("cycles_requested")
    return bool(op.get("protocol") == "positive_lock" and lock.get("family") == "hirth"
                and lock.get("status") == "supported" and lock.get("drive_status") == "traversed"
                and type(n) is int and n > 0 and (cycles is None or cycles == n)
                and lock.get("cycles_completed") == n and lock.get("bidirectional") is True
                and lock.get("evidence") and lock.get("engine"))


def classify(report, geometry, physics):
    """Retain scope and individual causes. Measurements never become implicit limits."""
    from .manufacturing.route import PRINT_SCREENS
    rows = []
    checks = [c for c in report.get("checks", []) if not c.get("diagnostic_only")]
    operations = {r["joint"]: r for r in report.get("operation", {}).get("joints", [])}
    sim = report.get("physical_simulation", {})
    gate = report.get("fabrication_route", {}).get("gates", {})

    def record(target, kind, reason, **detail):
        rows.append(dict(target=target, kind=kind, reason=reason, **detail))

    def missing(text):
        s = str(text).lower()
        if any(k in s for k in ("budget", "timed out", "timeout", "query limit")):
            return "budget_exhausted"
        if any(k in s for k in ("unsupported", "not supported", "elastic", "magnetic",
                                 "not implemented", "recovery law", "fit model", "deform")):
            return "unsupported"
        if any(k in s for k in ("resolution", "numerical", "solver", "contact band")):
            return "numerical_limit"
        return "unverified"

    for target in sorted(geometry | physics):
        name, _, task = target.rpartition("/")
        if task == "tracking":
            trace = sim.get("mechanism_tracking", {}).get(name, {})
            findings = trace.get("findings", [])
            if not findings:
                why = trace.get("reason") or sim.get("reason") or "Missing bidirectional mechanism evidence"
                record(target, missing(why), why, scope="mechanism_tracking")
            for event in findings:
                why = event["reason"]
                kind = "observed_conflict" if event["status"] == "fail" else missing(why)
                record(target, kind, why, scope="mechanism_tracking", **{k:event[k] for k in
                       ("joint", "direction", "frame", "limit", "actual", "expected_change",
                        "observed_change", "shortfall", "unit") if k in event})
            continue
        if task == "drive":
            trials = [t for t in sim.get("trials", []) if t.get("joint") == name
                      and t.get("outcome") != "traversed"]
            if not trials:
                why = sim.get("reason") or "No completed drive on record"
                record(target, missing(why), why)
            for t in trials:
                why = t.get("reason") or "Target was not reached under the applied load"
                kind = "observed_conflict" if t.get("outcome") == "partial" else missing(why)
                record(target, kind, why, scope="tested_drive", direction=t.get("direction"),
                       cycles=t.get("cycles_completed"), observed=t.get("observed"))
            continue
        if task == "holding":
            op = operations.get(name, {})
            lock = op.get("discrete_lock", {})
            why = lock.get("reason") or op.get("reason") or "Holding evidence missing"
            kind = "observed_conflict" if op.get("status") == "blocked" else missing(why)
            record(target, kind, why, scope=op.get("protocol"))
            continue
        # Collapse duplicate gate and coverage names onto the same sweep evidence.
        stage = "motion" if task == "travel" or target == "intended_travel" else target
        if task in ("coupled", "output_linkage"):
            stage = task
        matches = [c for c in checks if c["stage"] == stage
                   and (not name or c.get("mechanism" if task == "coupled" else "joint") == name)
                   and c.get("status") not in ("pass", "not_applicable")]
        if not matches:
            why = "Manufacturing gate failed" if gate.get(target) == "fail" else "No affirmative evidence"
            record(target, "observed_conflict" if gate.get(target) == "fail" else "unverified", why)
        for c in matches:
            why = c.get("error") or c.get("reason") or c.get("state") or c.get("status")
            if stage in PRINT_SCREENS:
                record(target, "observed_conflict" if c["status"] == "fail" else "unverified",
                       why, scope="print_plate", **{k: c[k] for k in
                       ("plate", "part", "parts", "floating_parts", "member_min_z_mm", "diagnostics",
                        "support_used", "support_enabled", "findings", "next_action") if k in c})
                continue
            if c.get("status") == "fail":
                record(target, "observed_conflict", why, part=c.get("part"), joint=c.get("joint"),
                       scope="slice" if stage == "slice" else "rigid_model",
                       **{k: c[k] for k in ("diagnostics", "findings") if k in c})
                continue
            unresolved = [s for s in c.get("sweeps", []) if s.get("state") == "unknown"]
            for sweep in unresolved:
                r = sweep.get("reason", why)
                record(target, missing(r), r, **{k: sweep[k] for k in
                       ("parts","queries","query_budget","unresolved_cells") if k in sweep})
            if not unresolved:
                record(target, missing(why), why, part=c.get("part"))
    return dict(kinds=sorted(Counter(x["kind"] for x in rows)), findings=rows)
