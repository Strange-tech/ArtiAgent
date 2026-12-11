"""Task-level judgment by the client, bound to a verified artifact."""
import math


def measurements(report):
    results = []
    for row in report["checks"]:
        if row["stage"] != "motion_range":
            continue
        convert = math.degrees if row["unit"] == "rad" else float
        ends = {}
        for side, sign in (("lower", -1), ("upper", 1)):
            end = row.get(side) or {}
            escape = (row.get("escape") or {}).get(side) or {}
            hit = (row.get("tree_overtravel") or {}).get(side) or {}
            observed = [x["travel"] for x in (escape, hit) if x.get("travel") is not None and x.get("status") == "fail"]
            ends[side] = {}
            if observed:
                ends[side]["coupled_reachable"] = convert(max(observed, key=lambda v: sign*v))
            for field, label in (("clear_extra", "axial_reachable"), ("blocked_extra", "axial_blocked_by")):
                if end.get(field) is not None:
                    ends[side][label] = convert(end["limit"] + sign*end[field])
        results.append(dict(joint=row["joint"], unit="deg" if row["unit"] == "rad" else "mm",
                            required=[convert(x) for x in row["required"]], coverage=row.get("coverage"),
                            tolerance=[convert(x) for x in row["tolerance"]], ends=ends,
                            range_policy=row["mode"], strict_status=row["status"]))
    return results


def assessment(verification, report_sha256, decision, rationale, uncertainties):
    if not verification["current_verification"]:
        raise ValueError("Run verify on the selected candidate first")
    if report_sha256 != verification["report_sha256"]:
        raise ValueError("Assessment references a different verified report")
    if decision not in ("pass", "fail", "inconclusive"):
        raise ValueError("Expected pass, fail or inconclusive")
    if not isinstance(rationale,str) or not rationale.strip() or not isinstance(uncertainties,list) or not all(isinstance(x,str) and x.strip() for x in uncertainties):
        raise ValueError("Provide a rationale and a list of uncertainties")
    return dict(decision=decision, rationale=rationale, uncertainties=uncertainties,
                report_sha256=report_sha256, scope="Joint function for the stated use in nominal geometry")
