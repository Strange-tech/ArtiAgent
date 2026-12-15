"""C2 travel requirements. Limits are independent of the landmark play metric."""

import math
from pathlib import Path

from .contract import data, validate
from synthesis.dof import MULTI, validate_chart


def policies(source, overrides=None):
    """Only the host can soften a limit. Internally use radians and millimeters."""
    joints = {j["name"]: j for j in source["joints"] if j["type"] != "fixed"}
    if overrides is None:
        overrides = {}
    if not isinstance(overrides, dict) or set(overrides) - joints.keys():
        raise ValueError("Range overrides must refer to movable source joints")
    result = {}
    for name, j in joints.items():
        kind = j["type"]
        if kind in MULTI:
            validate_chart(j)
            item = overrides.get(name, {})
            if not isinstance(item, dict) or item.get("range", {}) not in ({}, {"mode": "multi_dof"}):
                raise ValueError(f"Single-axis range overrides do not apply to {name}")
            result[name] = dict(mode="multi_dof", tolerance=None, coordinate_units=j["coordinate_units"])
            continue
        if kind not in ("continuous", "revolute", "prismatic"):
            raise ValueError(f"Unsupported joint type {kind}")
        limits = j["limits"]
        if (not isinstance(limits, (list, tuple)) or len(limits) != 2
                or not all(type(x) in (int, float) and math.isfinite(x) for x in limits)
                or limits[1] < limits[0]):
            raise ValueError(f"Invalid travel interval for {name}")
        item = overrides.get(name, {})
        if not isinstance(item, dict):
            raise ValueError(f"Expected an override object for {name}")
        cfg = item.get("range", {})
        if not isinstance(cfg, dict):
            raise ValueError(f"Expected a range object for {name}")
        bounded = kind != "continuous"
        mode = cfg.get("mode", "bounded" if bounded else "continuous")
        if mode not in (("bounded", "coverage_only") if bounded else ("continuous",)):
            raise ValueError(f"Incompatible range mode {mode} for {name}")
        key = "tolerance_mm" if kind == "prismatic" else "tolerance_deg"
        permitted = {"mode", key} if mode == "bounded" else {"mode"}
        if set(cfg) - permitted:
            raise ValueError(f"Invalid range fields for {name}. Expected {sorted(permitted)}")
        tol = cfg.get(key, [0., 0.])
        if (not isinstance(tol, (list, tuple)) or len(tol) != 2
                or any(type(x) not in (int, float) or not math.isfinite(x) or x < 0 for x in tol)):
            raise ValueError(f"{name}.{key} requires two finite nonnegative values, lower then upper")
        result[name] = dict(mode=mode, tolerance=[
            float(t) if kind == "prismatic" else math.radians(t) for t in tol
        ])
    return result


def frozen_policies(source, frozen):
    validate(frozen, source)
    if frozen.get("version") == 1:
        # An archived v1 contract defined a play metric only. Never interpret
        # its full-circle reference as permission to omit a physical stop.
        return policies(source)
    if frozen.get("version") != 2:
        raise ValueError("Unsupported C2 contract version")
    result = {t["joint"]: t["range"] for t in frozen["targets"]}
    if set(result) != set(policies(source)):
        raise ValueError("Frozen range targets do not match source joints")
    return result


def host_policies(work, source):
    work = Path(work)
    config, saved = work / "constraints.json", work / "c2_contract.json"
    settings = data(config).get("independent_c2", {}) if config.exists() else {}
    requested = policies(source, settings.get("overrides"))
    if saved.exists():
        frozen = data(saved)
        if "unavailable" not in frozen:
            stored = frozen_policies(source, frozen)
            if config.exists() and stored != requested:
                raise ValueError("Host limits differ from frozen C2 contract. Freeze a new run.")
            return stored
    return requested


def separate_metrics(row):
    """Separate reachability from stop evidence, retaining the legacy strict status.

    Axial bounds concern the first obstruction on the prescribed path. Neither
    the size of a bracket nor a failed escape search proves global containment.
    """
    row.setdefault("conditional_on_seating", False)
    mode = row["mode"]
    if mode in ("continuous", "coverage_only"):
        row.update(containment="not_applicable", axial_limit_status="not_applicable",
                   coupled_containment="not_applicable")
        return row
    ends = [row.get(name) or {} for name in ("lower", "upper")]
    axial = policy = "unknown"
    if mode == "bounded" and row["coverage"] == "pass":
        if row.get("full_turn") or any(end.get("unrestricted") for end in ends):
            axial = "unrestricted"
        elif all(end.get("stop_extra") is not None or end.get("blocked_extra") is not None
                 for end in ends):
            axial = "bounded"
        states = [end.get("status") for end in ends]
        if "fail" in states:
            policy = "fail"
        elif all(s == "pass" for s in states):
            policy = "pass"
    escape = row.get("escape") or {}
    if row.get("tree_overtravel") or escape.get("status") == "fail":
        coupled = "witness"
    elif (escape.get("stats") or {}).get("attempts"):
        coupled = "unknown"
    else:
        coupled = "not_run"
    row.update(containment=axial, axial_limit_status=policy, coupled_containment=coupled)
    return row


def unavailable(source, rules, reason):
    return [separate_metrics(dict(stage="motion_range", joint=j["name"], status="unknown",
                 nominal_status="unknown", coverage="unknown", required=j["limits"],
                 unit="mixed" if j["type"] in MULTI else "mm" if j["type"] == "prismatic" else "rad",
                 **rules[j["name"]], lower=None, upper=None, full_turn=False,
                 escape=None, reason=reason))
            for j in source["joints"] if j["type"] != "fixed"]


def describe(row):
    unit = row["unit"]
    def fmt(x):
        return f"{math.degrees(x):.5g} deg" if unit == "rad" else f"{x:.5g} mm"
    msgs = [f"coverage={row['coverage']}", f"axial containment={row.get('containment', 'unknown')}"]
    if row.get("conditional_on_seating"):
        msgs.append("Conditional on the modelled poses. See unresolved rest geometry separately")
    if row.get("full_turn"):
        msgs.append("full rotation reachable")
    for side in ("lower", "upper"):
        end = row.get(side)
        if not end:
            continue
        note = f"{side} {fmt(end['limit'])}, allowance {fmt(end['tolerance'])}: {end['status']}"
        if end.get("replay"):
            note += f", at least {fmt(end['clear_extra'])} extra along axis"
        if end.get("blocked_extra") is not None:
            note += f", collision by {fmt(end['blocked_extra'])} extra"
        esc = (row.get("escape") or {}).get(side) or {}
        if esc.get("status") == "fail":
            note += f", coupled bypass reached {fmt(esc['travel'])}"
        msgs.append(note)
    if row.get("nominal_reason"):
        msgs.append(row["nominal_reason"])
    if row["status"] == "unknown":
        msgs.append("range not certified")
    return ". ".join(msgs)


def evaluate_ranges(meshes, owners, source, bodies, distances, motions, rules, *,
                    geometry, full, progress=None, escape_budget=64):
    """Fail on positive evidence. Passing an axial stop never proves all paths stop."""
    from .range_axis import check_range
    if progress:
        progress("motion_range/coverage_and_endpoints")
    # Retain every tree edge so downstream links follow scalar ancestors correctly.
    multi = [j for j in source["joints"] if j["type"] in MULTI]
    scalar = (dict(source, joints=[dict(j, type="fixed") if j["type"] in MULTI else j
                                   for j in source["joints"]]) if multi else source)
    rows = check_range(meshes, owners, scalar, bodies, distances, motions, rules, refine=full)
    joints = {j["name"]: j for j in source["joints"]}
    for row in rows:
        name = row["joint"]
        conditional = geometry != "pass" or bool(row.get("internal_rest_issues"))
        row.update(nominal_status=row["status"], escape=None,
                   conditional_on_seating=conditional, geometry_status=geometry)
        if row.get("mechanism"):
            if conditional and row["status"] != "fail":
                row["status"] = "unknown"
            separate_metrics(row)
            row["nominal_reason"] = row["reason"]
            row["reason"] = describe(row) + ". Shared path; no independent stop assumed."
            continue
        if row["mode"] == "bounded":
            if full and row["coverage"] == "pass" and not conditional:
                from .range_escape import search_escape
                if progress:
                    progress("motion_range/bypass/" + name)
                row["escape"] = search_escape(meshes, owners, source, bodies, distances,
                                              joints[name], row, budget=escape_budget)
            escaped = (row["escape"] or {}).get("status") == "fail"
            row["status"] = "fail" if row["nominal_status"] == "fail" or escaped else "unknown"
        row["scope"] = (row.get("scope", "") + " Nominal seated geometry, other joints at rest. "
                        "An axial bracket does not exclude coupled escape. No loads or print variation.")
        if conditional and row["status"] != "fail":
            row["status"] = "unknown"
        separate_metrics(row)
        row["nominal_reason"] = row.get("reason")
        row["reason"] = describe(row)
    if multi:
        measured = {r["joint"]: r for r in motions or [] if isinstance(r, dict)
                    and r.get("stage") == "motion" and "joint" in r}
        for j in multi:
            evidence = measured.get(j["name"], {})
            coverage = evidence.get("status", "unknown")
            # Nominal coverage and physical containment are separate statements.
            rows.append(dict(
                stage="motion_range", joint=j["name"], required=j["limits"], unit="mixed",
                **rules[j["name"]], nominal_status=coverage, coverage=coverage, lower=None,
                conditional_on_seating=geometry != "pass", geometry_status=geometry,
                upper=None, full_turn=False, escape=None, axes=j["axes"],
                status="fail" if coverage == "fail" else "unknown",
                reason=f"Required coordinate box: {coverage}. Off-domain travel untested.",
                scope="Rigid nominal coordinates only. No passive confinement evidence.",
            ))
            separate_metrics(rows[-1])
        order = {k: i for i, k in enumerate(joints)}
        rows.sort(key=lambda r: order[r["joint"]])
    return rows


def include_replayed_travel(row, joint, result, file):
    """Screen every replayed tree witness, even when its play score was small.

    A free fastener changes the assumed moving groups. Report those paths
    separately, without declaring a failure of the fixed-group test.
    """
    from .range_escape import path_travel
    if row.get("mode") != "bounded":
        return
    for scope in result.get("scopes", []):
        witness = scope.get("witness") or {}
        if (witness.get("replay") or {}).get("status") != "clear":
            continue
        try:
            travel = path_travel(joint, witness["path"])
        except ValueError as exc:
            row.setdefault("unresolved_twist", []).append(dict(file=file, reason=str(exc)))
            continue
        connector = scope.get("connector")
        key = "free_connector_overtravel" if connector else "tree_overtravel"
        for i, (side, sign) in enumerate((("lower", -1), ("upper", 1))):
            at = max(range(len(travel)), key=lambda k: sign * travel[k])
            extra = sign * (travel[at] - row["required"][i])
            if extra <= row["tolerance"][i] + 1e-9:
                continue
            hits = row.setdefault(key, {})
            if extra <= hits.get(side, {}).get("extra", -1):
                continue
            hits[side] = dict(file=file, connector=connector, vertex=at, extra=extra,
                              travel=travel[at], status="fail", unit=row["unit"])
    if row.get("tree_overtravel"):
        separate_metrics(row)
        row["status"] = "fail"
        row["reason"] = describe(row) + ". Replayed fixed-group overtravel at " + ", ".join(row["tree_overtravel"])
