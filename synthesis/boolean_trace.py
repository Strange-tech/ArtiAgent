"""C1 operator diagnostics. Sandbox measurements never grant a C2 pass."""

import json
import math
import re

MAX_EVENTS = 256
MAX_LINE = 8192


def _name(x):
    if not isinstance(x, str) or not re.fullmatch(r"[\w .@:-]{1,90}", x):
        return "unnamed"
    return x


def _num(x, limit=1e18):
    if type(x) not in (int, float) or not math.isfinite(x) or abs(x) > limit:
        raise ValueError("Invalid measurement")
    return x


def _count(x, limit=10**8):
    if type(x) is not int or not 0 <= x <= limit:
        raise ValueError("Invalid count")
    return x


def _points(arr, n):
    if (
        not isinstance(arr, list)
        or len(arr) != n
        or not all(isinstance(p, list) and len(p) == 3 for p in arr)
    ):
        raise ValueError("Expected xyz arrays")
    return [[_num(x, 1e6) for x in v] for v in arr]


def _shape(raw):
    if not isinstance(raw, dict) or type(raw.get("manifold")) != bool:
        raise ValueError("Expected mesh measurement")
    row = {k: _count(raw[k]) for k in ("faces", "components")}
    for k in ("bad_edges", "bad_vertices"):
        if k in raw:
            row[k] = _count(raw[k])
    row["manifold"] = raw["manifold"]
    row["volume_mm3"] = (
        None if raw.get("volume_mm3") is None else _num(raw["volume_mm3"])
    )
    if (row["volume_mm3"] or 0) < 0:
        raise ValueError("Invalid volume")
    for k in ("bounds_mm", "example_edge_mm"):
        if raw.get(k) is not None:
            row[k] = _points(raw[k], 2)
    row["retention"] = {}
    for name, (fraction, count) in raw.get("retention", {}).items():
        if fraction is not None and _num(fraction, 1) < 0:
            raise ValueError("Invalid retention")
        row["retention"][_name(name)] = dict(
            fraction=fraction, sampled_lines=_count(count, 128)
        )
    return row


def decode(line):
    raw = json.loads(line)
    if not isinstance(raw, dict) or raw.get("operation") not in (
        "UNION",
        "DIFFERENCE",
        "INTERSECT",
        "STACK",
    ):
        raise ValueError("Unknown operation")
    row = dict(
        index=_count(raw["index"], 10**7),
        operation=raw["operation"],
        lines=[_count(n, 500000) for n in raw.get("lines", [])[:6]],
    )
    for key in ("operand", "target", "modifier", "solver", "error"):
        if key in raw:
            row[key] = _name(raw[key])
    if "operand_bounds_mm" in raw:
        corners = _points(raw["operand_bounds_mm"], 8)
        row["operand_bounds_mm"] = [list(map(fn, zip(*corners))) for fn in (min, max)]
    row["probe_ms"] = _num(raw.get("probe_ms", 0.0), 1e6)
    for key in ("before", "after"):
        if key in raw:
            row[key] = _shape(raw[key])
    flags = []
    if raw.get("stopped") is True:
        row["stopped"] = True
        flags.append("source_union_collapsed")
    if raw.get("operator_error") or raw.get("finished") is False:
        flags.append("operator_failed")
    if raw.get("pending"):
        row["pending"] = _count(raw["pending"], 10**6)
        flags.append("unapplied_stack")
    if "error" in row or "before" not in row or "after" not in row:
        flags.append("measurement_unavailable")
    else:
        pre, post = row["before"], row["after"]
        if not pre["manifold"]:
            flags.append("invalid_input")
        if not post["manifold"]:
            flags.append("non_manifold_result" if post.get("faces") else "empty_result")
        if post["components"] > pre["components"]:
            flags.append("more_boundary_components")
        v0, v1 = pre["volume_mm3"], post["volume_mm3"]
        if v0 and v1 is not None:
            relative = (v1 - v0) / v0
            row.update(
                volume_change_mm3=v1 - v0,
                volume_change_fraction=relative if math.isfinite(relative) else None,
            )
            sign = 1 if row["operation"] == "UNION" else -1
            if row["operation"] != "STACK" and (v1 - v0) * sign < -max(1e-5, v0 * 1e-5):
                flags.append("volume_contradicts_operation")
        if (
            row["operation"] == "UNION"
            and pre.get("bounds_mm")
            and post.get("bounds_mm")
        ):
            if any(
                (b - a) * s > 1e-4
                for s, old, new in zip((1, -1), pre["bounds_mm"], post["bounds_mm"])
                for a, b in zip(old, new)
            ):
                flags.append("union_shrank_input_bounds")
        for name, val in post["retention"].items():
            if name != "@operand" and val["fraction"] == 0:
                flags.append("no_sampled_source_material")
                break
    row["observations"] = flags
    return row


def collect(stream):
    """Decode only small, typed diagnostic records from untrusted worker stdout."""
    events = []
    stream.seek(0)
    while line := stream.readline(MAX_LINE + 1):
        if not line.startswith(b"AA_BOOLEAN "):
            continue
        if len(events) >= MAX_EVENTS:
            events.append(dict(observations=["trace_truncated"]))
            break
        try:
            if len(line) > MAX_LINE:
                raise ValueError("Event too large")
            events.append(decode(line[11:]))
        except (
            ValueError,
            TypeError,
            AttributeError,
            KeyError,
            IndexError,
            OverflowError,
            RecursionError,
        ):
            events.append(dict(observations=["measurement_unavailable"]))
    return events


def _extent(mesh):
    if not mesh.get("bounds_mm"):
        return None
    lo, hi = mesh["bounds_mm"]
    return [b - a for a, b in zip(lo, hi)]


def summary(directory, part):
    """Keep raw per-step metrics beside the mesh. Return just the first suspect operation."""
    path = directory / (part + ".booleans.json")
    if not path.is_file():
        return None
    events = json.loads(path.read_text())
    if not events:
        return None
    info = dict(
        file=path.name,
        operations=sum("index" in r for r in events),
        probe_ms=round(sum(r.get("probe_ms", 0) for r in events), 3),
    )
    if any("trace_truncated" in r["observations"] for r in events):
        info["truncated"] = True
    hints = [r for r in events if r["observations"]]
    if not hints:
        return info
    # Prioritize structural damage over ordinary intermediate disconnected shells.
    severe = {
        "source_union_collapsed",
        "union_shrank_input_bounds",
        "no_sampled_source_material",
        "volume_contradicts_operation",
        "empty_result",
        "operator_failed",
    }
    first = next((r for r in hints if severe.intersection(r["observations"])), hints[0])
    alert = {
        k: first[k]
        for k in (
            "index",
            "operation",
            "target",
            "operand",
            "solver",
            "lines",
            "observations",
            "stopped",
            "volume_change_mm3",
        )
        if k in first
    }
    for field in ("before", "after"):
        if field in first:
            m = first[field]
            alert[field] = dict(
                extents_mm=_extent(m),
                **{
                    k: m[k]
                    for k in (
                        "volume_mm3",
                        "faces",
                        "components",
                        "manifold",
                        "retention",
                        "example_edge_mm",
                    )
                    if k in m
                },
            )
    where = " / ".join("design.py:" + str(n) for n in reversed(first.get("lines", [])))
    message = (
        f"{part} step {first.get('index', '?')} {first.get('operation', '?')} {where}."
    )
    if "before" in alert and "after" in alert:
        a, b = alert["before"], alert["after"]
        message += f" {a['faces']} to {b['faces']} faces."
        if first.get("operation") == "UNION" and (
            "union_shrank_input_bounds" in alert["observations"] or first.get("stopped")
        ):
            message += " Union lost input extent."
            if b["extents_mm"] and min(b["extents_mm"]) == 0:
                message += " Only planar geometry remains."
            message += " Inspect the operands, coplanar faces and actual volumetric overlap before adding further features."
    alert["message"] = message
    info.update(flagged_steps=len(hints), focus=alert)
    return info
