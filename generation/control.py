"""Matched C2-only condition. The host fixes the condition before generation."""


def enabled(root):
    import json

    path = root / "seed/constraints.json"
    return path.is_file() and json.loads(path.read_text()).get("guidance") == "c2_only"


def check(op, data):
    shared = {
        "inputs",
        "history",
        "select",
        "submit",
        "revise",
        "edit_native",
        "design",
        "compile",
        "verify",
        "assess_function",
        "range_extent",
        "locate_witness",
        "report",
        "order",
        "search",
        "replay",
        "play",
        "coverage",
        "coupled",
        "preview",
        "contacts",
        "gravity",
    }
    if op == "query" and data.get("op") in {
        "help",
        "section",
        "ray",
        "pair",
        "topology",
        "booleans",
        "components",
        "render",
        "list",
        "render_assembly",
        "render_joint",
        "render_section",
        "render_collision",
        "render_exploded",
        "render_topology",
    }:
        return
    if op not in shared:
        raise ValueError(
            "C2-only control. Use inputs, basic geometry queries, compile, revise, history, select and verify."
        )
