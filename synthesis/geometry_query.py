"""Route joint-specific source observations and general mesh inspection."""

import json
from pathlib import Path

from verification.geometry import query as inspect_mesh

from .available_space import corridors
from .existing_constraints import probe
from .local_geometry import measure, neighborhood

OPERATIONS = {
    "local_geometry": (
        measure,
        {"radius_mm"},
        "Stock inside a centred cube of half extent radius_mm (10)",
    ),
    "available_space": (
        corridors,
        {"radius_mm", "probe_radius_mm", "start_mm"},
        "Six directional cylindrical corridors from start_mm (0) to radius_mm (10) with probe_radius_mm (1)",
    ),
    "existing_constraints": (
        probe,
        {"translation_mm", "rotation_deg"},
        "Twelve signed rigid source path probes at translation_mm (1) and rotation_deg (3)",
    ),
}


def source_modules(work):
    src = json.loads((Path(work) / "source.json").read_text())
    return {
        name: [v["module"] for v in link["visuals"]]
        for name, link in src["links"].items()
    }


def resolve_parts(parts, links):
    """Canonical module IDs win. Never silently select one of several visuals."""
    modules = {name for values in links.values() for name in values}
    result = []
    for name in parts:
        if name in modules:
            result.append(name)
        elif name not in links:
            raise ValueError(
                f"Unknown source part {name}. Use module IDs {sorted(modules)}"
            )
        elif len(links[name]) != 1:
            raise ValueError(
                f"Link {name} requires an explicit module ID from {links[name]}"
            )
        else:
            result.append(links[name][0])
    return result


def query(work, args, **kwargs):
    op = args.get("op")
    if op not in OPERATIONS:
        links = None
        if args.get("domain") == "source" and (
            "parts" in args or op in ("list", "help")
        ):
            links = source_modules(work)
            if isinstance(args.get("parts"), list):
                args = dict(args, parts=resolve_parts(args["parts"], links))
        result = inspect_mesh(work, args, **kwargs)
        if links is not None and op in ("list", "help"):
            result["link_modules"] = links
        if op == "help" and args.get("domain") == "source":
            result["operations"].update(
                {
                    name: f"joint, optional radial world vector for local +X. {desc}"
                    for name, (_, _, desc) in OPERATIONS.items()
                }
            )
        return result
    fn, fields, _ = OPERATIONS[op]
    if args.get("domain") != "source" or not isinstance(args.get("joint"), str):
        raise ValueError("Joint observations require domain=source and a joint name")
    if set(args) - fields - {"joint", "radial", "domain", "op"}:
        raise ValueError("Unknown joint query fields. See source help.")
    data = neighborhood(Path(work), args["joint"], args.get("radial"))
    return fn(data, **{k: args[k] for k in fields if k in args})
