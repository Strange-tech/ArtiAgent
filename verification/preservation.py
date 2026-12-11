"""Report both raw preservation and edits relative to the same unedited exporter."""

import re
import tempfile
from pathlib import Path

import manifold3d as md

from .preflight import allowed_region, link_body
from .solids import load_volume, solid


def roundtrip(work, info):
    """Control export through the same isolated, unedited Blender asset path."""
    from modeling.sandbox import run_part

    names = [v["module"] for v in info["visuals"]]
    if not names or not all(re.fullmatch(r"[A-Za-z_][A-Za-z_0-9]*", m) for m in names):
        raise ValueError("Expected named visual assets")
    assets = {m: work / "inputs" / (m + ".stl") for m in names}
    from synthesis.source import SOURCE_BUILD

    code = "VISUALS = " + repr({"control": names}) + "\n" + SOURCE_BUILD
    with tempfile.TemporaryDirectory(dir=work) as tmp:
        path = Path(tmp) / "control.stl"
        run_part(code, "control", assets, path)
        return solid(load_volume(path)[0])


def preservation(work, meshes, plan, source, region):
    if region is None:
        return [
            dict(
                stage="preservation",
                status="unknown",
                reason="No external edit_region.json supplied",
            )
        ]
    allowed, tolerance = allowed_region(region)

    def delta(a, b):
        cut = (a - b) - allowed
        if cut.status().name != "NoError":
            raise ValueError("Invalid preservation boolean")
        return max(0.0, cut.volume())

    def diff(a, b):
        return delta(a, b) + delta(b, a)

    rows = []
    from .fixed import groups
    from .preflight import link_region

    for link, names in groups(source, plan).items():
        allowed = link_region(region, names)
        info = source["links"][link]
        try:
            before = link_body(work, info)
            for extra in names[1:]:
                before = before + link_body(work, source["links"][extra])
        except (ValueError, RuntimeError) as exc:
            rows.append(
                dict(stage="preservation", link=link, status="unknown", reason=str(exc))
            )
            continue

        after = md.Manifold()
        for name, owner in plan["parts"].items():
            if owner == link:
                after = after + solid(meshes[name])
        added, removed = delta(after, before), delta(before, after)
        raw = "pass" if added + removed <= tolerance else "fail"
        row = dict(
            stage="preservation",
            link=link,
            represented_links=names,
            status=raw,
            raw_status=raw,
            added_mm3=added,
            removed_mm3=removed,
            tolerance_mm3=tolerance,
            reference="original",
        )
        rows.append(row)
        # Preserve the independent strict gate even when the same discrepancy
        # is reproduced by an unedited export.
        if raw == "fail" and (work / "design.py").exists():
            try:
                reference = dict(
                    visuals=[v for n in names for v in source["links"][n]["visuals"]]
                )
                base = roundtrip(work, reference)
                noise = diff(before, base)
                residual = diff(base, after)
                row.update(noop_mm3=noise, residual_mm3=residual)
                if noise > tolerance and residual <= tolerance:
                    row.update(status="pass", reference="unchanged_blender_export")
                    rows.append(
                        dict(
                            stage="export_fidelity",
                            link=link,
                            status="fail",
                            raw_mm3=added + removed,
                            tolerance_mm3=tolerance,
                            reason="Unedited export exceeds the frozen source tolerance. Correct the export or review its fidelity separately.",
                        )
                    )
            except (ValueError, RuntimeError, OSError, KeyError, TimeoutError) as exc:
                row["calibration_error"] = str(exc)
    return rows
