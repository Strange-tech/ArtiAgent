"""Post-check evidence for the generation client, separate from C2 verdicts."""

from .analysis import current, read
from .range_witnesses import detours
from .shape_preservation import global_change
from .source_replay import feedback, replay


def for_candidate(root, w, report, *, full, guided):
    """Return additional evidence without changing the checks or their outcome.

    Both experiment arms get appearance measurements and draft probes. Only
    guided runs receive source paths, revision comparisons and edit suggestions.
    """
    fields = {}
    try:
        assembly = current(w)
    except (ValueError, RuntimeError, OSError, ArithmeticError, KeyError) as exc:
        assembly = None
        fields["appearance"] = dict(status="unknown", reason=str(exc))
        replayed = dict(state="unknown", reason=str(exc), joints=[])
    if assembly is not None:
        meshes, plan, src = assembly
        try:
            fields["appearance"] = global_change(w, meshes, src)
        except (ValueError, RuntimeError, OSError, ArithmeticError, KeyError) as exc:
            fields["appearance"] = dict(status="unknown", reason=str(exc))
        if guided:
            try:
                replayed = replay(
                    meshes, plan["parts"], read(root / "seed/synthesis.json")
                )
            except (
                ValueError,
                RuntimeError,
                OSError,
                ArithmeticError,
                KeyError,
            ) as exc:
                replayed = dict(state="unknown", reason=str(exc), joints=[])
    if not full:
        try:
            fields["draft_detours"] = detours(report, assembly)
        except (ValueError, RuntimeError, ArithmeticError, KeyError) as exc:
            fields["draft_detour_error"] = str(exc)
    if guided:
        from .refinement.guidance import feedback as guide

        fields["refinement"] = guide(root, {**report, **fields}, assembly)
    else:
        replayed = dict(state="withheld", joints=[])
    fields["source_replay"] = replayed
    return fields


def for_agent(report):
    """Summarize source paths for the client. Keep full records in the report."""
    result = dict(draft_detours=report.get("draft_detours", {}),
                  source_replay=feedback(report["source_replay"]))
    if "draft_detour_error" in report:
        result["draft_detour_error"] = report["draft_detour_error"]
    if "refinement" in report:
        from .refinement.priority import score

        result.update(refinement=report["refinement"], score=score(report))
    return result
