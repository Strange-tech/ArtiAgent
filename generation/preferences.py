"""Session binding for C2 visual comparisons. Only the host sees the A/B key before voting."""

import json
import secrets
from pathlib import Path

from verification.analysis import read
from verification.incremental import digest, key, revision
from verification.solids import load_volume

BUILDS = {"compile", "verify", "repair", "optimize"}


def _events(root):
    path = root / "audit.jsonl"
    return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []


def _builds(events):
    """Index actual archived builds, not the mutable candidate or unbuilt recipes."""
    items = {}
    for e in events:
        if e["op"] not in BUILDS or "result" not in e:
            continue
        result = e["result"]
        for snap, row in zip(e["snapshots"], result.get("trials", [result])):
            if row.get("report"):
                token = snap["snapshot"]
                items.pop(token, None)
                items[token] = row
    return items


def _load(root, row):
    from .session import tree

    folder = Path(row["report"]).parent
    if (folder.parent != root.resolve() / row["candidate"] / "runs"
            or folder.resolve() != folder or not folder.name.startswith("build-")
            or Path(row["report"]).name != "report.json"):
        raise ValueError("Expected an archived build in this session")
    if tree(folder) != row["build_sha256"] or digest(Path(row["report"]).read_bytes()) != row["report_sha256"]:
        raise ValueError("Archived comparison evidence changed")
    report = read(folder / "report.json")
    plan = read(folder / "plan.json")
    if (report["directory"] != str(folder) or report.get("input_revision") != row["revision"]
            or report.get("missing_parts") or not plan["parts"]
            or set(plan["parts"]) != {r["part"] for r in report["renders"]}):
        raise ValueError("A complete matching assembly is required")
    source = read(root / "seed/source.json")
    if read(folder / "source.json") != source:
        raise ValueError("Candidate uses a different source")
    meshes = {name: load_volume(folder / (name + ".stl"))[0] for name in plan["parts"]}
    return report, (meshes, plan, source)


def _changed_joint(left, right):
    """Locate edits within a shared housing rather than using its whole bounding box."""
    import numpy as np
    from scipy.spatial import cKDTree

    joints = right[2]["joints"]
    if not joints:
        return None
    changed = []
    for part in left[0].keys() | right[0].keys():
        a, b = left[0].get(part), right[0].get(part)
        if a is not None and b is not None:
            if np.array_equal(a.vertices, b.vertices) and np.array_equal(a.faces, b.faces):
                continue
        if a is None or b is None:
            changed.append((a if b is None else b).vertices)
            continue
        for m, other in ((a,b), (b,a)):
            d, _ = cKDTree(other.vertices).query(m.vertices)
            changed.append(m.vertices[d > 0])
    if not any(len(points) for points in changed):
        return None
    distances, _ = cKDTree(np.vstack(changed)).query([j["origin_mm"] for j in joints])
    return joints[int(np.argmin(distances))]["name"]


def _present(root, pair, joint):
    from .session import work
    from verification.refinement.preference_views import render_pair

    items = list(pair.values())
    scenes = [_load(root, row)[1] for row in items]
    if joint is None:
        joint = _changed_joint(*scenes)
        if joint is None:
            return None
    ids = list(pair)
    if secrets.randbelow(2):
        scenes.reverse()
        ids.reverse()
    pair_id = secrets.token_hex(16)
    folder = root / "visual-pairs"
    folder.mkdir(exist_ok=True)
    if folder.is_symlink() or folder.resolve().parent != root.resolve():
        raise ValueError("Visual pairs must stay within the session")
    image = folder / (pair_id + ".png")
    meta = render_pair(*scenes, joint, image)
    w = work(root)
    binding = dict(
        order=ids, snapshots=list(pair), current=w.name, revision=revision(w),
        builds={k: v["build_sha256"] for k, v in pair.items()},
    )
    return dict(
        pair_id=pair_id, joint=joint, image=str(image), image_sha256=digest(image.read_bytes()),
        **meta, _binding=binding,
        instruction="Use assess_preference with A (top), B (bottom) or tie. Name the view, exact location, visual reason and a minimal edit or explicit keep suggestion. No mechanical verdict.",
    )


def visual_pair(root, *, before, after, joint):
    if not isinstance(joint, str) or not joint.strip():
        raise ValueError("Name the source joint")
    items = _builds(_events(root))
    if before == after or not all(isinstance(k, str) and k in items for k in (before, after)):
        raise ValueError("Choose two distinct compiled snapshots from history")
    return _present(root, {before: items[before], after: items[after]}, joint)


def _eligible(row):
    checks = row.get("checks", {})
    return (not row.get("missing") and checks.get("geometry/pass")
            and not any(checks.get(stage + "/fail") for stage in ("motion", "assembly", "preservation")))


def attach(root, event, result):
    """Offer one comparison on a new guided draft. Never change a compile verdict."""
    if event["op"] == "visual_pair":
        event["visual_binding"] = result.pop("_binding")
        return
    if event["op"] != "compile" or not _eligible(result):
        return
    from .control import enabled

    if enabled(root):
        return
    try:
        events = _events(root)
        builds = _builds(events)
        after = event["snapshots"][0]["snapshot"]
        if after in builds:
            return
        before = next((k for k in reversed(builds) if _eligible(builds[k])), None)
        if not before:
            return
        # Preserve the incumbent after a tie or rejected edit.
        for e in reversed(events):
            if e["op"] == "assess_preference" and "result" in e:
                v = e["result"]
                if v["after"] == before and v["recommended_snapshot"] in builds:
                    before = v["recommended_snapshot"]
                break
        pair = _present(root, {before: builds[before], after: result}, None)
        if pair:
            event["visual_binding"] = pair.pop("_binding")
            result["visual_pair"] = pair
    except (ValueError, KeyError, TypeError, OSError, RuntimeError, ArithmeticError, IndexError) as exc:
        result["visual_pair_error"] = str(exc)


def assess_preference(root, *, pair_id, choice, view, location, reason, suggestion):
    from .session import work
    from verification.refinement.preference_policy import recommend

    if choice not in ("A", "B", "tie"):
        raise ValueError("Choose A, B or tie")
    if not all(isinstance(x, str) and x.strip() and len(x) <= 1800
               for x in (pair_id, view, location, reason, suggestion)):
        raise ValueError("Provide a pair ID, view, location, reason and suggestion in plain text")
    events = _events(root)
    for e in reversed(events):
        if "result" not in e:
            continue
        if e["op"] == "assess_preference" and e["result"]["pair_id"] == pair_id:
            raise ValueError("This pair already has a vote")
        if "visual_binding" in e:
            pair = e["result"] if e["op"] == "visual_pair" else e["result"]["visual_pair"]
            if pair["pair_id"] == pair_id:
                break
    else:
        raise ValueError("Use a visual pair from this session")
    proof = e["visual_binding"]
    w = work(root)
    if proof["current"] != w.name or proof["revision"] != revision(w):
        raise ValueError("Candidate changed. Request a fresh visual pair")
    if view not in pair["views"]:
        raise ValueError("Choose a view shown in this pair")
    image = Path(pair["image"])
    if image.resolve() != root.resolve() / "visual-pairs" / (pair_id + ".png") or digest(image.read_bytes()) != pair["image_sha256"]:
        raise ValueError("Visual comparison image changed")
    builds = _builds(events)
    before, after = proof["snapshots"]
    if any(builds[k]["build_sha256"] != sha for k, sha in proof["builds"].items()):
        raise ValueError("A compared snapshot was rebuilt. Request a fresh visual pair")
    old, new = (_load(root, builds[k])[0] for k in (before, after))
    a, b = proof["order"]
    preferred = {"A": a, "B": b, "tie": None}[choice]
    vote = "tie" if preferred is None else ("before" if preferred == before else "after")
    policy = recommend(old, new, vote)
    suggested = {"keep": before, "advance": after, "review": None}[policy["choice"]]
    return dict(
        pair_id=pair_id, image=pair["image"], image_sha256=pair["image_sha256"], joint=pair["joint"],
        before=before, after=after, labels=dict(A=a, B=b), choice=choice, view=view,
        location=location.strip(), reason=reason.strip(), suggestion=suggestion.strip(),
        preferred_snapshot=preferred, recommendation=policy, recommended_snapshot=suggested,
        scope="Advice for these two builds only. No selection, edit or physical acceptance. Select a different snapshot explicitly and verify the final design.",
    )


def recorded_votes(root, events):
    """Show what was compared even after verification creates a new candidate directory."""
    from .session import design_of, work

    votes = [e["result"] for e in events if e["op"] == "assess_preference" and "result" in e]
    if not votes:
        return []
    design, plan = design_of(work(root), read(root / "seed/constraints.json"))
    active = key(dict(design=design, plan=plan))
    for vote in votes:
        image = Path(vote["image"])
        vote["image_intact"] = (
            image.resolve() == root.resolve() / "visual-pairs" / (vote["pair_id"] + ".png")
            and image.is_file() and digest(image.read_bytes()) == vote["image_sha256"]
        )
        vote["active_recipe"] = next(
            (label for label, token in vote["labels"].items() if token == active), None
        )
    return votes
