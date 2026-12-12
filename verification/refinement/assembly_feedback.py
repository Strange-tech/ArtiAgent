"""Localize rigid insertion failures. No elasticity or retention verdicts here."""

import numpy as np
import manifold3d as md
from verification.solids import solid, unit, SurfaceDistances
from verification.connector_retention import withdraw


def straight_order(bodies, steps, budget=90):
    """Peel any free part. Removing an obstacle can only enable remaining straight exits."""
    axes = [*np.eye(3), *-np.eye(3)]
    directions = []
    for a in [-unit(s["insert"]) for s in steps if "insert" in s] + axes:
        if not any(np.linalg.norm(a - b) < 1e-10 for b in directions):
            directions.append(a)
    left = list(bodies)
    exits = []
    count = 0
    distances = SurfaceDistances()

    def finish(state, **kw):
        return dict(
            state=state,
            remaining=left.copy(),
            exits=exits,
            rays=count,
            directions=[a.tolist() for a in directions],
            **kw,
        )

    while len(left) > 1:
        unresolved = False
        chosen = None
        blocked = {}
        for name in reversed(left):
            others = [b for b in left if b != name]
            blocked[name] = []
            for a in directions:
                if count >= budget:
                    return finish("unknown", reason="ray budget exhausted")
                hit = withdraw(name, a, others, bodies, distances)
                count += 1
                if hit["state"] == "clear":
                    chosen = dict(part=name, insert=(-a).tolist())
                    break
                unresolved |= hit["state"] == "unknown"
                blocked[name].append(hit.get("obstacle"))
            if chosen:
                break
        if not chosen:
            return finish(
                "unknown" if unresolved else "blocked_on_tested_rays",
                obstacles_by_direction=blocked,
            )
        left.remove(chosen["part"])
        exits.append(chosen)
    return finish("candidate", assembly=[dict(part=left[0]), *reversed(exits)])


def split_geometry(moving, fixed):
    """Necessary span condition for two lobes closing by translation only.

    Only report a hole the moving section actually enters. Treat islands within
    the opening as free for this conservative width test. No elastic model.
    """
    lobes = moving.decompose()
    if len(lobes) != 2:
        return None
    centers = [np.array(c.bounds()).reshape(2, 2).mean(0) for c in lobes]
    delta = centers[1] - centers[0]
    if np.linalg.norm(delta) < 1e-6:
        return None
    d = delta / np.linalg.norm(delta)
    along = [np.vstack(c.to_polygons()) @ d for c in lobes]
    if along[0].max() >= along[1].min():
        return None
    across = np.array([-d[1], d[0]])
    matches = []
    for loop in fixed.to_polygons():
        if (
            loop[:, 0] @ np.roll(loop[:, 1], -1) - loop[:, 1] @ np.roll(loop[:, 0], -1)
        ) >= 0:
            continue
        opening = md.CrossSection([loop[::-1]])
        if all((opening ^ c).area() > 1e-7 for c in lobes):
            matches.append(loop)
    if len(matches) != 1:
        return None
    return lobes, d, across, matches[0], float(along[1].min() - along[0].max())


def trim_section(moving, fixed, margin_mm=0.15):
    """Explore local cuts in one plane. Maximize remaining projected lip area.
    The margin is a sensitivity setting. No snap travel is certified.
    """
    if not np.isfinite(margin_mm) or margin_mm <= 0:
        raise ValueError("Positive margin required")
    parts = split_geometry(moving, fixed)
    if parts is None:
        return None
    lobes, d, _, loop, gap = parts
    aperture = md.CrossSection([loop[::-1]]) - fixed
    inner = aperture.offset(-margin_mm)
    if gap <= margin_mm or inner.is_empty():
        return None
    best = None
    for displacement in np.linspace((gap - margin_mm) / 64, (gap - margin_mm) / 2, 32):
        cut = []
        pressed = []
        for i, c in enumerate(lobes):
            shift = d * displacement * (1 - 2 * i)
            kept = c ^ inner.translate((-shift).tolist())
            cut.append(kept)
            pressed.append(kept.translate(shift.tolist()))
        if any(len(c.decompose()) != 1 or (c ^ fixed).area() <= 1e-6 for c in cut):
            continue
        if any((c - inner).area() > 1e-6 for c in pressed):
            continue
        if (pressed[0] ^ pressed[1]).area() > 1e-6:
            continue
        relaxed = cut[0] + cut[1]
        squeezed = pressed[0] + pressed[1]
        lip = (relaxed ^ fixed).area()
        meta = dict(
            margin_mm=margin_mm,
            shift_per_side_mm=float(displacement),
            original_lip_mm2=(moving ^ fixed).area(),
            remaining_lip_mm2=lip,
            removed_mm2=moving.area() - relaxed.area(),
            pressed_overlap_mm2=(squeezed ^ fixed).area(),
            scope="One sampled section only. The same provisional margin is reserved at the wall and between lobes. Lip area is projected overlap on release, not retention strength. Verify the full tip, flexure and assembly separately.",
        )
        if best is None or lip > best[0]["remaining_lip_mm2"]:
            best = (meta, relaxed, squeezed)
    return best


def split_screen(moving, fixed):
    parts = split_geometry(moving, fixed)
    if parts is None:
        return None
    _, d, across, loop, _ = parts
    width = float(np.ptp(np.vstack(moving.to_polygons()) @ across))
    hole = float(np.ptp(loop @ across))
    return dict(
        assumed_closure_uv=d.tolist(),
        transverse_uv=across.tolist(),
        tip_span_mm=width,
        opening_span_mm=hole,
        excess_mm=width - hole,
        conclusion="translation_alone_too_wide"
        if width > hole + 1e-5
        else "inconclusive",
        scope="Only for this opening, fixed orientation and two lobes translating along their center line. Bending, twist, force and recovery untested.",
    )


def sections(bodies, event):
    frame = np.array(event["section_frame"])
    trans = np.column_stack([frame, np.zeros(3)])
    a = bodies[event["part"]].translate(event["offset_mm"]).transform(trans)
    b = bodies[event["obstacle"]].transform(trans)
    return a.slice(event["plane_mm"]), b.slice(event["plane_mm"])


def obstruction(bodies, row):
    """A colliding C2 sample, not necessarily first contact. Slice through actual overlap."""
    axis = -unit(row["insertion"])
    offset = axis * row["travel_mm"]
    a = bodies[row["part"]].translate(offset.tolist())
    b = bodies[row["obstacle"]]
    hit = a ^ b
    if hit.is_empty() or hit.volume() <= 1e-7:
        return None
    u = np.eye(3)[np.argmin(abs(axis))]
    u = unit(u - np.dot(u, axis) * axis)
    frame = np.stack([u, np.cross(axis, u), axis])
    inter = hit.transform(np.column_stack([frame, np.zeros(3)]))
    lo, hi = np.array(inter.bounding_box()).reshape(2, 3)[:, 2]
    candidates = np.linspace(lo, hi, 35)[1:-1]
    t = max(candidates, key=lambda z: inter.slice(z).area())
    event = dict(
        part=row["part"],
        obstacle=row["obstacle"],
        offset_mm=offset.tolist(),
        overlap_box_mm=list(hit.bounding_box()),
        overlap_mm3=hit.volume(),
        section_frame=frame.tolist(),
        plane_mm=float(t),
    )
    moving, fixed = sections(bodies, event)
    event["section_overlap_mm2"] = (moving ^ fixed).area()
    event["split_screen"] = split_screen(moving, fixed)
    if event["split_screen"] and event["split_screen"]["excess_mm"] > 1e-5:
        trials = [trim_section(moving, fixed, m) for m in (0.10, 0.15, 0.20)]
        event["section_options"] = [
            dict(margin_mm=m, state="no_sample") if t is None else t[0]
            for m, t in zip((0.10, 0.15, 0.20), trials)
        ]
    return event


def access_options(steps, failed, meshes, bodies):
    """Test side access at the actual thread release pose, keeping the seated order."""
    from verification.thread_motion import screw_path
    from verification.routes import replay

    installed = []
    out = []
    distances = SurfaceDistances()
    for step in steps:
        name = step["part"]
        row = next((x for x in failed if x.get("part") == name), None)
        if row is not None and installed:
            current = dict(bodies)
            item = dict(part=name, state="unknown", tested=0)
            out.append(item)
            if "thread" in step:
                if row.get("helical_findings") != []:
                    item["reason"] = (
                        "Resolve the helical segment before changing the approach."
                    )
                    installed.append(name)
                    continue
                _, pose, _ = screw_path(step, meshes[name].vertices)
                current[name] = bodies[name].transform(pose(1)[:3])
                item["release_transform"] = pose(1).tolist()
            for axis in (*np.eye(3), *-np.eye(3)):
                route = dict(segments=[], exit=axis.tolist())
                result = replay(name, route, installed, current, distances)
                item["tested"] += 1
                if result["state"] == "clear":
                    item.update(
                        state="candidate",
                        approach_direction=(-axis).tolist(),
                        proposed_step=dict(step, route=route),
                        next_action="Keep the insert axis and thread unchanged. Replace the assembly step with proposed_step, then recompile and verify the complete sequence.",
                    )
                    break
            if item["state"] == "unknown":
                item["reason"] = (
                    "No clear coordinate ray at release. Try order with multi-stage search."
                )
        installed.append(name)
    return out


def diagnose(report, meshes, plan):
    failed = [
        r
        for r in report.get("checks", [])
        if r.get("stage") == "assembly" and r.get("status") == "fail"
    ]
    if not failed:
        return None
    scope = (
        "Rigid straight exits only, one part at a time from the seated pose. "
        "Recheck any proposed order with C2. A blocked ray does not rule out bending or a detour. "
        "Coordinates locate a collision sample, not the first contact. Do not remove a retaining lip just to clear insertion."
    )
    steps = plan.get("assembly", [])
    if not steps or any("part" not in s for s in steps):
        return dict(scope=scope, state="unsupported_path")
    if any("print_with" in s for s in steps):
        return dict(
            state="unknown",
            scope="Loose-part order search cannot separate co-printed units. Replay complete units.",
        )
    bodies = {n: solid(m) for n, m in meshes.items()}
    if any("thread" in s or "route" in s for s in steps):
        return dict(
            scope="One part at a time in the declared order. Check straight access after reversing any thread to its released pose. A clear approach alone does not establish assembly, tool access or retention.",
            access=access_options(steps, failed, meshes, bodies),
        )
    events = []
    for r in failed:
        if r.get("travel_mm") is None or "insertion" not in r:
            continue
        event = obstruction(bodies, r)
        if event:
            events.append(event)
    return dict(scope=scope, order=straight_order(bodies, steps), collisions=events)
