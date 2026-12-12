"""C1 measurements inside Blender. No candidate source edits or mesh repairs."""

import json
import sys
from time import perf_counter

import bmesh
import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree


def chords(tree, start, axis, span):
    """Pair ray hits into interior intervals. Omit ambiguous grazes."""
    hits = []
    eps = max(span * 2e-6, 1e-6)
    p = start.copy()
    for _ in range(64):
        hit, _, _, _ = tree.ray_cast(p, axis, span)
        if hit is None:
            return None if len(hits) % 2 else list(zip(hits[::2], hits[1::2]))
        t = (hit - start).dot(axis)
        if hits and t <= hits[-1]:
            return None
        hits.append(t)
        p = hit + eps * axis
    return None


def reference(tree, lo, hi):
    """Fixed, stratified lines through original stock in assembly coordinates."""
    k = max(range(3), key=lambda i: hi[i] - lo[i])
    i, j = (k + 1) % 3, (k + 2) % 3
    axis = Vector((0, 0, 0))
    axis[k] = 1
    length = hi[k] - lo[k]
    lines = []
    for n in range(128):
        start = lo.copy()
        start[k] -= length * 0.1
        start[i] += (hi[i] - lo[i]) * ((n + 0.5) / 128)
        start[j] += (hi[j] - lo[j]) * ((0.38196601125 * (n + 0.5)) % 1)
        intervals = chords(tree, start, axis, length * 1.2)
        if intervals:
            lines.append((start, intervals))
    return k, axis, lines


def retention(tree, ref, lo, hi):
    """Estimate intersection/source volume, not the ratio of total volumes."""
    k, axis, lines = ref
    kept = total = count = 0
    for start, intervals in lines:
        p = start.copy()
        # Always begin outside BOTH meshes, even after a large union.
        p[k] = min(p[k], lo[k] - max(0.1, (hi[k] - lo[k]) * 0.1))
        shift = start[k] - p[k]
        now = chords(tree, p, axis, hi[k] - p[k] + 1)
        if now is None:
            continue
        count += 1
        for a, b in intervals:
            total += b - a
            kept += sum(max(0.0, min(b, d - shift) - max(a, c - shift)) for c, d in now)
    return (min(1.0, kept / total) if total and count >= 8 else None), count


def measure(obj, refs, make_ref=None):
    """Work on a detached BMesh, including the object's complete world transform."""
    bm = bmesh.new()
    try:
        bm.from_mesh(obj.data)
        bm.transform(obj.matrix_world)
        bm.normal_update()
        if not bm.verts or not bm.faces:
            return dict(
                faces=0,
                components=0,
                manifold=False,
                volume_mm3=0.0,
                bounds_mm=None,
                retention={key: (0.0, 0) for key in refs},
            )
        # Vertex connectivity is a cheap screen. Cavities can have multiple
        # boundary shells. Only C2 classifies connected material solids.
        components = 0
        for v in bm.verts:
            v.tag = False
        for v in bm.verts:
            if v.tag:
                continue
            components += 1
            v.tag = True
            stack = [v]
            while stack:
                a = stack.pop()
                for edge in a.link_edges:
                    b = edge.other_vert(a)
                    if not b.tag:
                        b.tag = True
                        stack.append(b)
        bad = [e for e in bm.edges if not e.is_manifold or not e.is_contiguous]
        bad_vertices = sum(not v.is_manifold for v in bm.verts)
        coords = [v.co for v in bm.verts]
        lo = Vector(tuple(map(min, zip(*coords))))
        hi = Vector(tuple(map(max, zip(*coords))))
        closed = not bad and not bad_vertices
        data = dict(
            faces=len(bm.faces),
            components=components,
            manifold=closed,
            bad_edges=len(bad),
            bad_vertices=bad_vertices,
            bounds_mm=[list(lo), list(hi)],
            volume_mm3=bm.calc_volume() if closed else None,
        )
        if bad:
            data["example_edge_mm"] = [list(v.co) for v in bad[0].verts]
        if closed and (make_ref or refs):
            tree = BVHTree.FromBMesh(bm)
            if make_ref:
                refs[make_ref] = reference(tree, lo, hi)
            data["retention"] = {
                key: retention(tree, ref, lo, hi) for key, ref in refs.items()
            }
        elif refs:
            data["retention"] = {key: (None, 0) for key in refs}
        return data
    finally:
        bm.free()


def uid(obj):
    return getattr(obj, "session_uid", obj.as_pointer())


class Probe:
    """Watch the real modifier operator, including aliases inside modeling helpers."""

    def __init__(self, draft=False):
        self.draft = draft
        self.refs = {}
        self.index = 0

    def asset(self, obj, name):
        refs = self.refs[uid(obj)] = {}
        try:
            measure(obj, refs, name)
        except Exception:
            # An unavailable reference must not affect the design.
            refs.clear()

    def _before(self, obj, mod, frame):
        self.index += 1
        event = dict(
            index=self.index,
            operation=mod.operation,
            solver=mod.solver,
            target=obj.name,
            modifier=mod.name,
            lines=[],
        )
        while frame and len(event["lines"]) < 6:
            if frame.f_code.co_filename == "candidate.py":
                event["lines"].append(frame.f_lineno)
            frame = frame.f_back
        refs = self.refs.setdefault(uid(obj), {})
        event["before"] = measure(obj, refs, None if refs else "@operand")
        other = mod.object
        if other is not None and other.type == "MESH":
            event["operand"] = other.name
            event["operand_bounds_mm"] = [
                list(other.matrix_world @ Vector(corner)) for corner in other.bound_box
            ]
            if mod.operation == "UNION":
                for name, ref in self.refs.get(uid(other), {}).items():
                    if name != "@operand":
                        refs.setdefault(name, ref)
        return event

    def install(self):
        # bpy.ops.object normally constructs a new submodule on each access.
        ops = bpy.ops.object
        apply = ops.modifier_apply

        def observed(*args, **kw):
            obj = bpy.context.object
            mod = obj.modifiers.get(kw.get("modifier", "")) if obj else None
            if mod is None or mod.type != "BOOLEAN":
                return apply(*args, **kw)
            start = perf_counter()
            try:
                bpy.context.view_layer.update()
                event = self._before(obj, mod, sys._getframe(1))
            except Exception as exc:
                event = dict(
                    index=self.index, operation=mod.operation, error=type(exc).__name__
                )
            before = perf_counter() - start
            try:
                result = apply(*args, **kw)
            except Exception:
                event["operator_error"] = True
                self.emit(event)
                raise
            start = perf_counter()
            try:
                event["finished"] = "FINISHED" in result
                event["after"] = measure(obj, self.refs.get(uid(obj), {}))
            except Exception as exc:
                event["error"] = type(exc).__name__
            event["probe_ms"] = round((before + perf_counter() - start) * 1000, 3)
            if self.draft and self.collapsed_union(event):
                event["stopped"] = True
                self.emit(event)
                raise RuntimeError(
                    "C1 stopped: source UNION collapsed into empty or planar geometry"
                )
            self.emit(event)
            return result

        for attr in ("poll", "idname", "get_rna_type"):
            if hasattr(apply, attr):
                setattr(observed, attr, getattr(apply, attr))
        ops.modifier_apply = observed
        bpy.ops.object = ops

    @staticmethod
    def collapsed_union(event):
        # A union cannot flatten a volumetric input. Do not stop for a cut,
        # separate shells, a temporary topology error, or a sampled ratio.
        before = event.get("before", {})
        after = event.get("after", {})
        if (
            event.get("operation") != "UNION"
            or not event.get("finished")
            or not before.get("volume_mm3")
            or not after
            or not any(k != "@operand" for k in before.get("retention", {}))
        ):
            return False
        if not after["faces"]:
            return True
        lo, hi = after["bounds_mm"]
        return any(a == b for a, b in zip(lo, hi))

    def pending(self, obj):
        # Do not apply an unapplied stack or change the exported object.
        mods = [m for m in obj.modifiers if m.type == "BOOLEAN" and m.show_viewport]
        if not mods:
            return
        self.index += 1
        event = dict(
            index=self.index, operation="STACK", target=obj.name, pending=len(mods)
        )
        try:
            refs = self.refs.setdefault(uid(obj), {})
            event["before"] = measure(obj, refs, None if refs else "@operand")
            evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
            event["after"] = measure(evaluated, refs)
        except Exception as exc:
            event["error"] = type(exc).__name__
        self.emit(event)

    @staticmethod
    def emit(event):
        try:
            print(
                "AA_BOOLEAN",
                json.dumps(event, allow_nan=False, separators=(",", ":")),
                flush=True,
            )
        except (ValueError, TypeError):
            print("AA_BOOLEAN", '{"error":"invalid_measurement"}', flush=True)
