"""Check travel and stops in the original rigid grouping, along one signed axis.

All excursions use unwrapped coordinates. A blocked pose bounds the first stop
along this nominal path only. Coupled bypass and operational loads need other
tests. Contact may be unresolved. Never count a free endpoint across a barrier.
"""
from fractions import Fraction
import math

import numpy as np
import trimesh

from .finite_motion.paths import rest_issues
from .finite_motion.sliding import box_bounds, exact
from .solids import SurfaceDistances, unit


_SCOPE = ("Prescribed axis only, child subtree rigid, all other parts seated. "
          "No bound on coupled bypass, elastic motion or operating loads.")
_EPS = 1e-6  # numerical separation margin in mm, independent of travel tolerance


def _interval(raw, tolerance=False):
    a, b = map(float, raw)
    bad = min(a, b) < 0 if tolerance else a > b
    if bad or not (math.isfinite(a) and math.isfinite(b)):
        raise ValueError("Invalid limits or endpoint tolerances")
    return [a, b]


def _box_window(box_a, box_b, velocity):
    """Exact open interval of penetration for translating axis-aligned boxes."""
    lo, hi = None, None
    for a, b, c, d, v in zip(*box_a, *box_b, velocity):
        if not v:
            if b <= c or d <= a:
                return None
            continue
        x, y = sorted(((c-b)/v, (d-a)/v))
        lo = x if lo is None else max(x, lo)
        hi = y if hi is None else min(y, hi)
    return (lo, hi) if lo < hi else None


class _Axis:
    def __init__(self, j, moving, meshes, bodies, distances, refine):
        self.slide = j["type"] == "prismatic"
        self.axis = unit(j["axis"])
        self.pivot = np.asarray(j["origin_mm"], float)
        if self.pivot.shape != (3,) or not np.isfinite(self.pivot).all():
            raise ValueError("Invalid joint origin")
        self.bodies, self.distances = bodies, distances
        self.refine = refine
        self.pairs = [(a, b) for a in sorted(moving) for b in sorted(set(bodies)-moving)]
        if not self.pairs:
            raise ValueError("Need a moving group and a fixed group")
        self.speed = {
            a: 1. if self.slide else float(np.max(np.linalg.norm(
                np.cross(meshes[a].vertices-self.pivot, self.axis), axis=1)))
            for a in moving
        }
        self.queries = 0
        self.boxes = {}
        if self.slide:
            for n, mesh in meshes.items():
                box = box_bounds(mesh)
                if box is None:
                    self.boxes = {}
                    break
                self.boxes[n] = tuple(map(exact, box))
            self.projections = {n: mesh.vertices @ self.axis for n, mesh in meshes.items()}

    def pose(self, q):
        if self.slide:
            return trimesh.transformations.translation_matrix(q*self.axis)
        return trimesh.transformations.rotation_matrix(q, self.axis, self.pivot)

    def horizon(self, limit, sign, tol):
        if not self.slide:
            return math.tau
        # Past the last projected part there can be no more slider obstacles.
        end = max(float((sign*self.projections[b]).max() -
                        (sign*self.projections[a]).min()) for a, b in self.pairs)
        return max(tol, end-sign*limit, 0.) + 1.

    def _boxes(self, q, sign, length):
        end = Fraction(length)
        found = []
        for a, b in self.pairs:
            window = _box_window(self.boxes[a], self.boxes[b], exact(sign*self.axis))
            if window is None:
                continue
            x, y = (t-sign*Fraction(q) for t in window)
            if max(x, 0) < min(y, end):
                found.append((max(x, Fraction(0)), min(y, end), a, b))
        if not found:
            return dict(clear_extra=length, blocked_extra=None, blocking_pair=None,
                        stop_extra=None, complete=True, method="exact_box_slabs")
        contact, end, a, b = min(found)
        # Keep the open interval witness separate from first contact.
        reach = float(contact)
        if Fraction(reach) > contact:
            reach = math.nextafter(reach, -math.inf)
        upper = float(contact)
        if Fraction(upper) < contact:
            upper = math.nextafter(upper, math.inf)
        return dict(clear_extra=reach, stop_extra=upper,
                    blocked_extra=float((contact+end)/2), blocking_pair=[a, b],
                    complete=False, method="exact_box_slabs")

    def sweep(self, q, sign, length, tol=None):
        """Bracket first obstruction without assuming collisions are monotone.

        A midpoint distance certificate extends only the connected clear prefix.
        Any positive overlap ahead bounds that prefix, even across unresolved
        contact. A small interval or depleted budget never certifies separation.
        """
        if self.boxes:
            return self._boxes(q, sign, length)
        peak = self.queries + (32768 if self.refine else 2048)
        resolution = .01 if self.slide else math.radians(.02)
        clear, block, pair = 0., None, None
        samples = {}
        overlap_queries = 0

        def room(t):
            # Radius of a surface-separated interval in joint coordinates.
            # This excludes containment only when connected to a clear start.
            nonlocal block, pair, overlap_queries
            if t in samples:
                return samples[t]
            pose = self.pose(q + sign*t)
            radius = math.inf
            for a, b in self.pairs:
                if self.queries >= peak:
                    return 0.
                self.queries += 1
                x, y = self.bodies[a], self.bodies[b]
                gap = self.distances.gap(x, y, pose)
                if gap <= _EPS:
                    if overlap_queries >= 96:
                        return 0.
                    overlap_queries += 1
                    hit = x.transform(pose[:3]) ^ y
                    if (hit.status().name == "NoError" and float(hit.volume()) > 1e-7
                            and (block is None or t < block)):
                        block, pair = t, [a, b]
                        break
                    radius = 0.
                else:
                    radius = min(radius, (gap-_EPS)/self.speed[a])
            samples[t] = 0. if block == t else radius
            return samples[t]

        # Independently sample for obstructions beyond ambiguous first contact.
        # Include the actual tolerance boundary and a strictly larger excursion.
        cuts = {length}
        if tol is not None:
            cuts.update([min(length, tol), min(length, tol+resolution)])
            cuts.update(length/2**k for k in range(1, 11))
            # Probe immediately outside a touching stop. A collision gives
            # an upper bracket, never an assertion of exactly zero overrun.
            if self.slide:
                cuts.add(min(length, resolution / 10))
        for t in sorted(cuts):
            if t > 0 and (block is None or t < block):
                room(t)
        stack = [(0., length, 0)]
        unresolved = False
        while stack and self.queries < peak and overlap_queries < 96:
            a, b, depth = stack.pop()
            if block is not None and a >= block:
                continue
            if tol is not None:
                decided = clear > tol or (block is not None and block <= tol)
                if decided and (not self.refine or
                                (block is not None and block-clear <= resolution)):
                    break
            mid = (a+b)/2
            radius = room(mid)
            if radius > (b-a)/2:
                if a == clear:
                    clear = b
                continue
            if depth >= 29 or mid in (a, b):
                unresolved = True
                continue
            # After the first unresolved interval only the upper bound can improve.
            if unresolved and b-a <= resolution and (tol is None or not a <= tol < b):
                continue
            stack.extend(((mid, b, depth+1), (a, mid, depth+1)))
        return dict(clear_extra=clear, blocked_extra=block, blocking_pair=pair,
                    stop_extra=None, complete=clear == length and block is None,
                    method="midpoint_surface_gap", budget_exhausted=self.queries >= peak or overlap_queries >= 96)

    def coverage(self, lo, hi, known, continuous):
        if continuous:
            if hi-lo >= math.tau and known == "pass":
                return "pass", []
            lo, hi = 0., math.tau
        elif known == "pass" and lo <= 0 <= hi:
            return "pass", []
        if known == "fail":
            return "fail", []
        legs = []
        for end in (min(0., lo), max(0., hi)):
            if end:
                result = self.sweep(0., 1 if end > 0 else -1, abs(end))
                legs.append(dict(end=end, **result))
        if any(r["blocked_extra"] is not None for r in legs):
            return "fail", legs
        return ("pass" if all(r["complete"] for r in legs) else "unknown"), legs

    def endpoint(self, limit, sign, tolerance):
        extent = self.horizon(limit, sign, tolerance)
        result = self.sweep(limit, sign, extent, tolerance)
        clear = result["clear_extra"]
        stop = result["stop_extra"]
        upper = stop if stop is not None else result["blocked_extra"]
        if result["complete"]:
            # Repeat a clear period, or continue past the last projected solid.
            clear = max(clear, tolerance + (1. if self.slide else math.tau))
            result.update(clear_extra=clear, unrestricted=True)
        if clear > tolerance:
            state, reason = "fail", "reachable_overtravel"
        elif upper is not None and upper <= tolerance:
            state, reason = "pass", "nominal_stop_within_tolerance"
        else:
            state, reason = "unknown", "unresolved_stop"
        return dict(limit=limit, tolerance=tolerance, status=state, reason=reason,
                    replay=[0., limit, limit + sign*clear], **result)


def _group(j, joints, owners):
    links = {j["child"]}
    while True:
        more = {x["child"] for x in joints if x["parent"] in links} - links
        if not more:
            break
        links.update(more)
    if j["parent"] in links or not {j["parent"], j["child"]} <= set(owners.values()):
        raise ValueError("Invalid subtree or missing incident link")
    return {n for n, link in owners.items() if link in links}


def check_range(meshes, owners, source, bodies, distances, motions, policies=None, *, refine=True):
    """Report nominal reach and stop brackets. Angles are radians, slides mm.

    motions is the host's check_motion output on these same bodies. Only a
    complete prescribed pass spanning the seat can replace a repeated sweep.
    """
    known = motions if isinstance(motions, dict) else {
        r["joint"]: r["status"] for r in (motions or []) if "joint" in r
        and r.get("stage", "motion") == "motion"
    }
    distances = distances or SurfaceDistances()
    rows = []
    missing = set(meshes) != set(bodies) or set(owners) != set(meshes)
    issues = [] if missing else rest_issues(bodies)
    linked = {r["joint"]:r for r in motions or [] if isinstance(r, dict)
              and r.get("stage") == "motion" and r.get("mechanism")}
    for j in source["joints"]:
        if j["type"] == "fixed":
            continue
        name, kind = j["name"], j["type"]
        policy = (policies or {}).get(name, {})
        mode = policy.get("mode", "continuous" if kind == "continuous" else "bounded")
        row = dict(stage="motion_range", joint=name, status="unknown", coverage="unknown",
                   lower=None, upper=None, unit="mm" if kind == "prismatic" else "rad",
                   required=None, mode=mode, full_turn=False, scope=_SCOPE)
        rows.append(row)
        try:
            lo, hi = row["required"] = _interval(j["limits"])
            tol = row["tolerance"] = _interval(policy.get("tolerance", [0., 0.]), True)
            if (kind not in ("revolute", "continuous", "prismatic")
                    or mode not in ("bounded", "continuous", "coverage_only")
                    or (mode == "continuous") != (kind == "continuous")):
                raise ValueError("Invalid joint kind or range mode")
            if missing:
                row["reason"] = "missing_parts"
                continue
            if name in linked:
                evidence = linked[name]
                coverage = evidence["status"]
                # An isolated sweep cannot certify stops in an operating loop.
                status = coverage if mode == "coverage_only" or coverage == "fail" else "unknown"
                row.update(mechanism=evidence["mechanism"], role=evidence["role"],
                           driver=evidence["driver"], coverage=coverage, status=status,
                           reason=evidence["reason"], scope=evidence["scope"])
                continue
            moving = _group(j, source["joints"], owners)
            row["moving"] = sorted(moving)
            # Only a pair straddling the moving-group boundary changes its
            # relative pose. Preserve any internal conflicts as assembly evidence.
            internal, crossing = [], []
            for issue in issues:
                a, b = issue["parts"]
                (crossing if (a in moving) != (b in moving) else internal).append(issue)
            if internal:
                row["internal_rest_issues"] = internal
                row["conditional_on_seating"] = True
            if crossing:
                row.update(reason="ambiguous_or_invalid_rest", rest_issues=crossing)
                continue
            axis = _Axis(j, moving, meshes, bodies, distances, refine)
            cov, approach = axis.coverage(lo, hi, known.get(name), mode == "continuous")
            row.update(coverage=cov, coverage_sweeps=approach, status=cov,
                       full_turn=kind != "prismatic" and cov == "pass" and
                       (mode == "continuous" or hi-lo >= math.tau))
            if cov == "pass" and mode == "bounded":
                lower = row["lower"] = axis.endpoint(lo, -1, tol[0])
                # If one uninterrupted sweep completed a revolution, rigid
                # periodicity supplies the other direction without redoing it.
                if kind == "revolute" and lower["complete"]:
                    upper = dict(limit=hi, tolerance=tol[1], clear_extra=0.,
                                 complete=True, method="periodic_extension")
                else:
                    upper = axis.endpoint(hi, 1, tol[1])
                row["upper"] = upper
                span = hi-lo+lower["clear_extra"]+upper["clear_extra"]
                if kind == "revolute" and span >= math.tau:
                    if any(r.get("blocked_extra") is not None for r in (lower, upper)):
                        raise ValueError("Inconsistent periodic travel and blocking evidence")
                    row["full_turn"] = True
                    for sign, side in ((-1, lower), (1, upper)):
                        side.update(status="fail", reason="reachable_full_turn",
                                    unrestricted=True, blocked_extra=None,
                                    blocking_pair=None, stop_extra=None)
                        # Repeat a proven period, independent of where the
                        # frozen stop tolerance happens to fall.
                        side["clear_extra"] = math.tau * (1 + math.floor(side["tolerance"] / math.tau))
                        side["replay"] = [0., side["limit"], side["limit"] + sign*side["clear_extra"]]
                states = (lower["status"], upper["status"])
                row["status"] = ("fail" if "fail" in states else
                                 "unknown" if "unknown" in states else "pass")
            elif cov != "pass":
                row["reason"] = "prescribed_path_blocked" if cov == "fail" else "coverage_unresolved"
            row["distance_queries"] = axis.queries
        except (KeyError, TypeError, ValueError, IndexError, ArithmeticError, RuntimeError) as exc:
            # Endpoint analysis can be unresolved even after coverage was proved.
            row.update(status="unknown", reason=str(exc))
    return rows
