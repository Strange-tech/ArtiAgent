"""Continuous numerical checks for a child and optional independent hardware.

Steps use world rotation vectors and linear motion of *each group's current
pivot*, as in paths.transform. Contact normals are search hints only. Accept
an edge only if all moving pairs pass a swept separation or translation test.
"""
from itertools import combinations

import fcl
import numpy as np

from ..solids import SurfaceDistances, path_check, solid
from .paths import EPS, Exhausted, rest_issues, transform, vec
from .sliding import boxes, exact

I = np.eye(4)
ZERO = np.zeros(3)


def _delta(step, group):
    s = step.get(group)
    return (vec(s["rotvec_rad"]), vec(s["shift_mm"])) if s else (ZERO, ZERO)


def _tf(pose):
    return fcl.Transform(pose[:3, :3].copy(), pose[:3, 3].copy())


def _patch_models(mesh):
    # Retain multiple opposing constraints even when both surfaces belong to
    # the same part pair (e.g. opposite sides of a single cylindrical bore).
    normals = mesh.face_normals
    axis = np.argmax(abs(normals), axis=1)
    labels = 2 * axis + (normals[np.arange(len(axis)), axis] < 0)
    for label in np.unique(labels):
        faces = mesh.faces[labels == label]
        ids, remap = np.unique(faces.ravel(), return_inverse=True)
        model = fcl.BVHModel()
        model.beginModel(len(faces), len(ids))
        model.addSubModel(np.asarray(mesh.vertices[ids], float),
                          np.asarray(remap.reshape(-1, 3), np.int32))
        model.endModel()
        yield model


class MultiScene:
    """An accepted path starts at rest. check() assumes its start is reachable."""

    def __init__(self, meshes, moving, pivot, budget, connector=None, depth=16):
        self.p = vec(pivot)
        self.meshes = meshes
        self.connector = connector
        self.moving = sorted(set(moving) - {connector})
        self.fixed = sorted(set(meshes) - set(self.moving) - {connector})
        if not self.moving or not self.fixed or not set(self.moving) <= meshes.keys():
            raise ValueError("Need valid moving and grounded groups")
        if connector is not None and connector not in meshes:
            raise ValueError("Unknown independent connector")
        self.groups = {a: "child" for a in self.moving}
        if connector is not None:
            self.groups[connector] = "connector"
        self.groups.update({a: "fixed" for a in self.fixed})
        self.pairs = [(a, b) for a, b in combinations(self.groups, 2)
                      if self.groups[a] != self.groups[b]]
        self.bodies = {k: solid(m) for k, m in meshes.items()}
        self.issues = rest_issues(self.bodies)
        self.calls, self.budget, self.depth = 0, budget, depth
        self.box_pairs = 0
        dist = SurfaceDistances()
        self.models = {k: dist.model(b) for k, b in self.bodies.items()}
        self._patches = {}
        self._boxes = {}
        self._enclosed = set()
        self._vectors = {}
        self._radius = {}
        self._contact_cache = {}
        self._replayed = {}
        self._replay_distances = SurfaceDistances()
        for k, m in meshes.items():
            raw = boxes(m)
            if raw is None:
                self._enclosed.add(k)
            self._boxes[k] = [(exact(a), exact(b)) for a,b in (raw or [m.bounds])]
            self._vectors[k] = np.asarray(m.vertices, float) - self.p
            self._radius[k] = np.linalg.norm(self._vectors[k], axis=1).max()

    def rest(self):
        return {g: I.copy() for g in dict.fromkeys(self.groups.values()) if g != "fixed"}

    def move(self, start, step, t=1.0):
        if not step.keys() <= start.keys():
            raise ValueError("Unrecognized moving group")
        return {g: transform(pose, self.p, step[g], t) if g in step else pose
                for g, pose in start.items()}

    def _poses(self, state, a, b):
        return state.get(self.groups[a], I), state.get(self.groups[b], I)

    def _distance(self, a, b, A, B, patch=None):
        if self.calls >= self.budget:
            raise Exhausted
        self.calls += 1
        x = fcl.CollisionObject(self.models[a] if patch is None else patch, _tf(A))
        y = fcl.CollisionObject(self.models[b], _tf(B))
        r = fcl.DistanceResult()
        d = fcl.distance(x, y, fcl.DistanceRequest(enable_nearest_points=True), r)
        if not np.isfinite(d) or d >= np.finfo(float).max:
            raise ValueError("Invalid surface distance")
        row = dict(parts=[a,b], groups=[self.groups[a],self.groups[b]],
                   gap_mm=max(0.,float(d)))
        if d > EPS:
            p,q = map(vec,r.nearest_points)
            length = np.linalg.norm(p-q)
            if abs(length-d) < max(EPS,1.e-5*d):
                row.update(moving_mm=p.tolist(), fixed_mm=q.tolist(),
                           normal=((p-q)/length).tolist())
        return row

    def contacts(self, state):
        key = tuple((g, np.asarray(t).tobytes()) for g,t in sorted(state.items()))
        if key in self._contact_cache:
            return self._contact_cache[key]
        rows = []
        for a,b in self.pairs:
            A,B = self._poses(state,a,b)
            rows.append(self._distance(a,b,A,B))
        for row in rows.copy():
            if row["gap_mm"] > min(r["gap_mm"] for r in rows) + 2.0:
                continue
            a,b = row["parts"]
            A,B = self._poses(state,a,b)
            if a not in self._patches:
                self._patches[a] = list(_patch_models(self.meshes[a]))
            for patch in self._patches[a]:
                hint = self._distance(a,b,A,B,patch)
                if "normal" in hint and hint["gap_mm"] <= row["gap_mm"] + 2.0:
                    if not any(r["parts"] == hint["parts"] and "normal" in r
                               and np.dot(r["normal"],hint["normal"]) > 0.995
                               and np.linalg.norm(np.subtract(r["moving_mm"],hint["moving_mm"])) < 0.01
                               for r in rows):
                        rows.append(hint)
        rows.sort(key=lambda r:r["gap_mm"])
        self._contact_cache[key] = rows
        return rows

    def _translation(self, a,b,A,B,da,db, independent):
        """Exact open interior overlap for translations, including simultaneous slides.

        For arbitrary solids, absence of overlap of outer boxes suffices. Overlap
        of outer boxes says nothing, so fall back to triangle distances.
        """
        if not (np.array_equal(A[:3,:3],I[:3,:3]) and np.array_equal(B[:3,:3],I[:3,:3])):
            return None
        offset = tuple(x-y for x,y in zip(exact(A[:3,3]),exact(B[:3,3])))
        shift = tuple(x-y for x,y in zip(exact(da),exact(db)))
        for lo,hi in self._boxes[a]:
            for low,high in self._boxes[b]:
                self.box_pairs += 1
                enter,leave = 0,1
                for i,d in enumerate(shift):
                    left = low[i]-hi[i]-offset[i]
                    right = high[i]-lo[i]-offset[i]
                    if d:
                        t,u = sorted((left/d,right/d))
                        enter,leave = max(enter,t),min(leave,u)
                    elif not left < 0 < right:
                        break
                    if enter >= leave:
                        break
                else:
                    if independent and not self._enclosed.intersection((a,b)):
                        return "blocked"
                    return None
        return "clear"

    def _speed(self,a,b,A,B,wa,da,wb,db):
        # The distance changes no faster than the sum of the two maximum
        # rotational speeds plus their *relative* pivot translation.
        ua,ub = np.linalg.norm(wa),np.linalg.norm(wb)
        translation = np.linalg.norm(da-db)
        if ua and ub:
            return translation + ua*self._radius[a] + ub*self._radius[b]
        if not ua and not ub:
            return translation
        # With only one rotating body, either frame yields a valid Lipschitz
        # bound. In its co-rotating frame, fixed pin material can have a much
        # smaller radius than e.g. the end of a long arm. Relative pivot drift
        # is linear so the largest radial norm occurs at an endpoint.
        if not ua:
            a,b,A,B,wa,da,db = b,a,B,A,wb,db,da
        world = np.linalg.norm(np.cross(self._vectors[a],A[:3,:3].T@wa),axis=1).max()
        delta = (B[:3,:3]-A[:3,:3])@self.p + B[:3,3]-A[:3,3]
        verts = self._vectors[b]@B[:3,:3].T + delta
        relative = max(np.linalg.norm(np.cross(verts+v,wa),axis=1).max()
                       for v in (ZERO,db-da))
        return translation + min(world,relative)

    def _active(self,start,step,independent=False):
        if set(start) != set(self.rest()) or not step.keys() <= start.keys():
            raise ValueError("Invalid state or step groups")
        for a,b in self.pairs:
            wa,da = _delta(step,self.groups[a])
            wb,db = _delta(step,self.groups[b])
            A,B = self._poses(start,a,b)
            if np.array_equal(A,B) and np.array_equal(wa,wb) and np.array_equal(da,db):
                continue  # Identical rigid motion, including rotations.
            sliding = None
            if not np.any(wa) and not np.any(wb):
                if np.array_equal(da,db):
                    continue  # Pair's relative pose is unchanged.
                sliding = self._translation(a,b,A,B,da,db,independent)
            speed = self._speed(a,b,A,B,wa,da,wb,db)
            yield a,b,sliding,speed

    def check(self,start,step):
        if self.issues:
            return dict(status="unknown",reason="invalid_rest",near=None)
        near = None
        minimum = float("inf")
        for a,b,sliding,speed in self._active(start,step):
            if sliding == "clear":
                minimum = 0.
                continue
            todo = [(0.,1.,0)]
            while todo:
                lo,hi,depth = todo.pop()
                t = (lo+hi)/2
                hit = self._distance(a,b,*self._poses(self.move(start,step,t),a,b))
                hit["t"] = t
                if near is None or hit["gap_mm"] < near["gap_mm"]:
                    near = hit
                lower = hit["gap_mm"]-speed*(hi-lo)/2
                if lower > EPS:
                    minimum = min(minimum,lower)
                elif hit["gap_mm"] <= EPS or depth >= self.depth:
                    return dict(status="unknown",reason="contact_or_unresolved",
                                interval=[lo,hi],near=hit)
                else:
                    todo.extend([(lo,t,depth+1),(t,hi,depth+1)])
        return dict(status="clear",gap_lower_mm=float(minimum) if np.isfinite(minimum) else None,
                    near=near)

    def recheck(self,path):
        """Recompute from rest, using pair-relative sweeps and endpoint booleans.

        Replay has an independent distance budget. No tree nodes, search
        certificates, cached contacts or virtual-joint constraints are trusted.
        """
        if self.issues or not path:
            return dict(status="unknown",rest_issues=self.issues)
        start = self.rest()
        distances = self._replay_distances
        pairs = slides = 0
        for i,step in enumerate(path):
            for a,b,sliding,speed in self._active(start,step,independent=True):
                pairs += 1
                key=(a,b,*(v.tobytes() for v in self._poses(start,a,b)),
                     *(tuple(map(tuple,_delta(step,self.groups[g]))) for g in (a,b)))
                if key in self._replayed:
                    continue
                if sliding:
                    slides += 1
                    if sliding != "clear":
                        return dict(status=sliding,segment=i,parts=[a,b])
                    continue

                def relative(t):
                    A,B = self._poses(self.move(start,step,t),a,b)
                    return np.linalg.inv(B)@A

                status,t = path_check(self.bodies[a],self.bodies[b],relative,speed,
                                      depth=18,budget=65536,distances=distances)
                if status != "clear":
                    return dict(status=status,segment=i,parts=[a,b],fraction=t)
                self._replayed[key] = True
            start = self.move(start,step)
        return dict(status="clear",pairs=pairs,sliding_pairs=slides,
                    pose={g:t.tolist() for g,t in start.items()})
