"""Continuous replay of piecewise rotation and translation on OpenCascade solids.

The STEP adapter accepts one world-X hinge and its rigidly attached bodies in
assembled millimetre coordinates. Unsupported scene semantics raise an error.
"""
import hashlib
import itertools
import json
import math
from copy import copy
from functools import lru_cache
from pathlib import Path

import cadquery as cq
import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

GUARD = 1e-4
ZERO = (0., 0., 0.)


def bounds(shape):
    box = shape.BoundingBox()
    return np.array([[box.xmin, box.ymin, box.zmin], [box.xmax, box.ymax, box.zmax]])


def read_json(path):
    return json.loads(Path(path).read_bytes())


def move(shape, origin, angle, shift=ZERO):
    return shape.rotate(tuple(origin), tuple(origin + [1, 0, 0]), angle).translate(tuple(shift))


def rotated_box(box, origin, start, end):
    """Enclose an entire positive or negative X rotation of an AABB."""
    low, high = sorted(map(math.radians, (start, end)))
    result = box.copy()
    for dim in (1, 2):
        values = []
        for y, z in itertools.product(box[:, 1]-origin[1], box[:, 2]-origin[2]):
            a, b = (y, -z) if dim == 1 else (z, y)
            peak = math.atan2(b, a)
            angles = [low, high]
            angles += [peak+k*math.pi for k in range(math.ceil((low-peak)/math.pi),
                                                       math.floor((high-peak)/math.pi)+1)]
            values.extend(a*math.cos(t)+b*math.sin(t) for t in angles)
        result[:, dim] = origin[dim] + np.array([min(values), max(values)])
    return result


def separated(left, right):
    return max(np.max(left[0]-right[1]), np.max(right[0]-left[1]))


class StepHinge:
    def __init__(self, design):
        self.design = Path(design)
        scene = read_json(self.design/'scene.json')
        joints = [j for j in scene['joints'] if j['type'] != 'fixed']
        if scene['units'] != 'mm' or len(joints) != 1 or joints[0]['type'] != 'revolute':
            raise ValueError('Expected one revolute joint in a millimetre STEP scene')
        joint = joints[0]
        if not np.array_equal(joint['axis'], [1, 0, 0]):
            raise ValueError('This adapter requires the opening axis to be world +X')
        self.origin = np.array(joint['anchor'], dtype=float)
        self.moving, self.fixed, self.owners, self.hashes = [], [], [], {}
        self.files = {}
        fixed = {b['id'] for b in scene['bodies'] if b['fixed']}
        links = {joint['body_a'], joint['body_b']}
        moving = links-fixed
        if len(moving) != 1:
            raise ValueError('Hinge needs a grounded parent')
        for _ in scene['bodies']:
            for j in scene['joints']:
                ends = {j['body_a'], j['body_b']}
                if j['type'] == 'fixed' and ends & moving:
                    moving |= ends
        if moving & fixed or moving | fixed != {b['id'] for b in scene['bodies']}:
            raise ValueError('Unassigned body or conflicting fixed group')
        for body in scene['bodies']:
            path = (self.design/body['source']).resolve()
            if self.design.resolve() not in path.parents:
                raise ValueError('Expected STEP within design directory')
            solids = cq.importers.importStep(str(path)).solids().vals()
            if not solids or any(not s.isValid() or s.Volume() <= 0 for s in solids):
                raise ValueError(f'Invalid solids in {path.name}')
            self.hashes[path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
            self.files[body['id']] = path.name
            if body['fixed']:
                self.fixed.extend(solids)
                self.owners.extend([body['id']]*len(solids))
            else:
                self.moving.extend(solids)
        self.mb, self.fb = [np.array([bounds(s) for s in group])
                            for group in (self.moving, self.fixed)]
        radial_extent = np.max(abs(self.mb[:, :, 1:]-self.origin[1:]), axis=1)
        self.radius = np.linalg.norm(radial_extent, axis=1)
        self.at = lru_cache(4096)(lambda i,a,d: move(self.moving[i],self.origin,a,d))
        self.segment_cache = {}

    def against(self, fixed_shapes):
        """Reuse moving stock and its pose cache, with a different set of fixed obstacles."""
        other = copy(self)
        other.fixed = list(fixed_shapes)
        other.fb = np.array([bounds(s) for s in other.fixed])
        other.segment_cache = {}
        return other

    def hits(self, angle, shift=ZERO, pairs=None):
        """Positive-volume intersection. Boundary contact alone is admissible."""
        hits = []
        shift = tuple(shift)
        indices = range(len(self.moving)) if pairs is None else sorted({i for i,j in pairs})
        for i in indices:
            shape = self.at(i,angle,shift)
            box = bounds(shape)
            possible = np.where(np.all(box[0] < self.fb[:,1], axis=1) &
                                np.all(box[1] > self.fb[:,0], axis=1))[0]
            for j in possible:
                if pairs is not None and (i,j) not in pairs:
                    continue
                if shape.distance(self.fixed[j]) > 1e-7:
                    continue
                vol = shape.intersect(self.fixed[j]).Volume()
                if vol > 1e-7:
                    hits.append(dict(moving=i,fixed=int(j),volume_mm3=vol))
        return hits

    def segment(self, first, last):
        a, c = first[0], last[0]
        u, v = np.asarray(first[1:]), np.asarray(last[1:])
        key = (tuple(first),tuple(last))
        if key in self.segment_cache:
            return self.segment_cache[key]
        if abs(c-a)>360:
            raise ValueError('Split rotations over one turn')
        calls = 0
        for i, box in enumerate(self.mb):
            swept = rotated_box(box,self.origin,a,c) + [np.minimum(u,v),np.maximum(u,v)]
            for j, fixed in enumerate(self.fixed):
                if separated(swept,self.fb[j]) >= 0:
                    continue
                # A stationary wall may just touch a rotating lip at the start.
                # Evaluate its entire inverse sweep in the lip's rest frame.
                inverse_input = self.fb[j] - [np.maximum(u,v),np.minimum(u,v)]
                if separated(box, rotated_box(inverse_input,self.origin,-a,-c)) >= 0:
                    continue
                stack = [(0.,1.,0)]
                while stack:
                    lo, hi, depth = stack.pop()
                    mid = (lo+hi)/2
                    angle = a+(c-a)*mid
                    shift = tuple(u+(v-u)*mid)
                    shape = self.at(i,angle,shift)
                    gap = shape.distance(fixed)
                    calls += 1
                    displacement = (2*self.radius[i]*math.sin(math.radians(abs(c-a))*(hi-lo)/4)
                                    + np.linalg.norm(v-u)*(hi-lo)/2)
                    if gap > displacement+GUARD:
                        continue
                    if gap < 1e-7 and shape.intersect(fixed).Volume()>1e-7:
                        return dict(status='blocked',moving=i,fixed=j,pose=[angle,*shift],queries=calls)
                    if depth>=24 or calls>=50000:
                        return dict(status='unknown',moving=i,fixed=j,pose=[angle,*shift],queries=calls)
                    stack.extend([(lo,mid,depth+1),(mid,hi,depth+1)])
        result = dict(status='clear',queries=calls)
        self.segment_cache[key] = result
        return result

    def replay(self, path):
        points = np.asarray(path, dtype=float)
        if (points.ndim != 2 or points.shape[1] != 4 or len(points) < 2
                or not np.isfinite(points).all() or np.any(points[0] != 0)):
            raise ValueError('Expected finite [degrees, dx, dy, dz] vertices starting at rest')
        segments = []
        for start,end in zip(path,path[1:]):
            check = self.segment(start,end)
            segments.append(check)
            if check['status']!='clear':
                break
        return dict(path=path,segments=segments,status=segments[-1]['status'])

    def contact(self, i,j,angle):
        d=BRepExtrema_DistShapeShape(self.at(i,angle,ZERO).wrapped,self.fixed[j].wrapped)
        if not d.IsDone():
            raise RuntimeError('OpenCascade distance failed')
        point=d.PointOnShape1(1)
        return [point.X(),point.Y(),point.Z()]
