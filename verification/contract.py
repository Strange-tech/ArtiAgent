"""Freeze joint targets from source material before inspecting a candidate."""
import hashlib
import json
import math
from pathlib import Path

import numpy as np
import trimesh

from .finite_motion.pose_error import FULL, interval, landmarks, points
from .solids import unit
from synthesis.dof import MULTI


def read(p):
    return Path(p).read_text(encoding="utf8")


def data(p):
    return json.loads(read(p))


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def fingerprint(files):
    return {str(k): hashlib.sha256(Path(v).read_bytes()).hexdigest()
            if Path(v).is_file() else None for k, v in files.items()}


def _play_limit(value):
    if value is None:
        return None
    if isinstance(value, bool) or not 0 < float(value) < math.inf:
        raise ValueError("Joint deviation limit must be finite and positive")
    return float(value)


def freeze(seed, *, tolerance_mm=None, seeds=(0, 1, 2), budget=8000, attempts=180,
           hard_stops=False, overrides=None):
    seed = Path(seed)
    tolerance_mm = _play_limit(tolerance_mm)
    if not seeds or len(set(seeds)) != len(seeds):
        raise ValueError("Use distinct seeds")
    if any(type(i) is not int or i < 0 for i in seeds) or min(budget, attempts) < 1:
        raise ValueError("Invalid search budget or seed")
    src = data(seed/'source.json')
    from .motion_range import policies
    config = seed / "constraints.json"
    if overrides is None and config.exists():
        overrides = data(config).get("independent_c2", {}).get("overrides")
    ranges = policies(src, overrides)
    region = next((seed/f for f in ('original_region.json', 'edit_region.json')
                   if (seed/f).is_file()), None)
    edit = data(region) if region else {}
    files = {'source.json': seed/'source.json'}
    if region:
        files[region.name] = region
    targets = []
    for j in src['joints']:
        kind, child, name = j['type'], j['child'], j['name']
        if kind == 'fixed':
            continue
        if kind not in ('revolute', 'continuous', 'prismatic') and kind not in MULTI:
            raise ValueError(f'Unsupported joint {name} ({kind})')
        boxes = edit.get('boxes_mm', []) + edit.get('link_boxes_mm', {}).get(child, [])
        extras = (overrides or {}).get(name, {})
        vs = []
        for visual in src['links'][child]['visuals']:
            rel = 'inputs/' + visual['module'] + '.stl'
            files[rel] = seed / rel
            vs.append(trimesh.load(files[rel], force='mesh').vertices)
        pts = (points(extras['landmarks_mm']).tolist() if 'landmarks_mm' in extras
               else landmarks(np.vstack(vs), boxes))
        slider = kind == 'prismatic'
        multi = kind in MULTI
        required = j['limits'] if multi else list(interval(j['limits']))
        allowed = required if hard_stops else (None if slider or multi else list(FULL))
        tol = _play_limit(extras.get('tolerance_mm', tolerance_mm))
        targets.append(dict(joint=name, type=kind, child=child, parent=j['parent'],
                            origin_mm=j['origin_mm'], axis=unit(j['axis']).tolist(),
                            required=required, range=ranges[name], allowed=allowed, tolerance_mm=tol,
                            play_policy='measure_only' if tol is None else 'explicit_limit',
                            search_scale_mm=1.0 if tol is None else tol,
                            parameter_unit='mixed' if multi else 'mm' if slider else 'rad',
                            **(dict(axes=j['axes'], coordinate_units=j['coordinate_units']) if multi else {}),
                            landmarks_mm=pts,
                            span_mm=float(np.linalg.norm(np.ptp(pts, axis=0)))))
    if set(overrides or {}) - {c['joint'] for c in targets}:
        raise ValueError('Unknown joint in overrides')
    c = dict(version=2, source_hash=digest(src), files=fingerprint(files), targets=targets,
             seeds=list(seeds), budget=budget, attempts=attempts, hard_stops=hard_stops,
             scope='Rigid nominal geometry from rest. No forces or operational release inference.')
    if config.exists() and "mechanisms" in data(config):
        from synthesis.mechanisms import resolve_mechanisms
        c["mechanisms"] = resolve_mechanisms(src, data(config))
    return dict(c, sha256=digest(c))


def validate(c, source):
    if digest({k:v for k,v in c.items() if k!='sha256'}) != c['sha256']:
        raise ValueError('C2 contract changed after freezing')
    if digest(source) != c['source_hash']:
        raise ValueError('Source differs from the frozen joint specification')


def support(meshes, owners, c):
    """Require visible material at the frozen landmarks. Interior is unresolved."""
    names = sorted(n for n in meshes if owners[n] == c['child'])
    if not names:
        return dict(status='unknown', reason='missing child material')
    ds = np.array([trimesh.proximity.closest_point_naive(
        meshes[n], np.array(c['landmarks_mm']))[1] for n in names])
    dist = ds.min(0)
    return dict(status='pass' if dist.max() <= 1e-4 else 'unknown',
                max_surface_mm=float(dist.max()), distances_mm=dist.tolist(),
                supporting_parts=sorted({names[i] for i in ds.argmin(0)}),
                criterion='On child surface within 0.0001 mm. Buried points require separate evidence.')
