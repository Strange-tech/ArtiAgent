"""Sample the CAD perimeter and co-print voids against deposited model paths.

No dense-fill assumption: sparse infill, supports and purging are not walls.
All thresholds below are sampling/reporting resolutions tied to a print line.
"""

import json
import xml.etree.ElementTree as ET
import zipfile
from itertools import combinations
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from .registration import plate_parts
from .toolpaths import read_layers

SCOPE = (
    "Sampled mid-layer CAD contours and facing in-plane gaps between co-printed "
    "members, versus commanded extrusion widths. No guarantee of connectivity, "
    "Z clearance, strength, bead shape or first release."
)


def _split(a, delta, step):
    n = np.maximum(1, np.ceil(np.linalg.norm(delta, axis=1) / step).astype(int))
    index = np.repeat(np.arange(len(n)), n)
    t = (np.arange(len(index)) - np.repeat(np.cumsum(n) - n, n) + 0.5) / n[index]
    return a[index] + t[:, None] * delta[index], index, n


class Footprint:
    """Index bounded-length pieces. Confirm candidates against the original segments."""

    def __init__(self, segments, width):
        self.segments = segments
        self.step = width / 2
        self.radius = 0.0
        if len(segments):
            xy, self.idx, _ = _split(
                segments[:, :2], segments[:, 2:4] - segments[:, :2], self.step
            )
            self.tree = cKDTree(xy)
            self.radius = float(segments[:, 4].max() / 2)

    def lower(self, xy):
        """Conservative lower bound on distance to any local bead."""
        if self.radius == 0:
            return np.full(len(xy), np.inf)
        return self.tree.query(xy)[0] - self.radius - self.step / 2

    def distance(self, xy, search):
        """Signed distance to the nearest capsule, clipped at search."""
        result = np.full(len(xy), float(search))
        if self.radius == 0 or not len(xy):
            return result
        pairs = cKDTree(xy).sparse_distance_matrix(
            self.tree, self.radius + self.step / 2 + search, output_type="ndarray"
        )
        i = pairs["i"]
        rows = self.segments[self.idx[pairs["j"]]]
        u = rows[:, :2]
        d = rows[:, 2:4] - u
        t = np.clip(((xy[i] - u) * d).sum(1) / np.maximum(1e-20, (d * d).sum(1)), 0, 1)
        sep = np.linalg.norm(xy[i] - u - t[:, None] * d, axis=1) - rows[:, 4] / 2
        np.minimum.at(result, i, sep)
        return result


def _perimeter(body, z, step):
    pts, normal, lengths = [], [], []
    for p in body.slice(z).to_polygons():
        delta = np.roll(p, -1, axis=0) - p
        size = np.linalg.norm(delta, axis=1)
        pos, ix, n = _split(p, delta, step)
        # Manifold orients the outside CCW and holes CW. Right is air.
        pts.append(pos)
        normal.append(delta[ix, ::-1] * [1, -1] / np.maximum(1e-15, size[ix, None]))
        lengths.append((size / n)[ix])
    if not pts:
        return None
    return np.vstack(pts), np.vstack(normal), np.concatenate(lengths)


def _gap_probes(left, right, width):
    """Local nearly normal chords in a shared layer. Skip distant or oblique faces."""
    a, na, _ = left
    b, nb, _ = right
    dist, j = cKDTree(b).query(a)
    d = b[j] - a
    valid = (
        (dist > 1e-6)
        & (dist <= 3 * width)
        & ((d * na).sum(1) > 0.8 * dist)
        & ((d * nb[j]).sum(1) < -0.8 * dist)
    )
    return a[valid], d[valid]


def _world(points, z, mat):
    return (np.c_[points, np.full(len(points), z)] - mat[:3, 3]) @ mat[:3, :3]


def _patches(section, foot, width):
    pts, _, weights = section
    limit = width * 0.4
    # For efficiency only recheck potential misses with exact capsule distance.
    suspect = foot.lower(pts) > 0
    sep = np.zeros(len(pts))
    sep[suspect] = foot.distance(pts[suspect], width)
    # Split even across concatenated contour arrays. Join across a closed seam by proximity.
    misses = np.flatnonzero(sep > limit)
    if len(misses) == 0:
        return
    q = pts[misses]
    from scipy.sparse.csgraph import connected_components

    tree = cKDTree(q)
    graph = tree.sparse_distance_matrix(tree, width * 0.56, output_type="coo_matrix")
    count, labels = connected_components(graph, directed=False)
    for k in range(count):
        ids = misses[labels == k]
        length = weights[ids].sum()
        if length >= width * 1.5:
            yield pts[ids], float(length), float(sep[ids].max())


def _event(kind, names, layer, mat, points, **extra):
    z = layer.z_mm - 0.5 * layer.height_mm
    world = _world(points, z, mat)
    return dict(
        kind=kind,
        parts=names,
        layer=layer.number,
        bounds_mm=np.array([world.min(0), world.max(0)]).round(5).tolist(),
        point_mm=np.mean(world, 0).round(5).tolist(),
        **extra,
    )


def _tracks(events, width):
    """Merge spatially overlapping observations on successive layers."""
    tracks = []
    for e in events:
        lo, hi = np.asarray(e["bounds_mm"])
        for track in reversed(tracks):
            last = track[-1]
            if (e["kind"], e["parts"]) != (last["kind"], last["parts"]) or e[
                "layer"
            ] - last["layer"] > 1:
                continue
            a, b = np.asarray(last["bounds_mm"])
            if np.max(np.maximum(a - hi, lo - b)) <= width:
                track.append(e)
                break
        else:
            tracks.append([e])
    for track in tracks:
        r = track[0]
        bounds = np.array([t["bounds_mm"] for t in track])
        layers = sorted({t["layer"] for t in track})
        witness = max(track, key=lambda t: t.get("missing_arc_mm", t.get("chords", 0)))
        yield {
            "kind": r["kind"],
            "parts": r["parts"],
            "layer_range": [layers[0], layers[-1]],
            "affected_layers": len(layers),
            "bounds_mm": [bounds[:, 0].min(0).tolist(), bounds[:, 1].max(0).tolist()],
            "witness": witness,
        }


def scan_layers(parts, layers, width, cuts=()):
    samples = {}
    for i, c in enumerate(cuts):
        if c["part"] in parts and c.get("samples_mm"):
            mat = parts[c["part"]][1]
            points = np.array(c["samples_mm"])
            samples[i] = (points @ mat[:3, :3].T + mat[:3, 3], [])
    events = []
    warnings = set()
    count = contours = gaps = 0
    previous = 0.0
    for layer in layers:
        if (
            layer.number != count + 1
            or abs(layer.z_mm - layer.height_mm - previous) > 0.005
        ):
            raise ValueError("Incomplete or discontinuous layer stack")
        previous = layer.z_mm
        count += 1
        warnings.update(layer.warnings)
        footprint = Footprint(layer.segments, width)
        for xyz, distances in samples.values():
            keep = (xyz[:, 2] >= previous - layer.height_mm) & (xyz[:, 2] < previous)
            if keep.any():
                sep = footprint.distance(xyz[keep, :2], width)
                distances.extend(
                    (layer.number, int(k), float(delta))
                    for k, delta in zip(np.flatnonzero(keep), sep)
                )
        sections = {}
        for part, (body, mat, _) in parts.items():
            sec = _perimeter(body, layer.z_mm - 0.5 * layer.height_mm, width / 2)
            if sec is None:
                continue
            sections[part] = sec
            contours += len(sec[0])
            for points, length, depth in _patches(sec, footprint, width):
                events.append(
                    _event(
                        "missing_contour",
                        [part],
                        layer,
                        mat,
                        points,
                        missing_arc_mm=round(length, 4),
                        clearance_clipped_mm=round(depth, 4),
                    )
                )
        for a, b in combinations(sections, 2):
            if parts[a][2] != parts[b][2]:
                continue
            p, d = _gap_probes(sections[a], sections[b], width)
            gaps += len(p)
            if not len(p):
                continue
            # Test five interior points only where a commanded bead reaches the middle.
            mid = footprint.distance(p + 0.5 * d, 0.001) < 0
            if not mid.any():
                continue
            p, d = p[mid], d[mid]
            chord = p[:, None] + d[:, None] * np.linspace(0.1, 0.9, 5)[None, :, None]
            filled = (
                footprint.distance(chord.reshape(-1, 2), 0.001).reshape(-1, 5) < 0
            ).all(1)
            if filled.any():
                events.append(
                    _event(
                        "filled_gap_probe",
                        [a, b],
                        layer,
                        parts[a][1],
                        p[filled] + d[filled] * 0.5,
                        chords=int(filled.sum()),
                        gap_mm=round(float(np.linalg.norm(d[filled], axis=1).min()), 4),
                    )
                )
    if not contours or previous + 0.51 * width < max(
        body.bounding_box()[5] for body, _, _ in parts.values()
    ):
        raise ValueError("Expected model contours or top layers are missing")
    issues = list(_tracks(events, width))
    probes = []
    for i, (points, distances) in samples.items():
        lost = [v for v in distances if v[2] > width * 0.4]
        lost_layers = {u[0] for u in lost}
        for event in issues:
            if (
                event["kind"] != "missing_contour"
                or cuts[i]["part"] not in event["parts"]
            ):
                continue
            a, b = event["layer_range"]
            lo, hi = np.array(event["bounds_mm"])
            matched = {
                n
                for n, k, _ in lost
                if a <= n <= b
                and np.all(
                    np.maximum(
                        lo - cuts[i]["samples_mm"][k],
                        np.asarray(cuts[i]["samples_mm"][k]) - hi,
                    )
                    <= width
                )
            }
            if matched:
                event.setdefault("local_cuts", []).append(
                    {"index": i, "layers": len(matched), "kind": cuts[i].get("kind")}
                )
        probes.append(
            {
                "cut_index": i,
                "samples": len(points),
                "tested": len(distances),
                "uncovered": len(lost),
                "sampled_layers": len({u[0] for u in distances}),
                "uncovered_layers": len(lost_layers),
            }
        )
    return {
        "local_probes": probes,
        "layers": count,
        "contour_samples": contours,
        "gap_probes": gaps,
        "warnings": sorted(warnings),
        "findings": issues,
    }


def _audit(build, checks, cuts=(), *, plate_dir=None):
    # Trial layouts have their own slice archives but the same assembled solids.
    plate_dir = build / "print" if plate_dir is None else Path(plate_dir)
    layout = next((r for r in checks if r["stage"] == "plate_layout"), {})
    slices = {
        r.get("plate"): r
        for r in checks
        if r["stage"] == "slice" and r["status"] == "pass"
    }
    if (
        not layout.get("plates")
        or layout.get("missing")
        or layout.get("unplaced_size_mm")
    ):
        raise ValueError("Incomplete plate layout")
    if layout != json.loads((plate_dir / "layout.json").read_text()):
        raise ValueError("Plate placement record changed")
    members = []
    plates = []
    for p in layout["plates"]:
        key = Path(p["file"]).stem
        record = slices.get(key, {})
        if (
            not record.get("toolpath_sha256")
            or record.get("file") != key + ".sliced.3mf"
        ):
            raise ValueError("No authenticated toolpath for " + key)
        path = plate_dir / record["file"]
        parts = plate_parts(build, p["items"], path)
        members.extend(parts)
        with zipfile.ZipFile(path) as z:
            profile = json.loads(z.read("Metadata/project_settings.config"))
        width = float(profile.get("outer_wall_line_width", 0)) or float(
            profile["line_width"]
        )
        if not np.isfinite(width) or width <= 0:
            raise ValueError("No usable outer wall width")
        digest = record["toolpath_sha256"]
        scan = scan_layers(
            parts, read_layers(path, expected_sha256=digest), width, cuts
        )
        plates.append(
            dict(plate=key, line_width_mm=width, toolpath_sha256=digest, **scan)
        )
    plan = json.loads((build / "plan.json").read_text())
    if sorted(members) != sorted(plan["parts"]):
        raise ValueError("Incomplete member inventory")
    return plates


def inspect_fidelity(build, checks, cut_report=None, *, plate_dir=None):
    """Return scoped evidence. A contour change alone does not establish a weak part."""
    out = {"stage": "slicing_fidelity", "status": "unknown", "scope": SCOPE}
    try:
        plates = _audit(Path(build), checks, (cut_report or {}).get("findings", []),
                        plate_dir=plate_dir)
    except (
        ValueError,
        TypeError,
        OSError,
        KeyError,
        IndexError,
        RuntimeError,
        ArithmeticError,
        ET.ParseError,
        zipfile.BadZipFile,
    ) as e:
        out["reason"] = str(e)
        return out
    repeated = confirmed = 0
    affected = []
    for p in plates:
        for f in p["findings"]:
            if f["affected_layers"] < 2:
                f["evidence"] = "single_layer"
                continue
            repeated += 1
            f["evidence"] = "review"
            if any(
                c["kind"] == "residual_sheet" and c["layers"] >= 2
                for c in f.get("local_cuts", [])
            ):
                confirmed += 1
                f["evidence"] = "missing_cut_stock"
                affected.extend(f["parts"])
    out.update(
        plates=plates, persistent_regions=repeated, missing_cut_regions=confirmed
    )
    if any(p["warnings"] for p in plates):
        out["reason"] = "Incomplete deposition metadata. Inspect per-plate warnings."
    elif confirmed:
        out.update(
            status="fail",
            parts=sorted(set(affected)),
            reason=(
                "New residual stock is absent in both contour and interior path probes across layers. "
                "Preserve it with a printable transition or trim nonfunctional remnants. Recheck motion and fit."
            ),
        )
    elif repeated:
        out["reason"] = (
            "Repeated contour or gap discrepancies need local review. No inference about physical failure."
        )
    else:
        out.update(
            status="pass",
            reason="No repeated discrepancy in sampled contours or co-print gap chords.",
        )
    return out


def scan_build(build, *, checks=None, inputs=None, provisional=None):
    """Audit an existing build in place without changing any part, report or toolpath."""
    from synthesis.local_cut import inspect_cuts

    build = Path(build)
    if checks is None:
        checks = json.loads((build / "report.json").read_text())["checks"]
    width = None
    for row in checks:
        if (
            row.get("stage") == "slice"
            and row.get("file")
            and Path(row["file"]).name == row["file"]
        ):
            try:
                with zipfile.ZipFile(build / "print" / row["file"]) as z:
                    profile = json.loads(z.read("Metadata/project_settings.config"))
                    width = float(profile.get("outer_wall_line_width", 0)) or float(
                        profile["line_width"]
                    )
            except (OSError, TypeError, ValueError, KeyError, zipfile.BadZipFile):
                pass
            break
    plan = json.loads((build / "plan.json").read_text())
    process = plan.get("process")
    nozzle = process.get("nozzle_mm") if isinstance(process, dict) else None
    scale = width or nozzle or 0.42
    if provisional and provisional.get("line_width_mm") == scale:
        cuts = provisional
    else:
        cuts = inspect_cuts(build, inputs=inputs, line_width_mm=scale)
    cuts["scale_source"] = (
        "slicer" if width else ("nozzle" if nozzle else "provisional")
    )
    return {
        "local_cut_quality": cuts,
        "slicing_fidelity": inspect_fidelity(build, checks, cuts),
    }


def thread_checks(plan, fidelity):
    """Screen the two prints of a declared threaded installation, without claiming fit."""
    for step in plan.get("assembly", []):
        if "thread" not in step:
            continue
        pair = [step["part"], step["thread"]["receiver"]]
        events = [
            dict(plate=plate["plate"], kind=f["kind"], parts=f["parts"],
                 layer_range=f["layer_range"], bounds_mm=f["bounds_mm"], evidence=f["evidence"])
            for plate in fidelity.get("plates", []) for f in plate["findings"]
            if f["affected_layers"] >= 2 and set(f["parts"]).intersection(pair)
        ]
        if any(f["evidence"] == "missing_cut_stock" for f in events):
            status, reason = "fail", "Missing deposited stock on a declared threaded part"
        elif events:
            status, reason = "unknown", "Review repeated discrepancies on the threaded parts at the reported layers"
        elif not fidelity.get("plates") or any(p.get("warnings") for p in fidelity["plates"]):
            status, reason = "unknown", "Incomplete registered layer evidence for the threaded parts"
        else:
            status, reason = "pass", "No repeated discrepancy detected on either sampled part"
        yield dict(stage="thread_printability", status=status, part=pair[0], parts=pair,
                   reason=reason, findings=events[:8], finding_count=len(events),
                   scope="Part-level contour screen. A discrepancy may be outside the thread. "
                         "Flank engagement, clearance after printing and strength still need tests.")


def brief(report):
    """Do not spend the client's context window on point clouds."""
    cuts = report.get("local_cut_quality", {})
    row = report.get("slicing_fidelity", {})
    events = [
        dict(plate=p["plate"], **f)
        for p in row.get("plates", [])
        for f in p["findings"]
    ]
    events.sort(
        key=lambda f: (f["evidence"] == "missing_cut_stock", f["affected_layers"]),
        reverse=True,
    )
    return {
        "local_cut_quality": {
            **cuts,
            "findings": [
                {k: v for k, v in f.items() if k != "samples_mm"}
                for f in cuts.get("findings", [])[:8]
            ],
            "total": len(cuts.get("findings", [])),
        },
        "slicing_fidelity": {
            **{k: v for k, v in row.items() if k != "plates"},
            "findings": [f for f in events if f["affected_layers"] > 1][:8],
            "single_layer_regions": sum(f["affected_layers"] == 1 for f in events),
            "layers": sum(p["layers"] for p in row.get("plates", [])),
        },
    }
