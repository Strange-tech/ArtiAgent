"""Workspace-local acceleration. Only an uncached build can certify automatic checks."""

import hashlib
import json
import os
import shutil
import tempfile
from importlib.metadata import version
from pathlib import Path

from modeling.blender import executable


def digest(data):
    return hashlib.sha256(data).hexdigest()


def key(value):
    return digest(json.dumps(value, sort_keys=True, separators=(",", ":")).encode())


def revision(work):
    """Fingerprint the design contract, including optional Blender mesh inputs."""
    paths = [
        *(
            work / name
            for name in (
                "design.py",
                "plan.json",
                "source.json",
                "edit_region.json",
                "constraints.json",
                "c2_contract.json",
                "original_region.json",
                "region_policy.json",
                "source_quality.json",
            )
        ),
        *(work / "source_original").glob("*"),
        *(work / "inputs").glob("*.stl"),
        *(work / "meshes").rglob("*.stl"),
    ]
    return key(
        [
            (str(p.relative_to(work)), digest(p.read_bytes()) if p.is_file() else None)
            for p in sorted(paths)
        ]
    )


def read_index(path):
    try:
        data = json.loads(path.read_text())
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


class Cache:
    def __init__(self, work, out, full):
        self.work, self.out, self.full = work, out, full
        self.path = work / ".fabrication-cache.json"
        prior = read_index(self.path)
        self.parts = prior.get("parts") if isinstance(prior.get("parts"), dict) else {}
        self.pairs = prior.get("pairs") if isinstance(prior.get("pairs"), dict) else {}
        self.files = {}
        self.stats = {
            "provisional": not full,
            "mode": "full" if full else "incremental",
            "render_hits": [],
            "pair_hits": 0,
            "pair_computed": 0,
        }
        here = Path(__file__).parent
        self.engine = key(
            [
                digest((here / f).read_bytes())
                for f in (
                    "checks.py",
                    "material.py",
                    "solids.py",
                    "assemblability.py",
                    "connector_retention.py",
                    "geometry.py",
                    "routes.py",
                    "motion_coverage.py",
                    "endpoint_contact.py",
                    "rotation_contact.py",
                    "finite_motion/paths.py",
                    "dof.py",
                    "sweep_envelopes.py",
                    "../synthesis/dof.py",
                    "motion_range.py",
                    "range_axis.py",
                    "range_escape.py",
                    "thread_motion.py",
                    "incremental.py",
                )
            ]
            + [version(p) for p in ("manifold3d", "trimesh", "python-fcl", "numpy")]
        )

    def file_hash(self, path):
        path = Path(path).resolve()
        if path not in self.files:
            with path.open("rb") as stream:
                self.files[path] = hashlib.file_digest(stream, "sha256").hexdigest()
        return self.files[path]

    def fingerprint(self, part):
        # Python can share helpers or select any input dynamically. Invalidate
        # every part on code/asset edits. Reuse unchanged CAD across plan edits.
        # Native execution may itself be nondeterministic. Full verification
        # always starts fresh even when these hashes match.
        try:
            if not hasattr(self, "model_key"):
                package = Path(__file__).resolve().parents[1] / "modeling"
                inputs = [
                    self.work / "design.py",
                    *sorted((self.work / "inputs").glob("*.stl")),
                    package.parent / "synthesis/_boolean_probe.py",
                    package.parent / "synthesis/boolean_trace.py",
                ]
                files = [
                    (p.name, self.file_hash(p))
                    for p in [*inputs, *sorted(package.glob("*.py"))]
                ]
                protocols = read_index(self.work / "plan.json").get("joint_protocols")
                if protocols:
                    files.append(("joint_catalog", self.file_hash(package.parent / "synthesis/joint_catalog.py")))
                self.model_key = key([self.engine, self.file_hash(executable()), files, protocols])
            return key([self.model_key, part])
        except (OSError, ValueError):
            return None

    def render(self, part, renderer, loader):
        token = self.fingerprint(part)
        target = self.out / (part + ".stl")
        entry = self.parts.get(token) if token and not self.full else None
        if isinstance(entry, dict):
            try:
                old = (self.work / "runs" / entry["build"] / target.name).resolve()
                if (
                    old.parent.parent == self.work / "runs"
                    and self.file_hash(old) == entry["sha256"]
                ):
                    trace = old.with_suffix(".booleans.json")
                    if "boolean_sha256" in entry:
                        if trace.is_symlink() or self.file_hash(trace) != entry["boolean_sha256"]:
                            raise ValueError("Stale Boolean trace")
                        shutil.copyfile(trace, target.with_suffix(".booleans.json"))
                    shutil.copyfile(old, target)
                    mesh, _ = loader(target)
                    self.stats["render_hits"].append(part)
                    return mesh, entry["removed"], True
            except (OSError, KeyError, ValueError, TypeError):
                pass
        self.parts.pop(token, None)
        mesh, removed = renderer(self.work, self.out, part)
        if token:
            self.parts[token] = {
                "build": self.out.name,
                "sha256": digest(target.read_bytes()),
                "removed": removed,
            }
            trace = target.with_suffix(".booleans.json")
            if trace.is_file():
                self.parts[token]["boolean_sha256"] = self.file_hash(trace)
        return mesh, removed, False

    def pair(self, kind, a, b, params, compute):
        token = key([self.engine, kind, a, b, params])
        if not self.full and token in self.pairs:
            self.stats["pair_hits"] += 1
            return self.pairs[token]
        self.pairs.pop(token, None)
        value = compute()
        self.pairs[token] = value
        self.stats["pair_computed"] += 1
        return value

    def save(self):
        data = {
            "parts": dict(list(self.parts.items())[-4096:]),
            "pairs": dict(list(self.pairs.items())[-20000:]),
        }
        with tempfile.NamedTemporaryFile("w", dir=self.work, delete=False) as f:
            json.dump(data, f, allow_nan=False)
        os.replace(f.name, self.path)
