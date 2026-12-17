"""Two-sided near-surface contact probes for MuJoCo's external contact solver.

Inputs are oriented, indexed solid boundaries and local samples in millimetres.
No convex hulls or ideal joints. The caller must check mesh topology and solver
convergence. Sparse sampling and a finite contact band cannot certify separation.
"""

import ctypes as ct
import subprocess
import sys
import tempfile
import weakref
from contextlib import ExitStack
from functools import lru_cache
from pathlib import Path
from threading import Lock

import numpy as np


@lru_cache(maxsize=1)
def _library():
    # Build the trusted C2 kernel once per Python process, never model code.
    with ExitStack() as cleanup:
        tmp = cleanup.enter_context(tempfile.TemporaryDirectory(prefix="artiagent-contact-"))
        src = Path(__file__).with_suffix(".cpp")
        if sys.platform == "win32":
            # Link MinGW runtimes into the DLL without changing the DLL search path.
            dest = Path(tmp) / "contacts.dll"
            flags = ["-shared", "-static"]
        else:
            dest = Path(tmp) / "contacts.so"
            flags = ["-fPIC", "-dynamiclib" if sys.platform == "darwin" else "-shared"]
        try:
            subprocess.run(
                ["c++", "-std=c++17", "-O3", *flags, str(src), "-o", str(dest)],
                stdin=subprocess.DEVNULL,
                capture_output=True,
                check=True,
                text=True,
                errors="replace",
                timeout=90,
            )
        except subprocess.CalledProcessError as exc:
            raise RuntimeError(
                "C++17 mesh contact build failed: " + exc.stderr[-800:]
            ) from exc
        lib = ct.CDLL(str(dest))
        if sys.platform == "win32":
            from _ctypes import FreeLibrary

            # Windows locks mapped DLLs. Surface finalizers registered later
            # run first at exit, then unload the DLL before deleting its folder.
            cleanup.callback(FreeLibrary, lib._handle)
            weakref.finalize(lib, cleanup.pop_all().close)
    p, i, d = ct.c_void_p, ct.c_int, ct.c_double
    lib.make_surface.argtypes = [p, i, p, i, p, i]
    lib.make_surface.restype = p
    lib.free_surface.argtypes = [p]
    lib.free_surface.restype = None
    lib.pair_contacts.argtypes = [p, p, p, p, p, p, d, d, i, p]
    lib.pair_contacts.restype = i
    lib.scene_contacts.argtypes = [p, i, p, p, i, i, p, p]
    lib.scene_contacts.restype = i
    return lib


_lock = Lock()


class Surface:
    """Immutable copied boundary, with per-target temporal distance bounds."""

    def __init__(self, vertices, faces, points):
        v = np.ascontiguousarray(vertices, dtype=np.float64)
        f = np.asarray(faces)
        p = np.ascontiguousarray(points, dtype=np.float64)
        if (
            any(x.ndim != 2 or x.shape[1] != 3 or len(x) >= 2**29 for x in (v, f, p))
            or not np.isfinite(v).all()
            or not np.isfinite(p).all()
            or not len(f)
            or f.dtype.kind not in "iu"
            or f.min() < 0
            or f.max() >= len(v)
        ):
            raise ValueError("Expected finite xyz data and valid indexed triangles")
        f = np.ascontiguousarray(f, dtype=np.intc)
        # Material vertices for exact step-displacement diagnostics.
        self.vertices = v.copy()
        self.vertices.setflags(write=False)
        with _lock:
            lib = _library()
            self._handle = lib.make_surface(
                v.ctypes.data, len(v), f.ctypes.data, len(f), p.ctypes.data, len(p)
            )
        if not self._handle:
            raise ValueError("Could not build the mesh contact BVH")
        weakref.finalize(self, lib.free_surface, self._handle)


def pair(a, Ra, ta, b, Rb, tb, margin=0.0, depth=0.6, limit=12):
    """Return [gap, midpoint_xyz, normal_xyz] in world mm, normal from a to b.

    Ra, Rb are local-to-world rotation matrices. Only samples with signed
    distance in [-depth, margin] are considered, including both directions.
    """
    if not (
        np.isfinite(margin)
        and np.isfinite(depth)
        and margin >= 0
        and depth > 0
        and isinstance(limit, int)
        and 0 < limit <= 65536
    ):
        raise ValueError("Invalid contact band or limit")
    Ra, ta, Rb, tb = (
        np.ascontiguousarray(x, dtype=np.float64) for x in (Ra, ta, Rb, tb)
    )
    if (
        Ra.shape != (3, 3)
        or Rb.shape != (3, 3)
        or ta.shape != (3,)
        or tb.shape != (3,)
        or not all(np.isfinite(x).all() for x in (Ra, ta, Rb, tb))
    ):
        raise ValueError("Invalid rigid body pose")
    rows = np.empty((limit, 7))
    with _lock:
        n = _library().pair_contacts(
            a._handle,
            Ra.ctypes.data,
            ta.ctypes.data,
            b._handle,
            Rb.ctypes.data,
            tb.ctypes.data,
            margin,
            depth,
            limit,
            rows.ctypes.data,
        )
    if n < 0:
        raise RuntimeError("Mesh contact query failed")
    return rows[:n]


class ContactScene:
    """Batched zero-margin probes, no filtering by joint or part ownership."""

    def __init__(self, surfaces):
        self.surfaces = dict(surfaces)  # keep native handles alive
        self.names = tuple(surfaces)
        self.handles = np.array([surfaces[n]._handle for n in self.names], dtype=np.uintp)
        self.capacity = max(64, 12 * len(self.names))
        self.kernel = _library()

    def contacts(self, poses):
        # One shape and finiteness check per frame instead of per pair.
        n = len(self.names)
        rot = np.ascontiguousarray([poses[k][0] for k in self.names], dtype=float)
        pos = np.ascontiguousarray([poses[k][1] for k in self.names], dtype=float)
        if (rot.shape != (n, 3, 3) or pos.shape != (n, 3)
                or not np.isfinite(rot).all() or not np.isfinite(pos).all()):
            raise ValueError("Invalid rigid body poses")
        while True:
            rows = np.empty((self.capacity, 7), dtype=float)
            indices = np.empty((self.capacity, 3), dtype=np.intc)
            with _lock:
                count = self.kernel.scene_contacts(
                    self.handles.ctypes.data, n, rot.ctypes.data, pos.ctypes.data,
                    12, self.capacity, indices.ctypes.data, rows.ctypes.data,
                )
            if count != -2:
                break
            self.capacity *= 2
        if count < 0:
            raise RuntimeError("Mesh contact scene query failed")
        start = 0
        for i, j, length in indices:
            if start == count:
                break
            yield self.names[i], self.names[j], rows[start:start+length]
            start += length
