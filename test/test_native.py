import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from generation import session
from modeling import blender
from modeling import sandbox as native
from verification.incremental import revision

CODE = """import bpy
def build(part):
    bpy.ops.mesh.primitive_cube_add()
    return bpy.context.object
"""


class Contract(unittest.TestCase):
    def test_mode_and_lint(self):
        for prefix in (
            "import os",
            "import aa",
            "open('report.json','w')",
            "def verify(): pass",
            "import socket",
            "import verification",
            "bpy.ops.wm.save_as_mainfile()",
            "BOSL={'x':{}}",
        ):
            with self.assertRaises(ValueError):
                native.inspect_design(prefix + "\n" + CODE, "bpy")
        native.inspect_design(CODE)
        with self.assertRaises(ValueError):
            native.inspect_design(CODE, "other")

    def test_bad_input_or_output_name(self):
        with self.assertRaises(ValueError):
            native.run_part(CODE, "../out", {}, Path("none"))
        with self.assertRaises(ValueError):
            native.run_part(CODE, "part", {"../input": Path("none")}, Path("none"))

    def test_fail_closed(self):
        with (
            patch.object(sys, "platform", "unsupported"),
            self.assertRaises(RuntimeError),
        ):
            native.isolated(Path.cwd())

    def test_stale_and_boundary(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)
            (p / "constraints.json").write_text('{"toolset":"bpy"}')
            session.store_design(p, CODE, {})
            first = revision(p)
            session.store_design(p, CODE + "\n", {})
            self.assertNotEqual(first, revision(p))
            for data in (b"", bytes(134)):
                (p / "mesh").write_bytes(data)
                with self.assertRaises(ValueError):
                    native.triangles(p / "mesh")
            # The mesh must pass by itself, so rejection is due to the link.
            (p / "mesh").write_bytes(bytes(80) + (1).to_bytes(4, "little") + bytes(50))
            native.triangles(p / "mesh")
            try:
                (p / "link").symlink_to(p / "mesh")
            except OSError as exc:
                if getattr(exc, "winerror", None) != 1314:
                    raise
                (p / "link").hardlink_to(p / "mesh")
            with self.assertRaises(ValueError):
                native.triangles(p / "link")

    def test_frozen_virtual(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "session"
            s = session.init(p, contract=dict(backend="bpy", author_limit=1))
            for backend in ("blender", "bpy"):
                with self.assertRaises((ValueError, KeyError)):
                    session.call(
                        p,
                        s["anchor"],
                        "author",
                        dict(backend=backend, design={}, spec={}),
                    )
            with self.assertRaisesRegex(ValueError, "budget"):
                session.call(p, s["anchor"], "author", dict(backend="bpy"))


@unittest.skipUnless(native.supported(), "Native OS sandbox required")
class Integration(unittest.TestCase):
    @unittest.skipUnless(sys.platform == "win32", "Windows AppContainer lifecycle")
    def test_worker_timeout_releases_staging_files(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "worker.py").write_text("import time\ntime.sleep(30)\n")
            with self.assertRaises(subprocess.TimeoutExpired):
                native.isolated(root, timeout=0.25)
        self.assertFalse(root.exists())

    def test_os_denials_without_lint(self):
        # Exercise actual OS policy, intentionally bypassing all model lint.
        with tempfile.TemporaryDirectory() as d:
            p = Path(d).resolve()
            marker = p / "report.json"
            marker.write_text("untouched")
            w = p / "isolated"
            w.mkdir()
            (w / "worker.py").write_text(f"""
import os,socket,subprocess,errno
from pathlib import Path
marker=Path({str(marker)!r})
for name,op in [
 ('outside_read',marker.read_bytes),
 ('report_write',lambda:marker.write_text('changed')),
 ('new_file',lambda:Path('other').write_text('x')),
 ('network',lambda:socket.create_connection(('127.0.0.1',9),1)),
 ('child',lambda:subprocess.run([str(Path(os.environ['SystemRoot'])/'System32/where.exe'), 'where.exe']
                              if os.name=='nt' else ['/usr/bin/true'],check=True)),
 ('symlink',lambda:Path('escape').symlink_to(marker)),
 ('worker_write',lambda:Path('worker.py').write_text('changed'))]:
 try: op()
 except OSError as e:
  assert e.errno in (errno.EPERM,errno.EACCES) or (
    os.name=='nt' and (name,e.winerror) in [('child',367),('symlink',1314),('network',10013)]),(name,e)
  print('DENIED',name)
 else: raise AssertionError(name)
""", encoding="utf-8")
            log = native.isolated(w)
            self.assertEqual(log.count("DENIED"), 7, log)
            self.assertEqual(marker.read_text(), "untouched")
            print(log[log.index("DENIED") :][:250])

    def test_physical_source_and_bridge(self):
        import trimesh

        with tempfile.TemporaryDirectory() as d:
            p = Path(d)
            (p / "inputs").mkdir()
            for k in ("body_0_0", "aa_fixed_0"):
                trimesh.creation.box(extents=[2, 3, 4]).export(
                    p / "inputs" / (k + ".stl")
                )
            (p / "design.py").write_text("def build(part): return asset(part)")
            for k in ("body_0_0", "aa_fixed_0"):
                self.assertAlmostEqual(blender.render_part(p, p, k)[0].volume, 24)
            with self.assertRaisesRegex(RuntimeError, "Unknown source asset"):
                blender.render_part(p, p, "result")
