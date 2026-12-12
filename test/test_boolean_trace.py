import io
import json
import shutil
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import trimesh

from generation.cli import summarize
from modeling import blender
from synthesis.boolean_trace import MAX_EVENTS, collect, decode, summary
from synthesis.geometry_query import query
from verification.incremental import Cache


class BooleanEvidence(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        self.out = self.root / "runs" / "one"
        self.out.mkdir(parents=True)
        self.path = self.out / "wheel.booleans.json"
        self.shape = dict(
            faces=100,
            manifold=True,
            volume_mm3=120,
            components=1,
            bounds_mm=[[0, 0, 0], [62, 10, 62]],
            retention={"wheel": [1.0, 100]},
        )

    def test_only_admit_bounded_measurements(self):
        log = io.BytesIO(
            b"noise\nAA_BOOLEAN invalid\n"
            + b'AA_BOOLEAN {"operation":"UNION","index":2,"before":{"manifold":true}}\n'
            + b'AA_BOOLEAN {"operation":"INTERSECT","index":3,"probe_ms":NaN}\n'
            + b'AA_BOOLEAN {"operation":"UNION","index":4,"target":"../file","message":"untrusted"}\n'
        )
        events = collect(log)
        self.assertEqual(len(events), 4)
        self.assertTrue(
            all("measurement_unavailable" in e["observations"] for e in events)
        )
        self.assertEqual(events[-1]["target"], "unnamed")
        self.assertNotIn("message", events[-1])
        self.path.write_text(json.dumps(events, allow_nan=False))
        self.assertIn("focus", summary(self.out, "wheel"))
        many = collect(io.BytesIO(b"AA_BOOLEAN malformed\n" * (MAX_EVENTS + 5)))
        self.assertEqual(len(many), MAX_EVENTS + 1)
        self.assertIn("trace_truncated", many[-1]["observations"])

    def test_expected_cut_and_unexpected_union(self):
        reduced = dict(self.shape, volume_mm3=30, retention={"wheel": [0.25, 100]})

        def event(op):
            return decode(
                json.dumps(
                    dict(operation=op, index=1, before=self.shape, after=reduced)
                )
            )

        self.assertEqual(event("DIFFERENCE")["observations"], [])
        self.assertEqual(event("INTERSECT")["volume_change_fraction"], -0.75)
        self.assertIn("volume_contradicts_operation", event("UNION")["observations"])

    def test_first_destructive_operation_query_without_export(self):
        temporary = dict(self.shape, components=2)
        flat = dict(
            self.shape,
            faces=12,
            volume_mm3=None,
            manifold=False,
            components=4,
            bounds_mm=[[0, 9, 0], [15, 9, 15]],
            retention={"wheel": [None, 0]},
        )
        rows = [
            decode(
                json.dumps(
                    dict(
                        operation="UNION",
                        index=i,
                        before=self.shape,
                        after=mesh,
                        lines=[29, 72],
                        stopped=i == 2,
                    )
                )
            )
            for i, mesh in enumerate([temporary, flat], 1)
        ]
        self.path.write_text(json.dumps(rows))
        info = summary(self.out, "wheel")
        self.assertEqual(info["focus"]["index"], 2)
        self.assertIn("design.py:72", info["focus"]["message"])
        self.assertIn("planar", info["focus"]["message"])
        self.assertIsNone(info["focus"]["after"]["retention"]["wheel"]["fraction"])
        (self.root / "source.json").write_text('{"links":{}}')
        (self.root / "report.json").write_text(
            json.dumps(dict(directory=str(self.out), c1_booleans={"wheel": info}))
        )
        args = dict(domain="build", op="booleans", parts=["wheel"], offset=1)
        page = query(self.root, args)
        self.assertEqual(page["result"], rows[1:])
        with self.assertRaises(ValueError):
            query(self.root, dict(args, parts=["../wheel"]))
        with self.assertRaises(ValueError):
            query(self.root, dict(args, domain="source"))

    def test_rejected_filename_cannot_hide_a_failure_from_agent(self):
        issue = dict(
            stage="render/wheel",
            part="wheel",
            status="fail",
            diagnostic_only="rejected/wheel.stl",
            stock_diagnosis=dict(
                source_span_mm=62, solid_span_mm=15, retained_fraction=0
            ),
        )
        report = dict(
            directory=str(self.out),
            status="failure",
            checks=[issue, dict(issue, diagnostic_only=True)],
            c1_booleans={"wheel": {"operations": 2}},
        )
        result = summarize(report, False)
        self.assertEqual(len(result["blockers"]), 1)
        self.assertEqual(
            result["blockers"][0]["stock_diagnosis"], issue["stock_diagnosis"]
        )
        self.assertEqual(result["c1_booleans"], report["c1_booleans"])

    def test_cache_reuses_matching_trace_only(self):
        (self.root / "design.py").write_text("test")

        def renderer(work, out, part):
            (out / "wheel.stl").write_bytes(b"data")
            (out / "wheel.booleans.json").write_text("[]")
            return "mesh", 0

        def render(out, full=False):
            out.mkdir(exist_ok=True)
            cache = Cache(self.root, out, full)
            _, _, hit = cache.render("wheel", renderer, lambda p: ("mesh", 0))
            cache.save()
            return hit

        with patch("verification.incremental.executable", return_value=sys.executable):
            self.assertFalse(render(self.out))
            second = self.out.with_name("two")
            self.assertTrue(render(second))
            self.assertEqual((second / self.path.name).read_text(), "[]")
            self.path.write_text("[{}]")
            self.assertFalse(render(self.out.with_name("three")))
            self.assertFalse(render(self.out.with_name("four"), full=True))

    @unittest.skipUnless(
        sys.platform == "darwin" and shutil.which("sandbox-exec"),
        "macOS Seatbelt required",
    )
    def test_real_blender_cut_and_regrowth_keep_reference(self):
        try:
            blender.executable()
        except FileNotFoundError:
            self.skipTest("Blender unavailable")
        (self.root / "inputs").mkdir()
        asset = self.root / "inputs/original.stl"
        trimesh.creation.box([10, 10, 10]).export(asset)
        original = asset.read_bytes()
        (self.root / "design.py").write_text("""import bpy
apply = bpy.ops.object.modifier_apply
def change(o, x, op):
    bpy.ops.mesh.primitive_cube_add(size=1, location=(x,0,0))
    tool = bpy.context.object
    tool.dimensions=(4,12,12)
    bpy.context.view_layer.update()
    m=o.modifiers.new("test","BOOLEAN")
    m.operation=op
    m.solver="EXACT"
    m.object=tool
    bpy.context.view_layer.objects.active=o
    apply(modifier=m.name)
    bpy.data.objects.remove(tool,do_unlink=True)
def build(part):
    o=asset("original")
    change(o,5,"DIFFERENCE")
    change(o,4.5,"UNION")
    return o
""")
        mesh, _ = blender.render_part(self.root, self.out, "wheel")
        cut, union = json.loads(self.path.read_text())
        self.assertEqual(cut["lines"], [13, 17])
        self.assertAlmostEqual(cut["volume_change_mm3"], -200, places=3)
        self.assertAlmostEqual(
            cut["after"]["retention"]["original"]["fraction"], 0.8, places=4
        )
        self.assertAlmostEqual(
            union["after"]["retention"]["original"]["fraction"], 1, places=4
        )
        self.assertGreater(mesh.volume, 1000)
        self.assertTrue(union["after"]["manifold"])
        self.assertEqual(union["after"]["components"], 1)
        self.assertEqual(asset.read_bytes(), original)
        self.assertNotIn("focus", summary(self.out, "wheel"))
