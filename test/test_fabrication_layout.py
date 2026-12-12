import os
import tempfile
import unittest
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path
from unittest.mock import patch

import numpy as np
import trimesh

from verification.compiler import compile_design
from verification.geometry import query
from verification.manufacturing.plates import layout, orientations, verify_layout
from verification.manufacturing.printing import print_mesh, slice_plates
from modeling.export import save


def read_plate(path):
    with zipfile.ZipFile(path) as z:
        assert z.testzip() is None
        for f in ("[Content_Types].xml", "_rels/.rels"):
            ET.fromstring(z.read(f))
        root = ET.fromstring(z.read("3D/3dmodel.model"))
    assert root.attrib["unit"] == "millimeter"
    objects = {}
    for obj in root.findall("{*}resources/{*}object"):
        v = [[float(x.get(k)) for k in "xyz"] for x in obj.iterfind(".//{*}vertex")]
        f = [
            [int(x.get(k)) for k in ("v1", "v2", "v3")]
            for x in obj.iterfind(".//{*}triangle")
        ]
        objects[obj.get("id")] = (obj.get("name"), trimesh.Trimesh(v, f))
    placed = []
    for item in root.findall("{*}build/{*}item"):
        name, m = objects[item.get("objectid")]
        matrix = np.fromstring(item.get("transform"), sep=" ").reshape(4, 3)
        m.vertices = m.vertices @ matrix[:3] + matrix[3]
        placed.append((name, m))
    return placed


class LayoutTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.w = Path(tmp.name)
        self.box = trimesh.creation.box([20, 10, 5])
        self.plan = {"parts": {"a": "base", "b": "base"}, "bed_mm": [40, 30, 30]}
        save(
            self.w / "source.json",
            {
                "links": {"base": {"visuals": [{"module": "a"}, {"module": "b"}]}},
                "joints": [],
                "digest": "fixture",
            },
        )
        (self.w / "inputs").mkdir()
        self.box.export(self.w / "inputs/a.stl")
        self.box.copy().apply_translation([30, 0, 0]).export(self.w / "inputs/b.stl")

    def test_queries(self):
        def ask(op, parts, **kwargs):
            return query(self.w, dict(op=op, parts=parts, domain="source", **kwargs))[
                "result"
            ]

        pair = ask("pair", ["a", "b"])
        self.assertAlmostEqual(pair["surface_gap_mm"], 10)
        self.assertAlmostEqual(
            np.linalg.norm(np.diff(pair["nearest_points_mm"], axis=0)), 10
        )
        self.assertEqual(ask("components", ["a"])["a"]["count"], 1)
        ray = ask("ray", ["a"], origin_mm=[-20, 1, 1], end_mm=[20, 1, 1])
        self.assertEqual(ray["a"]["count"], 2)
        section = ask(
            "section",
            ["a"],
            origin_mm=[0, 0, 0],
            direction=[0, 0, 1],
            box_mm=[[9, -1, -1], [11, 1, 1]],
        )["a"]
        np.testing.assert_allclose(section["bounds_mm"], [[10, -1, 0], [10, 1, 0]])
        with self.assertRaises(ValueError):
            query(self.w, dict(domain="source", op="topology", parts=["../a"]))

    def test_3mf_roundtrip_multi_object_and_yaw(self):
        meshes = dict.fromkeys(["a", "b"], self.box)
        result = layout(self.w, meshes, self.plan)
        self.assertEqual(result["status"], "pass")
        self.assertEqual(len(result["plates"]), 1)
        plate = result["plates"][0]
        ET.parse(self.w / plate["preview"])
        objects = dict(read_plate(self.w / plate["file"]))
        self.assertEqual(set(objects), set(meshes))
        for item in plate["items"]:
            mesh = objects[item["part"]]
            self.assertTrue(mesh.is_volume)
            np.testing.assert_allclose(mesh.bounds[0], item["xy_mm"] + [0])
            np.testing.assert_allclose(mesh.extents, item["size_mm"])
            self.assertEqual(item["yaw_deg"], 90)
        verify_layout(plate["items"], meshes, np.array(self.plan["bed_mm"]), 5, 5)

    def test_multiple_plates_and_unplaced(self):
        meshes = {"a": self.box, "b": self.box, "c": trimesh.creation.box([80, 1, 1])}
        result = layout(self.w, meshes, dict(self.plan, bed_mm=[31, 21, 30]))
        self.assertEqual(result["status"], "fail")
        self.assertEqual(len(result["plates"]), 2)
        self.assertIn("c", result["unplaced_size_mm"])
        self.assertEqual(
            layout(self.w, {"a": self.box}, {"parts": {"a": "base"}})["status"],
            "unknown",
        )

    def test_orientation(self):
        tall = trimesh.creation.box([2, 4, 20])
        a = orientations({"a": tall}, self.plan)["a"]
        self.assertAlmostEqual(print_mesh(tall, a).extents[2], 2)
        manual = dict(self.plan, print_rotation_deg={"a": [0, 0, 0]})
        self.assertEqual(orientations({"a": tall}, manual)["a"], [0, 0, 0])

    def test_unsafe_output_names_fail_before_render(self):
        (self.w / "design.py").write_text("fixture")
        for names, reason in [
            (["Pin", "pin"], "case-insensitive"),
            (["a" * 62], "Invalid part name"),
        ]:
            with (
                self.subTest(names=names),
                patch("verification.compiler.render_part") as render,
            ):
                save(self.w / "plan.json", dict(parts=dict.fromkeys(names, "base")))
                report = compile_design(self.w)
                render.assert_not_called()
                self.assertEqual(report["status"], "failure")
                self.assertEqual(report["checks"][0]["stage"], "input")
                self.assertIn(reason, report["checks"][0]["error"])

    def test_failed_part_keeps_other_results(self):
        save(
            self.w / "plan.json",
            dict(self.plan, parts={"a": "base", "bad": "base", "b": "base"}),
        )
        (self.w / "design.py").write_text("fixture")

        def render(work, out, name):
            if name == "bad":
                broken = self.box.copy()
                broken.update_faces(np.arange(len(broken.faces) - 1))
                broken.export(out / "bad.stl")
                raise ValueError("invalid output")
            m = self.box.copy()
            m.export(out / (name + ".stl"))
            return m, 0

        with patch("verification.compiler.render_part", side_effect=render):
            report = compile_design(self.w)
        self.assertEqual(report["status"], "failure")
        self.assertEqual(report["missing_parts"], ["bad"])
        self.assertEqual(report["checks"][0]["topology"]["boundary_edges"], 3)
        geometry = next(c for c in report["checks"] if c["stage"] == "geometry")
        self.assertAlmostEqual(geometry["intersections"][0]["overlap_mm3"], 1000)
        self.assertTrue(
            query(self.w, {"domain": "build", "op": "topology", "parts": ["bad"]})[
                "current"
            ]
        )
        (self.w / "design.py").write_text("modified")
        self.assertFalse(query(self.w, {"domain": "build", "op": "list"})["current"])
        with self.assertRaises(ValueError):
            query(self.w, {"domain": "build", "op": "pair", "parts": ["bad", "a"]})
        layout_row = next(c for c in report["checks"] if c["stage"] == "plate_layout")
        self.assertEqual(layout_row["missing"], ["bad"])
        self.assertNotEqual(layout_row["status"], "pass")

    def test_slice_one_job_per_plate(self):
        def fake(cmd, **kw):
            self.assertEqual(cmd[cmd.index("--arrange") + 1], "0")
            self.assertTrue(cmd[-1].endswith("plate-01.3mf"))
            with zipfile.ZipFile(cmd[cmd.index("--export-3mf") + 1], "w") as z:
                z.writestr("Metadata/plate_1.gcode", "G1 X10 E0.5")
                z.writestr("Metadata/project_settings.config", "{}")
            from subprocess import CompletedProcess

            return CompletedProcess(cmd, 0, "", "")

        with (
            patch.dict(
                os.environ,
                {
                    k: "mock"
                    for k in (
                        "BAMBU_STUDIO_BIN",
                        "BAMBU_MACHINE_JSON",
                        "BAMBU_PROCESS_JSON",
                        "BAMBU_FILAMENT_JSON",
                    )
                },
            ),
            patch("subprocess.run", side_effect=fake),
        ):
            self.assertEqual(
                slice_plates(self.w, ["plate-01.3mf"])[0]["status"], "pass"
            )

    def test_repack_preserves_build_and_marks_assumed_bed(self):
        from verification.repack import repack

        save(self.w / "plan.json", self.plan)
        save(self.w / "report.json", {"status": "failure", "renders": [{"part": "a"}]})
        self.box.export(self.w / "a.stl")
        before = (self.w / "report.json").read_bytes()
        r = repack(self.w, bed=[100, 100, 100], automatic=True, provisional=True)
        self.assertFalse(r["print_ready"])
        self.assertEqual(r["checks"][-1]["missing"], ["b"])
        self.assertTrue(r["checks"][-1]["provisional_bed"])
        self.assertEqual((self.w / "report.json").read_bytes(), before)

    def test_contact_and_unsupported_pose(self):
        from verification.manufacturing.plates import support

        self.assertEqual(support(self.box), (200.0, True))
        sphere = trimesh.creation.icosphere()
        self.assertEqual(support(sphere), (0.0, False))
        plan = dict(self.plan, parts={"ball": "base"})
        row = layout(self.w, {"ball": sphere}, plan)
        self.assertEqual(row["check_support"], ["ball"])
        self.assertEqual(row["status"], "fail")

    def test_diagonal_fit_preserves_contact_face(self):
        bar = trimesh.creation.box([105, 5, 4])
        plan = {
            "parts": {"bar": "base"},
            "bed_mm": [100, 100, 20],
            "print_rotation_deg": {"bar": [0, 0, 0]},
        }
        angles = orientations({"bar": bar}, plan)["bar"]
        placed = print_mesh(bar, angles)
        self.assertAlmostEqual(placed.extents[2], 4)
        self.assertLessEqual(max(placed.extents[:2]), 90.000001)
