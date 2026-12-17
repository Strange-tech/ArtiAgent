"""C1 reports conditional source measurements without imposing a manufacturing route."""

import json
import tempfile
import unittest
from pathlib import Path

import trimesh

from generation.session import call, init
from modeling.export import write_urdf
from synthesis.analysis import summary
from synthesis.fabrication import fabrication_options
from synthesis.source import prepare


class SourceFabrication(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.work = self.root / "source"
        self.fixed = dict(bed_mm=[100, 100, 100], process=dict(method="FDM"))
        self.contract = dict(fixed_plan=self.fixed, gap_mm=[.2, .5],
                             edit_region=dict(boxes_mm=[[[-.25] * 3, [.25] * 3]]))

    def source(self, *offsets):
        names = ["body" + str(i) for i in range(len(offsets))]
        meshes = {n: trimesh.creation.box([2, 2, 2]).apply_translation(offset)
                  for n, offset in zip(names, offsets)}
        joints = [dict(name="slide" + n, type="prismatic", axis=[1, 0, 0],
                       parent=names[0], child=n, origin_mm=[0, 0, 0], limits=[-1, 1])
                  for n in names[1:]]
        return prepare(write_urdf(self.root, meshes, joints), self.work)

    def test_common_datum_and_summary(self):
        source = self.source([0, 0, 0], [3, 4, 5])
        full = fabrication_options(self.work, source, self.contract)
        self.assertFalse(full["verified"])
        shared = full["print_in_place"]
        self.assertEqual(shared["fitting_pose_count"], 6)
        upright = next(p for p in shared["poses"] if p["rotation_xyz_deg"] == [0, 0, 0])
        self.assertAlmostEqual(upright["elevated_starts_mm"]["body1"], 5)
        self.assertAlmostEqual(upright["bed_contact_mm2"], 4)
        self.assertAlmostEqual(upright["downward_over_45_deg_mm2"], 4)
        self.assertAlmostEqual(full["sequential"]["bed_contact_mm2"], 8)
        self.assertEqual(full["sequential"]["downward_over_45_deg_mm2"], 0)
        compact = summary(dict(joints=[], fabrication=full))["fabrication"]
        self.assertNotIn("poses", compact["print_in_place"])
        self.assertEqual(len(shared["poses"]), 6)
        json.dumps(compact, allow_nan=False)

    def test_adjacent_flat_pair_and_virtual_outputs(self):
        source = self.source([0, 0, 0], [3, 0, 0], [6, 7, 8])
        full = fabrication_options(self.work, source, self.contract)
        pair, = full["hybrid"]["shared_bed_pairs"]
        self.assertEqual(pair["members"], ["body0", "body1"])
        self.assertAlmostEqual(pair["bed_contact_mm2"], 8)
        self.contract["mechanisms"] = [dict(virtual_outputs=["slidebody1"])]
        restricted = fabrication_options(self.work, source, self.contract)
        self.assertEqual(restricted["hybrid"]["pair_count"], 0)

    def test_bed_and_frozen_process_constraints(self):
        source = self.source([0, 0, 0], [6, 0, 0])
        self.fixed.update(bed_mm=[6, 12, 6], plate_margin_mm=2)
        full = fabrication_options(self.work, source, self.contract)
        self.assertEqual(full["print_in_place"]["rotation_xyz_deg"], [0, 0, 90])
        self.assertEqual(full["print_in_place"]["elevated_count"], 0)
        self.fixed.update(bed_mm=[6, 6, 6])
        restricted = fabrication_options(self.work, source, self.contract)
        self.assertEqual(restricted["print_in_place"]["fitting_pose_count"], 0)
        self.assertFalse(restricted["sequential"]["outside_bed"])
        self.fixed.update(separate_installation_required=True)
        separate = fabrication_options(self.work, source, self.contract)
        self.assertNotIn("print_in_place", separate)
        self.assertNotIn("hybrid", separate)
        self.fixed["process"] = {"method": "SLA"}
        self.assertIsNone(fabrication_options(self.work, source, self.contract))

    def test_unavailable_stock_has_no_placement_advice(self):
        source = self.source([0, 0, 0], [6, 0, 0])
        source["links"]["body1"]["visuals"] = []
        result = fabrication_options(self.work, source, self.contract)
        self.assertEqual(result["state"], "unknown")
        self.assertNotIn("sequential", result)

    def test_multiple_visuals_share_one_link_and_unset_bed_is_unknown(self):
        source = self.source([0, 0, 0], [4, 0, 0])
        self.fixed.pop("bed_mm")
        link = source["links"]["body0"]
        link["visuals"].append(dict(module="extension"))
        trimesh.creation.box([2, 2, 2]).apply_translation([1, 0, 0]).export(
            self.work / "inputs/extension.stl")
        result = fabrication_options(self.work, source, self.contract)
        self.assertEqual(result["link_count"], 2)
        self.assertTrue(result["provisional_bed"])
        self.assertIsNone(result["print_in_place"]["fitting_pose_count"])
        self.assertAlmostEqual(result["sequential"]["bed_contact_mm2"], 10)

    def test_guided_session_only(self):
        self.source([0, 0, 0], [5, 4, 5])
        for mode in ("guided", "c2_only"):
            with self.subTest(mode=mode):
                root = self.root / mode
                anchor = init(root, self.work, dict(self.contract, guidance=mode))["anchor"]
                inputs = call(root, anchor, "inputs", {})["result"]
                manual = call(root, anchor, "manual", {})["result"]
                if mode == "guided":
                    report = inputs["synthesis"]["fabrication"]
                    self.assertEqual(report, manual["synthesis"]["fabrication"])
                    self.assertEqual(report["state"], "screened")
                else:
                    self.assertIsNone(inputs["synthesis"])
                    self.assertNotIn("synthesis", manual)
                    self.assertFalse((root / "seed" / "synthesis.json").exists())
