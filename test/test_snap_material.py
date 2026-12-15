"""The same host-bound material feeds dynamic, passive and nominal gravity probes."""

import unittest

import trimesh

from verification.physics.free import describe
from verification.physics.gravity_load import gravity_loads
from verification.physics.material_profile import with_snap_material


def material(density=1240., friction=.3):
    return dict(snap_profile=dict(material_reference=dict(density_kg_m3=density),
                                  provisional_simulation=dict(friction_coefficient=friction)))


class SnapMaterial(unittest.TestCase):
    def test_density_contact_and_gravity_use_same_host_data(self):
        solids = {name: trimesh.creation.box([10.] * 3).apply_translation([x, 0., 0.])
                  for name, x in (("base", 0.), ("tip", 20.))}
        plan = dict(parts=dict(base="base", tip="tip"), assembly=[dict(part="base"), dict(part="tip")])
        source = dict(links=dict(base={}, tip={}), joints=[dict(
            name="j", parent="base", child="tip", type="revolute",
            axis=[0., 1., 0.], origin_mm=[0., 0., 0.], limits=[-.2, .2])])
        default, _ = describe(solids, plan, source)
        self.assertEqual((default["density_kg_m3"], default["friction"]), (1260., .25))
        self.assertNotIn("snap_material", default)
        bound = with_snap_material(plan, material())
        self.assertNotIn("_snap_material", plan)
        drive, _ = describe(solids, bound, source)
        weight = gravity_loads(solids, bound, source)["j"]
        source["joints"][0]["type"] = "fixed"
        passive, _ = describe(solids, bound, source, fixed_release=True)
        for spec in (drive, passive):
            self.assertEqual(spec["density_kg_m3"], 1240.)
            self.assertEqual(spec["friction"], .3)
            self.assertIs(spec["snap_material"]["calibrated"], False)
            self.assertAlmostEqual(spec["bodies"]["tip"]["mass_kg"], 1.24e-3)
            self.assertAlmostEqual(spec["bodies"]["tip"]["inertia"][0][0],
                                   1.24e-3 * .01**2 / 6, places=14)
        self.assertEqual(weight["density_kg_m3"], 1240.)
        self.assertAlmostEqual(weight["rest_nm"], 1.24e-3 * 9.81 * .02)

    def test_material_is_host_only_and_requires_both_values(self):
        self.assertEqual(with_snap_material({"_snap_material": {"friction": 0}}, {}), {})
        for host in (material(0), material(float("nan")), material(friction=-1),
                     material(friction=True), dict(snap_profile={})):
            with self.assertRaises(ValueError):
                with_snap_material({}, host)
