import unittest
import math
import numpy as np

try:
    import cadquery as cq
except ImportError:
    cq=None


@unittest.skipUnless(cq,'STEP adapter requires CadQuery')
class StepRangeTests(unittest.TestCase):
    def test_swept_box_contains_interior_extrema_and_negative_rotation(self):
        from verification.step_motion import rotated_box
        origin=np.array([1.,13.,-3.])
        point=origin+np.array([2.,3.,4.])
        sweep=rotated_box(np.array([point,point]),origin,170,-160)
        self.assertAlmostEqual(sweep[1,1],origin[1]+5)
        self.assertAlmostEqual(sweep[1,2],origin[2]+5)
        self.assertEqual(sweep[0,0],point[0])

    def test_boundary_inclusion_requires_full_angle_interval(self):
        from verification.step_motion import separated,rotated_box
        origin=np.zeros(3)
        box=np.array([[0.,1.,-1.],[1.,2.,1.]])
        obstacle=np.array([[0.,2.1,-1],[1.,3.,1.]])
        self.assertGreater(separated(box,obstacle),0)
        self.assertLess(separated(rotated_box(box,origin,-30,30),obstacle),0)

    def test_material_margin_accounts_for_tilt_about_the_joint(self):
        from verification.step_preservation import margin_check
        record=dict(distance_to_pivot_mm=100.,material_point_margin_mm=1.4)
        self.assertTrue(margin_check(record,.8,0.)['passed'])
        self.assertFalse(margin_check(record,.8,.5)['passed'])


    def test_axial_translation_requires_a_continuous_material_edge(self):
        from verification.step_preservation import margin_check
        record = dict(distance_to_pivot_mm=70., material_point_margin_mm=1.5,
                      axial_coordinate_mm=62., axial_edge_halfspan_mm=4.)
        result = margin_check(record, .8, .5)
        self.assertGreater(result['separate_axial_travel_plus_minus_mm'], 3.)
        self.assertLess(result['separate_axial_travel_plus_minus_mm'], 4.)
        del record['axial_edge_halfspan_mm']
        self.assertEqual(margin_check(record, .8, .5)['separate_axial_travel_plus_minus_mm'], 0.)

    def test_replay_rejects_nonfinite_poses(self):
        from verification.step_motion import StepHinge
        with self.assertRaises(ValueError):
            StepHinge.replay(None, [[0., 0., 0., 0.], [math.nan, 0., 0., 0.]])

    def test_full_width_contact_face_must_preserve_buried_stock(self):
        from types import SimpleNamespace
        from verification.step_motion import bounds
        from verification.step_preservation import preservation
        from verification.refinement.stop_profile import round_bar

        bar=cq.Solid.makeCylinder(5,20,(-10,0,0),(1,0,0))
        wall=cq.Solid.makeBox(3,12,12,(-10,-6,-6))
        lid=cq.Solid.makeBox(30,30,30,(-15,-15,-15))
        def scene(rod):
            return SimpleNamespace(owners=[0,0],moving=[lid],fixed=[wall,rod],
                                   mb=np.array([bounds(lid)]),fb=np.array([bounds(wall),bounds(rod)]),
                                   files={0:'case.step',1:'top.step'},hashes={'top.step':'same'})
        self.assertIsNotNone(round_bar(bar))
        edit=[dict(fixed=1,strategy='bearing_land')]
        lip=cq.Solid.makeBox(20,2,3,(-10,3.6,-1.5))
        new=bar.fuse(lip).clean()
        self.assertTrue(preservation(scene(bar),scene(new),edit)['passed'])
        # Cutting off buried material cannot be compensated with material elsewhere.
        cut=cq.Solid.makeBox(.9,6,6,(-10,-3,-3))
        lost=preservation(scene(bar),scene(new.cut(cut)),edit)
        self.assertFalse(lost['passed'])
        self.assertGreater(lost['lost_support_mm3'],1)

    def test_camera_probes_preserve_analytic_cylinder_geometry(self):
        from types import SimpleNamespace
        from verification.refinement.step_probes import meshes
        from verification.refinement.stop_profile import round_bar
        from verification.step_motion import bounds
        bar=cq.Solid.makeCylinder(5,24,(50,-82,121),(1,0,0))
        before=bounds(bar)
        meshes(SimpleNamespace(fixed=[bar],moving=[]),0)
        np.testing.assert_allclose(bounds(bar),before,atol=1e-9)
        bar.tessellate(.02,.11)
        center,radius,width=round_bar(bar)
        self.assertAlmostEqual(radius,5)
        self.assertAlmostEqual(width,24)
