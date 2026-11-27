import math
import unittest
from go1_navigation.path_alignment import route_heading,alignment_plan
from go1_navigation.narrow_geometry import smooth_centre_entry,path_reference,measured_passage_heading
from go1_navigation.geometry import wrap
import test_t5_narrow as fixtures


class Alignment043GeometryTests(unittest.TestCase):
    def test_heading_uses_local_route_instead_of_final_goal_chord(self):
        self.assertAlmostEqual(route_heading([(1.,1.),(1.,2.),(3.,2.)],(1.,1.,0.)),math.pi/2)

    def test_rotation_uses_correct_sign_and_is_bounded_by_20_degrees(self):
        g,c,r,route=fixtures.NarrowGeometryTests().corridor(1.4)
        for sign in (-1,1):
            p=(*r[:2],sign*math.radians(30))
            plan,why=alignment_plan(c,p,route)
            self.assertIsNotNone(plan,why)
            self.assertAlmostEqual(plan['delta'],-sign*math.radians(20))

    def test_small_heading_error_is_not_overshot_to_fixed_20_degrees(self):
        g,c,r,route=fixtures.NarrowGeometryTests().corridor(1.4)
        p=(*r[:2],math.radians(10));plan,why=alignment_plan(c,p,route)
        self.assertIsNotNone(plan,why);self.assertAlmostEqual(plan['delta'],-math.radians(10))

    def test_corner_of_rotating_body_cannot_be_ignored(self):
        g,c,r,route=fixtures.NarrowGeometryTests().corridor(.55)
        route=[r,(r[0]+math.cos(.35),r[1]+math.sin(.35),.35)]
        plan,why=alignment_plan(c,r,route)
        self.assertIsNone(plan);self.assertEqual(why,'rotation_sweep_blocked')

    def test_entry_yaw_follows_smooth_translation_tangent(self):
        r=(1.,1.35,0.);sections=[(x,{'xy':(1.+x,1.5)}) for x in (.2,.4,.6,.8,1.,1.2,1.4,1.6,1.8)]
        poses,index=smooth_centre_entry(r,0.,sections)
        self.assertEqual(poses[0],r)
        self.assertLess(abs(poses[-1][1]-1.5),.02)
        for a,b in zip(poses,poses[1:]):
            tangent=math.atan2(b[1]-a[1],b[0]-a[0])
            self.assertLess(abs(wrap(tangent-(a[2]+wrap(b[2]-a[2])/2.))),.02)
            self.assertLess(abs(wrap(b[2]-a[2])),.025)

    def test_segment_projection_does_not_count_along_track_sampling_as_error(self):
        index,distance,error=path_reference([(0.,0.,0.),(1.,0.,0.)],(.5,.01,0.))
        self.assertEqual(index,1);self.assertAlmostEqual(distance,.01);self.assertEqual(error,0.)

    def test_projection_interpolates_wrapped_body_yaw(self):
        _,distance,error=path_reference([(0.,0.,math.pi-.02),(1.,0.,-math.pi+.02)],(.5,0.,math.pi))
        self.assertEqual(distance,0.);self.assertLess(error,1e-8)

    def test_corridor_midline_overrides_skewed_guide_before_narrow_entry(self):
        for angle in (0.,.7):
            g,c,r,route=fixtures.NarrowGeometryTests().corridor(.8,angle)
            actual=measured_passage_heading(g,r,angle+.2,(.385,.245))
            self.assertLess(abs(wrap(actual-angle)),.06)
