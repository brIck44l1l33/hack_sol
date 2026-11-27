import math
import unittest
import numpy as np
from go1_navigation.recovery_geometry import LaserView,forward_path_distance,forward_clearance


class RecoveryGeometryTests(unittest.TestCase):
    def scan(self):
        return LaserView(10.,(2.,2.),0.,-math.pi,2*math.pi/720,.05,10.,np.full(720,np.inf))

    def clear(self,scan=None,depth=None,pose=(2.,2.,0.)):
        return forward_clearance(pose,.2,scan or self.scan(),
            np.zeros((0,3)) if depth is None else depth,.395,.265)

    def test_forward_planned_segment_is_short_and_straight(self):
        p=[(2.,2.),(2.1,2.),(2.2,2.),(2.4,2.)]
        self.assertEqual(forward_path_distance(p,(2.,2.,0.)),.2)
        self.assertIsNone(forward_path_distance(p,(2.,2.,math.pi)))

    def test_path_cannot_cut_a_corner_or_strafe_to_a_side_target(self):
        self.assertIsNone(forward_path_distance([(2.,2.),(2.05,2.),(2.05,2.2)],(2.,2.,0.)))
        self.assertIsNone(forward_path_distance([(2.,2.),(2.,2.2)],(2.,2.,0.)))

    def test_distant_or_invalid_plan_does_not_authorize_motion(self):
        self.assertIsNone(forward_path_distance([(4.,4.),(4.3,4.)],(2.,2.,0.)))
        self.assertIsNone(forward_path_distance([(2.,2.),(float('nan'),2.)],(2.,2.,0.)))

    def test_full_scan_no_return_can_prove_a_clear_nearby_strip(self):
        self.assertEqual(self.clear(),(True,'clear'))

    def test_empty_cloud_alone_is_not_a_free_space_proof(self):
        scan=self.scan();scan.ranges[:]=np.nan
        self.assertFalse(self.clear(scan)[0])

    def test_invalid_front_sector_does_not_get_treated_as_infinite_range(self):
        for value in (np.nan,-np.inf,0.,11.):
            scan=self.scan();scan.ranges[359:362]=value
            self.assertFalse(self.clear(scan)[0])

    def test_obstacle_anywhere_inside_swept_box_blocks_even_away_from_centreline(self):
        for xyz in ((2.5,2.24,.2),(2.1,2.1,.3),(1.7,1.8,.1)):
            self.assertEqual(self.clear(depth=np.asarray([xyz])),(False,'obstacle_in_swept_body'))

    def test_obstacles_outside_swept_body_do_not_block(self):
        self.assertTrue(self.clear(depth=np.array([[2.5,2.5,.2],[1.,2.,.2]]))[0])

    def test_lidar_return_inside_body_blocks(self):
        scan=self.scan();scan.ranges[360]=.5
        self.assertEqual(self.clear(scan),(False,'obstacle_in_swept_body'))

    def test_missing_fov_or_short_sensor_range_is_not_free_space(self):
        scan=self.scan();scan.angle_min=math.pi/2;scan.ranges=np.full(180,np.inf)
        self.assertFalse(self.clear(scan)[0])
        scan=self.scan();scan.range_max=.3
        self.assertFalse(self.clear(scan)[0])

    def test_transform_to_body_coordinates_uses_yaw(self):
        scan=self.scan();scan.yaw=math.pi/2
        self.assertTrue(self.clear(scan,pose=(2.,2.,math.pi/2))[0])
        self.assertFalse(self.clear(scan,depth=np.array([[2.,2.5,.2]]),pose=(2.,2.,math.pi/2))[0])

    def test_bad_depth_or_geometry_is_rejected(self):
        self.assertFalse(self.clear(depth=np.array([[np.nan,0.,0.]]))[0])
        self.assertFalse(forward_clearance((2.,2.,0.),1.,self.scan(),np.zeros((0,3)),.395,.265)[0])
