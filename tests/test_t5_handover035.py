"""Early handover uses a radius, real movement and known visibility."""
import unittest
import numpy as np
from go1_navigation.waypoint_handover import near_waypoint_ready
from go1_navigation.frontiers import FrontierMap
from test_t5_frontiers import message

class Handover035(unittest.TestCase):
    def grid(self):return FrontierMap(message(np.zeros((80,80),dtype=int),.05),.1)
    def ready(self,g=None,target=(2.35,2.),moved=.12):
        return near_waypoint_ready(g or self.grid(),(2.,2.,0.),target,moved,.4,.12)
    def test_switches_inside_40cm_before_15cm_arrival(self):self.assertTrue(self.ready())
    def test_inclusive_radius_and_distance_limit(self):
        self.assertTrue(self.ready(target=(2.4,2.)))
        self.assertFalse(self.ready(target=(2.401,2.)))
    def test_rotation_or_small_odometry_jitter_is_not_travel(self):
        for moved in (0.,.04,.119):self.assertFalse(self.ready(moved=moved))
    def test_wall_and_unknown_between_nearby_positions_prevent_handover(self):
        for value in (-1,100):
            g=self.grid();g.grid[40,45]=value
            self.assertFalse(self.ready(g))
    def test_invalid_or_outside_map_is_not_a_handover(self):
        self.assertFalse(self.ready(target=(float('nan'),2.)))
        self.assertFalse(near_waypoint_ready(None,(2.,2.,0.),(2.3,2.),.2,.4,.12))
        self.assertFalse(near_waypoint_ready(self.grid(),(-.1,2.,0.),(.1,2.),.2,.4,.12))
