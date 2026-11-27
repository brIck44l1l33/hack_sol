"""Replay the logged right-front margin hit; never drive further into it."""
import math
import unittest
import numpy as np
from test_t5_frontiers import message
from go1_navigation.egress_geometry import prove_points,prove_egress
from go1_navigation.egress_runtime import Raster

ORIGIN=(2.,2.,0.);HALF=(.385,.245)
POINTS=np.array([[.333,-.238],[.351,-.244],[.354,-.244],[.351,-.232],[.354,-.234]])+[2.,2.]

class EgressGeometryTests(unittest.TestCase):
    def grid(self):return Raster(message(np.zeros((100,100),dtype=int),.05))
    def proof(self,delta,points=POINTS,grid=None,current=ORIGIN,authorized=None):
        return prove_egress(points,grid or self.grid(),ORIGIN,current,delta,HALF,(0.,0.,0.),authorized)
    def test_logged_front_right_returns_allow_clear_left_translation(self):
        ok,reason,auth=self.proof((0.,.1));self.assertTrue(ok,reason)
        self.assertEqual(len(auth['sensors']),5)
    def test_the_same_hits_reject_motion_into_the_right_obstacle(self):
        self.assertFalse(self.proof((0.,-.1))[0])
    def test_backward_exit_is_preserved(self):
        self.assertTrue(self.proof((-.1,0.))[0])
    def test_forward_diagonal_and_excessive_distance_are_rejected(self):
        for delta in ((.1,0.),(.1,.1),(-.2,0.),(0.,.2)):
            self.assertFalse(self.proof(delta)[0])
    def test_deep_overlap_is_never_waived(self):
        self.assertEqual(self.proof((0.,.1),points=np.array([[2.,2.]]))[1],'overlap_too_deep')
    def test_new_obstacle_in_exit_sweep_stops_egress(self):
        points=np.r_[POINTS,[[2.,2.30]]]
        self.assertEqual(self.proof((0.,.1),points=points)[1],'new_swept_collision')
    def test_unknown_new_map_cells_are_not_treated_as_free(self):
        g=self.grid();g.grid[46,40]=-1
        self.assertFalse(self.proof((0.,.1),grid=g)[0])
    def test_known_map_obstacle_in_new_strip_is_rejected(self):
        g=self.grid();g.grid[46,40]=100
        self.assertFalse(self.proof((0.,.1),grid=g)[0])
    def test_shallow_initial_grid_quantization_overlap_can_be_left(self):
        g=self.grid();g.grid[35,46]=100
        ok,reason,_=self.proof((0.,.1),grid=g);self.assertTrue(ok,reason)
    def test_new_overlap_cannot_be_reclassified_as_old_by_refresh(self):
        ok,_,auth=self.proof((0.,.1));self.assertTrue(ok)
        points=np.r_[POINTS,[[1.7,1.763]]]
        ok,reason,_=self.proof((0.,.1),points=points,authorized=auth)
        self.assertFalse(ok);self.assertEqual(reason,'new_overlap')
    def test_progress_and_lateral_bounds_are_independent_of_request_refresh(self):
        for p in ((2.,2.12,0.),(2.02,2.02,0.),(2.,1.98,0.),(2.,2.,.05)):
            self.assertEqual(self.proof((0.,.1),current=p)[1],'motion_out_of_bounds')
    def test_rotated_body_exit_is_in_body_coordinates(self):
        angle=.7;c,s=math.cos(angle),math.sin(angle)
        points=(POINTS-[2.,2.])@np.array([[c,s],[-s,c]])+[2.,2.]
        ok,reason,_=prove_egress(points,self.grid(),(2.,2.,angle),(2.,2.,angle),(0.,.1),HALF,(0.,0.,0.))
        self.assertTrue(ok,reason)
    def test_obstacle_in_braking_room_beyond_endpoint_rejects_exit(self):
        points=np.r_[POINTS,[[2.,2.355]]]
        self.assertFalse(self.proof((0.,.1),points=points)[0])
    def test_empty_sensor_input_is_not_an_initial_overlap(self):
        self.assertFalse(self.proof((0.,.1),points=np.empty((0,2)))[0])
