"""Regressions from partial scan samples in t5-stuck-new(1).json."""
import unittest
import numpy as np
from go1_navigation.egress_geometry import prove_points
from go1_navigation.egress_mission import separation_preference

class Stuck033(unittest.TestCase):
    def points(self):return np.array([[.372,.207],[.372,.219],[.371,.221],[.371,.234],[.362,.226]])
    def proof(self,delta,current=(0.,0.,0.),points=None):
        return prove_points(self.points() if points is None else points,(0.,0.,0.),current,delta,(.385,.245))
    def test_reported_front_left_sample_allows_backing_away(self):
        ok,reason,_=self.proof((-.05,0.));self.assertTrue(ok,reason)
        self.assertFalse(self.proof((0.,.05))[0])
    def test_small_yaw_error_does_not_cancel_receding_side_step(self):
        ok,reason,_=self.proof((0.,-.075),current=(0.,0.,-.001),points=np.array([[.372,.207],[.372,.219]]))
        self.assertTrue(ok,reason)
    def test_budget_cannot_accumulate_or_waive_deeper_overlap(self):
        p=np.array([[.372,.207]])
        self.assertEqual(self.proof((0.,-.075),current=(.003,0.,0.),points=p)[1],'overlap_worsens')
        for y in (.01,.02,.03):self.assertFalse(self.proof((0.,.075),current=(0.,y,0.))[0])
    def test_new_obstacle_still_stops_exit(self):
        self.assertFalse(self.proof((-.05,0.),points=np.r_[self.points(),[[-.4,0.]]])[0])
    def test_separation_gain_has_priority_over_goal_gain(self):
        side={'direction':'right','distance_m':.05,'clearance_gain_m':.006,'end_clearance_m':.021,'fuzzy_score':.9}
        back={'direction':'backward','distance_m':.075,'clearance_gain_m':.05,'end_clearance_m':.037,'fuzzy_score':.6}
        self.assertEqual(min([side,back],key=separation_preference)['direction'],'backward')
        back['repeat_penalty']=.35
        self.assertEqual(min([side,back],key=separation_preference)['direction'],'right')

    def test_failed_direction_has_bounded_cooldown_not_a_permanent_ban(self):
        from go1_navigation.retreat_memory import RetreatMemory
        memory=RetreatMemory();memory.record('right',(0.,0.,0.),(0.,0.,0.),10.,False)
        self.assertTrue(memory.cooling_down('right',(0.,0.,0.),11.))
        self.assertFalse(memory.cooling_down('backward',(0.,0.,0.),11.))
        self.assertFalse(memory.cooling_down('right',(0.,0.,0.),15.))
