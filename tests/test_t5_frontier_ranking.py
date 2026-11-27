"""Selection must reveal new space, respect walls and explain backtracking."""
import math
import unittest
import numpy as np
from test_t5_frontiers import message
from go1_navigation.frontiers import FrontierMap
from go1_navigation.frontier_ranking import FrontierRanking,free_line

class VisibleFrontierTests(unittest.TestCase):
    def room(self):
        a=np.full((60,60),100,dtype=int);a[10:50,10:40]=0;a[10:50,40:]=-1
        return a,FrontierMap(message(a),.2)
    def candidate(self):
        return {'xy':(3.5,3.),'yaw':0.,'frontier':(3.95,3.),'distance':.5}
    def test_goal_on_known_ground_without_visible_unknown_is_not_exploration(self):
        g=FrontierMap(message(np.zeros((60,60),dtype=int)),.2)
        self.assertIsNone(FrontierRanking().assess(g,self.candidate(),(3.,3.),(6.,3.)))
    def test_wall_between_viewpoint_and_selected_frontier_rejects_goal(self):
        a,g=self.room();a[10:50,37]=100;g=FrontierMap(message(a),.2)
        self.assertFalse(free_line(g,(3.5,3.),(3.95,3.)))
        self.assertIsNone(FrontierRanking().assess(g,self.candidate(),(3.,3.),(6.,3.)))
    def test_unknown_behind_wall_does_not_add_information(self):
        a,g=self.room();a[10:50,39]=100;g=FrontierMap(message(a),.2)
        self.assertEqual(FrontierRanking().visible_unknown(g,(3.5,3.),0.),set())
    def test_candidate_facing_away_from_boundary_is_rejected(self):
        _,g=self.room();item={**self.candidate(),'yaw':math.pi}
        self.assertIsNone(FrontierRanking().assess(g,item,(3.,3.),(6.,3.)))
    def test_frontier_ahead_has_new_information_and_forward_reason(self):
        _,g=self.room();item=FrontierRanking().assess(g,self.candidate(),(3.,3.),(6.,3.))
        self.assertIsNotNone(item);self.assertGreaterEqual(item['new_unknown_boundary_m'],.15)
        self.assertFalse(item['backtracking']);self.assertEqual(item['priority_tier'],0)
    def test_completed_view_does_not_get_selected_again_without_new_information(self):
        _,g=self.room();ranking=FrontierRanking();item=ranking.assess(g,self.candidate(),(3.,3.),(6.,3.))
        ranking.record(item)
        self.assertIsNone(ranking.assess(g,self.candidate(),(3.,3.),(6.,3.)))
    def test_newly_revealed_boundary_can_be_visited_from_same_known_area(self):
        a,g=self.room();ranking=FrontierRanking();item=ranking.assess(g,self.candidate(),(3.,3.),(6.,3.));ranking.record(item)
        a[10:50,40:43]=0;g=FrontierMap(message(a),.2)
        new={**self.candidate(),'frontier':(4.25,3.)}
        self.assertIsNotNone(ranking.assess(g,new,(3.,3.),(6.,3.)))
    def test_backtracking_is_available_when_only_unexplored_opening_is_behind(self):
        _,g=self.room();item=FrontierRanking().assess(g,self.candidate(),(4.8,3.),(6.,3.))
        self.assertIsNotNone(item);self.assertTrue(item['backtracking'])
        self.assertEqual(item['selection_reason'],'return_to_unexplored_branch')
    def test_forward_unknown_wins_over_nearer_rear_boundary(self):
        a=np.full((60,80),100,dtype=int);a[15:45,10:65]=0;a[15:45,:10]=-1;a[15:45,65:]=-1
        grid=FrontierMap(message(a),.2);items=grid.candidates((2.5,3.),(10.,3.))
        self.assertTrue(items);self.assertGreater(items[0]['frontier'][0],6.)
        self.assertFalse(items[0]['backtracking'])
    def test_order_is_deterministic(self):
        _,g=self.room()
        first=g.candidates((3.,3.),(6.,3.));second=g.candidates((3.,3.),(6.,3.))
        self.assertEqual(first,second)
    def test_occluded_diagonal_cannot_cut_a_wall_corner(self):
        a=np.zeros((20,20),dtype=int);a[9,10]=100;g=FrontierMap(message(a),.1)
        self.assertFalse(free_line(g,(.95,.95),(1.05,1.05)))
    def test_invalid_ranking_parameters_are_rejected(self):
        for kw in ({'view_range':0.},{'view_fov':7.},{'min_new_boundary':float('nan')}):
            with self.assertRaises(ValueError):FrontierRanking(**kw)
