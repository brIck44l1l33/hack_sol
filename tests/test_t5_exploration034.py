"""Useful unknown-space targets, actual travel memory and necessary backtracking."""
import unittest
from types import SimpleNamespace as S
from unittest.mock import patch
import numpy as np
from go1_navigation.exploration import ExplorationGuidance,exploration_preference
from go1_navigation.frontier_ranking import FrontierRanking
from go1_navigation.frontiers import FrontierMap
from test_t5_frontiers import message

class Exploration034(unittest.TestCase):
    def owner(self):
        m=ExplorationGuidance();m.exploration_enabled=True;m.exploration_period=1.
        m.exploration_turn_weight=.35;m.exploration_tight_weight=1.
        m.frontier_ranking=FrontierRanking(strict=False,min_new_boundary=.25)
        m.map_generation=1;m.guidance_cache=None;m.guidance_status={}
        m.exploration_pose_history=[]
        return m
    def candidates(self,m,items,current=frozenset()):
        g=S(candidates=lambda *a,**k:[dict(x) for x in items],route_to=lambda robot,xy:[robot,xy])
        with patch('go1_navigation.exploration.route_effort',return_value=(0.,0.)),patch(
                'go1_navigation.exploration.route_views',side_effect=[current,frozenset()]):
            return m.exploration_candidates(g,(2.,2.,0.),(10.,2.),[],10.,False)
    def test_already_visible_rear_information_loses_to_new_side_branch(self):
        m=self.owner()
        rear={'xy':(1.,2.),'score':-100.,'priority_tier':0,'new_unknown_boundary_m':.35,'view_signature':frozenset({(1,1),(1,2)})}
        new={'xy':(2.,3.),'score':100.,'priority_tier':1,'new_unknown_boundary_m':.5,'view_signature':frozenset({(3,1),(3,2)})}
        result=self.candidates(m,[rear,new],rear['view_signature'])
        self.assertEqual(result[0]['xy'],new['xy'])
        self.assertEqual(result[1]['information_tier'],1)
    def test_only_backtracking_route_is_retained(self):
        m=self.owner();rear={'xy':(1.,2.),'score':0.,'priority_tier':2}
        self.assertEqual(len(self.candidates(m,[rear])),1)
    def test_actual_travel_memory_covers_positions_not_selected_as_goals(self):
        m=self.owner();m.observe_exploration_pose((1.,2.,0.));m.observe_exploration_pose((1.3,2.,0.))
        old={'xy':(1.1,2.),'score':-100.,'priority_tier':1}
        fresh={'xy':(2.,3.),'score':100.,'priority_tier':1}
        result=self.candidates(m,[old,fresh]);self.assertEqual(result[0]['xy'],fresh['xy'])
        self.assertTrue(result[1]['previously_visited'])
    def test_same_unknown_signature_from_shifted_viewpoint_is_not_new(self):
        grid=FrontierMap(message(np.zeros((80,80),dtype=int)),.1)
        r=FrontierRanking(strict=False,reject_low_information=True,min_new_boundary=.25)
        r.visible_unknown=lambda *a:{(30,40),(31,40),(32,40),(33,40)}
        a={'xy':(3.,3.),'yaw':0.,'frontier':(3.8,3.),'distance':1.}
        first=r.assess(grid,a,(2.,3.),(7.,3.));self.assertIsNotNone(first);r.record(first)
        self.assertIsNone(r.assess(grid,{**a,'xy':(2.5,3.)},(2.,3.),(7.,3.)))
        r.visible_unknown=lambda *a:{(30,45),(31,45),(32,45),(33,45)}
        self.assertIsNotNone(r.assess(grid,a,(2.,3.),(7.,3.)))
    def test_map_update_invalidates_decision_cache_even_without_robot_motion(self):
        m=self.owner();items=[{'xy':(3.,2.),'priority_tier':0,'score':0.}]
        self.candidates(m,items);m.map_generation=2
        self.candidates(m,items)
        self.assertEqual(m.guidance_status['guidance_map_generation'],2)
    def test_same_goal_priority_prefers_body_heading_as_a_tiebreaker(self):
        front={'xy':(3.,2.),'priority_tier':0,'departure_tier':0,'score':100.}
        rear={'xy':(1.,2.),'priority_tier':0,'departure_tier':2,'score':-100.}
        self.assertIs(min([front,rear],key=exploration_preference),front)
