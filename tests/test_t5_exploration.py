"""Exercise information guidance without weakening native motion checks."""
import math
from pathlib import Path
from types import SimpleNamespace as S
import unittest
from unittest.mock import patch
import numpy as np
import yaml
from test_t5_frontiers import message
from go1_navigation.frontiers import FrontierMap
from go1_navigation.frontier_ranking import FrontierRanking,free_line
from go1_navigation.exploration import (ExplorationGuidance,important_unknown,
    sampled_route,route_views,route_effort)

ROOT=Path(__file__).resolve().parents[1]


class InformationPolicyTests(unittest.TestCase):
    def ranker(self):
        return FrontierRanking(strict=False,min_unknown_area=.08,reject_low_information=True,min_new_boundary=.25)

    def room(self):
        a=np.full((60,80),100,dtype=int);a[10:50,10:50]=0;a[10:50,50:]=-1
        return FrontierMap(message(a),.2)

    def candidate(self):return {'xy':(4.5,3.),'yaw':0.,'frontier':(4.95,3.),'distance':1.}

    def test_isolated_unknown_pixel_is_not_a_destination_and_stays_unknown(self):
        a=np.zeros((50,50),dtype=int);a[25,30]=-1
        g=FrontierMap(message(a),.15);before=g.grid.copy()
        self.assertEqual(g.candidates((2.,2.5),(4.,2.5),ranking=self.ranker()),[])
        np.testing.assert_array_equal(g.grid,before)
        self.assertEqual(g.grid[25,30],-1)

    def test_patch_area_is_in_square_metres_at_different_resolutions(self):
        for res,small,big in ((.1,2,3),(.05,4,6)):
            a=np.zeros((40,40),dtype=int);a[2:2+small,2:2+small]=-1;a[20:20+big,20:20+big]=-1
            g=FrontierMap(message(a,res),.05);mask=important_unknown(g,.08)
            self.assertFalse(mask[2,2]);self.assertTrue(mask[20,20])

    def test_large_unexplored_opening_remains_a_goal(self):
        g=self.room();items=g.candidates((3.,3.),(7.,3.),ranking=self.ranker())
        self.assertTrue(items)
        self.assertTrue(all(x['new_unknown_boundary_m']>=.25 for x in items))

    def test_low_information_is_rejected_even_with_relaxed_body_yaw(self):
        g=self.room();r=self.ranker();r.visible_unknown=lambda *a:{(30,50)}
        self.assertIsNone(r.assess(g,self.candidate(),(3.,3.),(7.,3.)))

    def test_important_unknown_behind_wall_does_not_create_a_view(self):
        g=self.room();g.grid[:,49]=100
        self.assertEqual(self.ranker().visible_unknown(g,(4.5,3.),0.),set())

    def test_return_to_a_real_unexplored_branch_is_still_available(self):
        g=self.room();item=self.ranker().assess(g,self.candidate(),(5.5,3.),(7.,3.))
        self.assertIsNotNone(item);self.assertTrue(item['backtracking'])

    def test_view_memory_does_not_claim_the_whole_unseen_branch_was_mapped(self):
        g=self.room();r=self.ranker();item=r.assess(g,self.candidate(),(3.,3.),(7.,3.));r.record(item)
        self.assertIsNone(r.assess(g,self.candidate(),(3.,3.),(7.,3.)))
        other={**self.candidate(),'xy':(4.,3.)}
        self.assertIsNotNone(r.assess(g,other,(3.,3.),(7.,3.)))
        self.assertTrue(np.any(g.unknown))

    def test_prediction_of_future_views_does_not_record_visits_or_modify_map(self):
        g=self.room();r=self.ranker();before=g.grid.copy()
        result=route_views(g,r,[(3.,3.),(4.5,3.)])
        self.assertTrue(result);self.assertEqual(r.visits,[]);self.assertEqual(r.view_visits,[])
        np.testing.assert_array_equal(g.grid,before)

    def test_guidance_route_does_not_cross_wall_or_unknown(self):
        a=np.zeros((60,60),dtype=int);a[10:50,30]=100
        g=FrontierMap(message(a),.15);route=g.route_to((2.,3.),(4.,3.))
        self.assertTrue(route)
        self.assertTrue(all(free_line(g,a,b) for a,b in zip(route,route[1:])))
        a[:,30]=100;g=FrontierMap(message(a),.15)
        self.assertEqual(g.route_to((2.,3.),(4.,3.)),[])

    def test_diagonal_guidance_route_cannot_cut_a_wall_corner(self):
        a=np.zeros((12,12),dtype=int);a[:,6]=100;a[6,:]=100
        g=FrontierMap(message(a),.01)
        self.assertEqual(g.route_to((.5,.5),(.75,.75)),[])

    def test_route_samples_follow_l_turn_without_interpolating_through_wall(self):
        points=sampled_route([(0.,0.),(1.,0.),(1.,1.)],spacing=.25)
        self.assertTrue(all(abs(x-1.)<1e-9 or abs(y)<1e-9 for x,y in points))
        self.assertLessEqual(len(points),8)

    def test_turn_effort_penalizes_reversal_more_than_forward(self):
        g=FrontierMap(message(np.zeros((80,80),dtype=int)),.2)
        straight=route_effort(g,[(3.,3.),(4.,3.)],0.)[0]
        reverse=route_effort(g,[(3.,3.),(2.,3.)],0.)[0]
        self.assertLess(straight,reverse)

    def owner(self):
        o=ExplorationGuidance();o.exploration_enabled=True;o.exploration_period=1.
        o.exploration_turn_weight=.35;o.exploration_tight_weight=1.
        o.guidance_cache=None;o.guidance_status={};o.frontier_ranking=self.ranker();o.map_generation=1
        o.observation_cache=None
        return o

    def test_only_unknown_opening_is_not_removed_by_its_own_approach_prediction(self):
        g=self.room();o=self.owner()
        items=o.exploration_candidates(g,(3.,3.,0.),(7.,3.),[],10.,False)
        self.assertTrue(items)
        self.assertEqual(o.guidance_status['candidates_kept'],len(items))

    def test_known_final_route_defers_views_it_will_cover_without_erasing_them(self):
        g=self.room();o=self.owner()
        candidate=o.frontier_ranking.assess(g,self.candidate(),(3.,3.),(4.5,3.))
        with patch.object(g,'candidates',return_value=[candidate]):
            items=o.exploration_candidates(g,(3.,3.,0.),(4.5,3.),[],10.,True)
        self.assertEqual(items,[])
        self.assertEqual(o.guidance_status['candidates_deferred_route_view'],1)
        self.assertEqual(o.frontier_ranking.visits,[])

    def test_decision_cache_is_bounded_in_sim_time(self):
        g=self.room();o=self.owner()
        with patch.object(g,'candidates',wraps=g.candidates) as call:
            first=o.exploration_candidates(g,(3.,3.,0.),(7.,3.),[],10.,False)
            again=o.exploration_candidates(g,(3.,3.,0.),(7.,3.),[],10.5,False)
            self.assertEqual(first,again);self.assertEqual(call.call_count,1)
            o.exploration_candidates(g,(3.,3.,0.),(7.,3.),[],11.1,False)
            self.assertEqual(call.call_count,2)

    def test_new_goal_and_clock_reset_invalidate_cached_guidance(self):
        g=self.room();o=self.owner()
        with patch.object(g,'candidates',wraps=g.candidates) as call:
            o.exploration_candidates(g,(3.,3.,0.),(7.,3.),[],10.,False)
            o.exploration_candidates(g,(3.,3.,0.),(6.,3.),[],10.1,False)
            o.exploration_candidates(g,(3.,3.,0.),(6.,3.),[],0.,False)
            self.assertEqual(call.call_count,3)

    def observation(self,a):
        o=self.owner();g=FrontierMap(message(a),.1)
        o.now=lambda:15.;o.route_geometry=lambda:(g,None);o.map_generation=2
        o.exploration_candidate={'view_signature':frozenset({(30,30),(31,30),(32,30)})}
        return o

    def test_early_handover_requires_actual_new_map_and_minimum_motion(self):
        o=self.observation(np.zeros((60,60),dtype=int))
        self.assertFalse(o.frontier_observed((2.,2.,0.),(2.,2.,0.),10.,1))
        self.assertFalse(o.frontier_observed((2.5,2.,0.),(2.,2.,0.),14.,1))
        self.assertFalse(o.frontier_observed((2.5,2.,0.),(2.,2.,0.),10.,2))
        self.assertTrue(o.frontier_observed((2.5,2.,0.),(2.,2.,0.),10.,1))

    def test_prediction_or_unknown_map_never_triggers_observed_handover(self):
        a=np.zeros((60,60),dtype=int);a[29:32,29:34]=-1
        o=self.observation(a)
        self.assertFalse(o.frontier_observed((2.5,2.,0.),(2.,2.,0.),10.,1))

    def test_unknown_outside_new_map_is_not_counted_as_observed(self):
        o=self.observation(np.zeros((20,20),dtype=int))
        self.assertFalse(o.frontier_observed((2.5,2.,0.),(2.,2.,0.),10.,1))

    def test_actual_map_can_reveal_an_obstacle_without_requiring_a_visit(self):
        o=self.observation(np.full((60,60),100,dtype=int))
        self.assertTrue(o.frontier_observed((2.5,2.,0.),(2.,2.,0.),10.,1))

    def test_configuration_activates_hard_information_filters(self):
        p=yaml.safe_load((ROOT/'src/go1_navigation/config/mission.yaml').read_text())['go1_t5_mission']['ros__parameters']
        self.assertTrue(p['information_aware_exploration']);self.assertTrue(p['frontier_reject_low_information'])
        self.assertEqual(p['frontier_min_unknown_area_m2'],.08)
        self.assertEqual(p['frontier_min_new_boundary_m'],.25)

    def test_fine_grid_unknown_between_sample_centres_is_not_observed(self):
        o=self.owner();a=np.zeros((400,400),dtype=int);a[301,301]=-1
        grid=FrontierMap(message(a,.01),.1)
        o.route_geometry=lambda:(grid,None);o.now=lambda:15.;o.map_generation=2
        o.exploration_candidate={'view_signature':frozenset({(30,30)})}
        self.assertFalse(o.frontier_observed((2.5,2.,0.),(2.,2.,0.),10.,1))

    def test_invalid_patch_size_is_rejected(self):
        for value in (-.1,float('nan'),float('inf')):
            with self.assertRaises(ValueError):FrontierRanking(min_unknown_area=value)
