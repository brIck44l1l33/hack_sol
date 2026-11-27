"""Candidate routes distinguish undoing travel from necessary maze turns."""
import unittest
from unittest.mock import patch
from types import SimpleNamespace as S
from go1_navigation.exploration_retrace import route_retrace_distance
from go1_navigation.exploration import exploration_preference
import test_t5_exploration034 as fixtures


class ExplorationRetraceTests(unittest.TestCase):
    def trail(self):return [(x/5.,0.) for x in range(16)]

    def test_return_along_travel_is_detected_even_with_unvisited_endpoint(self):
        route=[(3.,0.),(2.,0.),(1.5,0.),(1.5,1.)]
        self.assertGreater(route_retrace_distance(route,self.trail(),(3.,0.,0.)),1.)

    def test_continuation_and_new_side_branch_do_not_retrace(self):
        for route in ([(3.,0.),(5.,0.)],[(3.,0.),(3.,2.)]):
            with self.subTest(route=route):
                self.assertLess(route_retrace_distance(route,self.trail(),(3.,0.,0.)),.1)

    def test_body_yaw_cannot_turn_a_new_route_into_return(self):
        for heading in (0.,1.57,3.14):
            self.assertLess(route_retrace_distance([(3.,0.),(5.,0.)],self.trail(),(3.,0.,heading)),.1)

    def test_return_through_bend_matches_history_instead_of_endpoint_bearing(self):
        history=[(x/5.,0.) for x in range(11)]+[(2.,y/5.) for y in range(1,11)]
        route=[(2.,2.),(2.,0.),(0.,0.)]
        self.assertGreater(route_retrace_distance(route,history,(2.,2.,1.57)),1.5)

    def test_short_retreat_does_not_count_as_a_long_return(self):
        route=[(3.,0.),(2.8,0.),(2.8,2.)]
        self.assertLess(route_retrace_distance(route,self.trail(),(3.,0.,0.)),.4)

    def test_unrecorded_gap_and_displaced_history_are_not_a_retrace(self):
        route=[(3.,0.),(1.,0.)]
        self.assertEqual(route_retrace_distance(route,[(0.,0.),(3.,0.)],(3.,0.,0.)),0.)
        self.assertEqual(route_retrace_distance(route,[(x,y+1.) for x,y in self.trail()],(3.,0.,0.)),0.)

    def test_crossing_does_not_jump_to_distant_older_part_of_history(self):
        history=[(0.,y/5.) for y in range(6)]+[(x/5.,1.) for x in range(1,6)]
        history += [(1.,1.-y/5.) for y in range(1,6)]+[(1.-x/5.,0.) for x in range(1,6)]
        self.assertLess(route_retrace_distance([(0.,0.),(0.,-1.)],history,(0.,0.,0.)),.1)

    def test_fresh_candidate_beats_visited_one_even_with_less_goal_progress(self):
        old={'xy':(1.,0.),'priority_tier':0,'previously_visited':True,'score':-1000.}
        fresh={'xy':(3.,2.),'priority_tier':2,'previously_visited':False,'score':1000.}
        self.assertEqual(min([old,fresh],key=exploration_preference),fresh)

    def test_ranking_detects_return_and_keeps_it_as_fallback(self):
        owner=fixtures.Exploration034().owner();owner.exploration_pose_history=self.trail()
        old={'xy':(1.5,1.),'priority_tier':0,'score':-1000.,'view_signature':frozenset({(1,1)})}
        fresh={'xy':(3.,2.),'priority_tier':2,'score':1000.,'view_signature':frozenset({(3,2)})}
        routes={old['xy']:[(3.,0.),(2.,0.),(1.5,0.),old['xy']],fresh['xy']:[(3.,0.),fresh['xy']]}
        grid=S(candidates=lambda *a,**k:[dict(old),dict(fresh)],route_to=lambda robot,xy:routes[tuple(xy)])
        with patch('go1_navigation.exploration.route_effort',return_value=(0.,0.)),patch(
                'go1_navigation.exploration.route_views',return_value=frozenset()):
            items=owner.exploration_candidates(grid,(3.,0.,0.),(0.,0.),[],10.,False)
        self.assertEqual([i['xy'] for i in items],[fresh['xy'],old['xy']])
        self.assertFalse(items[1]['previously_visited'])
        self.assertEqual(items[1]['route_retrace_tier'],1)
        self.assertEqual(owner.guidance_status['ranked_candidates'][1]['route_retrace_tier'],1)
        # No blanket ban on a necessary return when other branches are absent.
        owner.guidance_cache=None
        grid.candidates=lambda *a,**k:[dict(old)]
        with patch('go1_navigation.exploration.route_effort',return_value=(0.,0.)),patch(
                'go1_navigation.exploration.route_views',return_value=frozenset()):
            self.assertEqual(len(owner.exploration_candidates(grid,(3.,0.,0.),(0.,0.),[],11.,False)),1)

    def test_rolling_history_invalidates_cached_decision_at_capacity(self):
        owner=fixtures.Exploration034().owner();owner.exploration_pose_history=[(x/5.,0.) for x in range(1024)]
        owner.exploration_history_revision=10
        calls=[];item={'xy':(202.,1.),'score':0.,'priority_tier':0}
        def candidates(*a,**k):calls.append(1);return [dict(item)]
        grid=S(candidates=candidates,route_to=lambda robot,xy:[robot,xy])
        with patch('go1_navigation.exploration.route_effort',return_value=(0.,0.)),patch(
                'go1_navigation.exploration.route_views',return_value=frozenset()):
            owner.exploration_candidates(grid,(205.,0.,0.),(300.,0.),[],10.,False)
            owner.observe_exploration_pose((205.,0.,0.))
            self.assertEqual(len(owner.exploration_pose_history),1024)
            owner.exploration_candidates(grid,(205.,0.,0.),(300.,0.),[],10.1,False)
            owner.exploration_candidates(grid,(205.,0.,0.),(300.,0.),[],10.2,False)
        self.assertEqual(len(calls),2)
        self.assertTrue(owner.guidance_status['guidance_cached'])
