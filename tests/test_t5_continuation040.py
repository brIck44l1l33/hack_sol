"""Continue a mapped corridor before revisiting a room for predicted information."""
import unittest
from unittest.mock import patch
from types import SimpleNamespace as S
import numpy as np
import test_t5_exploration034 as fixtures
from test_t5_frontiers import message
from go1_navigation.frontiers import FrontierMap,temporary_frontier_retry
from go1_navigation.frontier_ranking import FrontierRanking,information_as_preference
from go1_navigation.exploration import exploration_preference


class Continuation040Tests(unittest.TestCase):
    def test_low_incremental_gain_forward_beats_high_gain_return(self):
        forward={'xy':(5.,0.),'route_retrace_tier':0,'information_tier':1,'priority_tier':4,'score':1000.}
        rear={'xy':(1.,0.),'route_retrace_tier':1,'information_tier':0,'priority_tier':0,'score':-1000.}
        self.assertEqual(min([rear,forward],key=exploration_preference),forward)

    def test_visited_endpoint_loses_before_information_tier(self):
        forward={'xy':(5.,0.),'previously_visited':False,'information_tier':1,'score':1000.}
        rear={'xy':(1.,0.),'previously_visited':True,'information_tier':0,'score':-1000.}
        self.assertEqual(min([rear,forward],key=exploration_preference),forward)

    def test_real_discovery_keeps_small_visible_continuation_before_ranking(self):
        a=np.full((40,100),100);a[5:35,10:90]=0;a[5:35,:10]=-1;a[5:35,90:]=-1
        grid=FrontierMap(message(a),.2);owner=fixtures.Exploration034().owner()
        owner.frontier_ranking=FrontierRanking(strict=False,reject_low_information=True,min_new_boundary=.25)
        owner.frontier_ranking.visible_unknown=lambda g,xy,angle:({(20,90)} if xy[0]>5. else {(y,9) for y in range(10,20)})
        owner.exploration_pose_history=[(x/5.,2.) for x in range(10,26)]
        with patch('go1_navigation.exploration.route_views',return_value=frozenset()):
            items=owner.exploration_candidates(grid,(5.,2.,0.),(0.,2.),[],10.,False)
        self.assertTrue(items)
        self.assertGreater(items[0]['xy'][0],5.)
        self.assertTrue(items[0]['low_information'])
        self.assertTrue(items[0]['information_preference_only'])
        self.assertTrue(any(x['route_retrace_tier']==1 for x in items))
        self.assertTrue(owner.frontier_ranking.reject_low_information)

    def test_discovery_policy_preserves_strict_mode_and_does_not_mutate_owner(self):
        strict=FrontierRanking(strict=True,reject_low_information=True)
        self.assertIs(information_as_preference(strict),strict)
        original=FrontierRanking(strict=False,reject_low_information=True)
        relaxed=information_as_preference(original)
        self.assertIsNot(relaxed,original);self.assertFalse(relaxed.reject_low_information)
        self.assertTrue(original.reject_low_information)

    def test_information_preference_still_rejects_occluded_unknown(self):
        a=np.full((40,60),100);a[5:35,5:40]=0;a[5:35,40:]=-1;a[5:35,35]=100
        grid=FrontierMap(message(a),.2)
        rank=information_as_preference(FrontierRanking(strict=False,reject_low_information=True))
        self.assertIsNone(rank.assess(grid,{'xy':(3.,2.),'yaw':0.,'frontier':(3.9,2.),'distance':1.},(2.,2.),(5.,2.)))

    def test_continuation_is_not_removed_by_pre_history_top24_limit(self):
        owner=fixtures.Exploration034().owner()
        owner.exploration_pose_history=[(x/5.,0.) for x in range(16)]
        rear=[{'xy':(1.5,1.+i),'score':-1000.,'priority_tier':0} for i in range(25)]
        forward={'xy':(4.,0.),'score':1000.,'priority_tier':2}
        def candidates(*a,limit=8,**kw):
            pool=[dict(x) for x in [*rear,forward]]
            return pool if limit is None else pool[:limit]
        def route(robot,xy):
            return [robot,xy] if tuple(xy)==forward['xy'] else [robot,(1.5,0.),xy]
        grid=S(candidates=candidates,route_to=route)
        with patch('go1_navigation.exploration.route_effort',return_value=(0.,0.)),patch(
                'go1_navigation.exploration.route_views',return_value=frozenset()):
            items=owner.exploration_candidates(grid,(3.,0.,0.),(0.,0.),[],10.,False)
        self.assertEqual(items[0]['xy'],forward['xy'])
        self.assertEqual(len(items),26)
        self.assertEqual(len(owner.guidance_status['ranked_candidates']),24)

    def test_cooldown_alone_cannot_send_robot_back_to_old_room(self):
        owner=fixtures.Exploration034().owner()
        owner.exploration_pose_history=[(x/5.,0.) for x in range(16)]
        rear={'xy':(1.5,1.),'score':-1000.,'priority_tier':0}
        forward={'xy':(4.,0.),'score':1000.,'priority_tier':2}
        def candidates(robot,final,excluded=(),**kw):
            return [dict(rear)] if excluded else [dict(rear),dict(forward)]
        grid=S(candidates=candidates,route_to=lambda robot,xy:
            [robot,xy] if tuple(xy)==forward['xy'] else [robot,(1.5,0.),xy])
        with patch('go1_navigation.exploration.route_effort',return_value=(0.,0.)),patch(
                'go1_navigation.exploration.route_views',return_value=frozenset()):
            items=owner.exploration_candidates(grid,(3.,0.,0.),(0.,0.),[forward['xy']],10.,False)
            self.assertEqual(items,[])
            self.assertEqual(owner.guidance_status['selection_mode'],'waiting_continuation_cooldown')
            self.assertEqual(temporary_frontier_retry(grid,(3.,0.),(0.,0.),[(forward['xy'],12.)],10.,
                ranking=information_as_preference(owner.frontier_ranking)),12.)
            items=owner.exploration_candidates(grid,(3.,0.,0.),(0.,0.),[],12.,False)
        self.assertEqual(items[0]['xy'],forward['xy'])
