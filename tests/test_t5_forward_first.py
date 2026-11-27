import math
import unittest
from types import SimpleNamespace as S
from unittest.mock import patch
from go1_navigation.front_heading import departure_preference
from go1_navigation.checked_retreat import retreat_choices
from go1_navigation.retreat_memory import RetreatMemory
from test_t5_checked_retreat import scene


class ForwardFirstTests(unittest.TestCase):
    def test_any_negative_departure_is_rear_including_95_degrees(self):
        angle=math.radians(95)
        self.assertEqual(departure_preference([(2.,2.),(2.+math.cos(angle),2.+math.sin(angle))],(2.,2.,0.))[0],2)

    def test_frontier_limit_prefers_goal_progress_before_body_heading(self):
        import numpy as np
        from go1_navigation.frontiers import FrontierMap
        from go1_navigation.frontier_ranking import FrontierRanking
        from test_t5_frontiers import message
        a=np.full((60,100),100);a[10:50,10:90]=0;a[10:50,:10]=-1;a[10:50,90:]=-1
        grid=FrontierMap(message(a),.245)
        selected=grid.candidates((5.,3.),(0.,3.),limit=1,
            ranking=FrontierRanking(strict=False),heading=0.)
        self.assertTrue(selected);self.assertLess(selected[0]['xy'][0],5.)

    def guidance(self,candidates):
        from go1_navigation.exploration import ExplorationGuidance
        m=ExplorationGuidance();m.exploration_enabled=True;m.exploration_period=1.
        m.exploration_turn_weight=.35;m.exploration_tight_weight=1.;m.frontier_ranking=S()
        m.guidance_cache=None;m.map_generation=1
        g=S(candidates=lambda *a,**kw:candidates,
            route_to=lambda robot,xy:[robot,xy])
        with patch('go1_navigation.exploration.route_effort',return_value=(0.,0.)),patch('go1_navigation.exploration.route_views',return_value=frozenset()):
            return m.exploration_candidates(g,(2.,2.,0.),(10.,2.),[],10.,False)

    def test_goal_priority_beats_current_body_heading_without_deleting_fallback(self):
        front={'xy':(3.,2.),'score':100.,'priority_tier':1}
        back={'xy':(1.,2.),'score':-100.,'priority_tier':0}
        result=self.guidance([back,front])
        self.assertEqual(result[0]['xy'],back['xy']);self.assertEqual(len(result),2)

    def test_dead_end_keeps_rear_branch_available(self):
        result=self.guidance([{'xy':(1.,2.),'score':0.,'priority_tier':0}])
        self.assertEqual(len(result),1);self.assertEqual(result[0]['departure_tier'],2)

    def test_forward_side_and_back_routes_have_distinct_preference(self):
        robot=(2.,2.,0.)
        self.assertEqual(departure_preference([(2.,2.),(3.,2.)],robot)[0],0)
        self.assertEqual(departure_preference([(2.,2.),(2.,3.)],robot)[0],1)
        self.assertEqual(departure_preference([(2.,2.),(1.,2.)],robot)[0],2)

    def test_path_start_not_goal_bearing_determines_preference(self):
        # Endpoint ahead but required initial motion behind an obstacle.
        self.assertEqual(departure_preference([(2.,2.),(1.5,2.),(1.5,3.),(3.,3.)],(2.,2.,0.))[0],2)
        # Endpoint behind, initially forward through a looping corridor.
        self.assertEqual(departure_preference([(2.,2.),(2.5,2.),(2.5,3.),(1.,3.)],(2.,2.,0.))[0],0)

    def test_heading_wrap_and_short_paths(self):
        self.assertEqual(departure_preference([(2.,2.),(1.,2.)],(2.,2.,math.pi))[0],0)
        self.assertEqual(departure_preference([(2.,2.),(2.1,2.)],(2.,2.,0.))[0],0)
        self.assertEqual(departure_preference([], (2.,2.,0.))[0],3)

    def choices(self,data=None,memory=None):
        return retreat_choices(data or scene(),(3.,2.),nearest=True,free_sweep=True,
            surface=S(at_map=lambda *args:0),memory=memory,now=10.)[0]

    def test_open_recovery_prefers_front_and_keeps_all_eight_directions(self):
        choices=self.choices()
        self.assertEqual(choices[0]['direction'],'forward')
        self.assertEqual(len(choices),8)

    def test_blocked_front_uses_side_before_reverse(self):
        # Wall across the front blocks every forward option, but sides are clear.
        data=scene([(2.42,y) for y in (1.7,1.9,2.,2.1,2.3)])
        choices=self.choices(data)
        self.assertTrue(choices);self.assertIn(choices[0]['direction'],('left','right'))
        self.assertIn('backward',{x['direction'] for x in choices})

    def test_failed_front_and_side_moves_allow_reverse_as_last_resort(self):
        memory=RetreatMemory()
        for name in ('forward','forward_left','forward_right','left','right'):
            memory.record(name,(2.,2.,0.),(2.,2.,0.),9.,False)
        choices=self.choices(memory=memory)
        self.assertIn(choices[0]['direction'],('backward','back_left','back_right'))

    def test_failed_forward_option_does_not_repeat_just_due_to_forward_preference(self):
        memory=RetreatMemory();memory.record('forward',(2.,2.,0.),(2.,2.,0.),9.,False)
        self.assertNotEqual(self.choices(memory=memory)[0]['direction'],'forward')


if __name__=='__main__':unittest.main()
