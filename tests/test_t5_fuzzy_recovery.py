import math
import unittest
from go1_navigation.fuzzy_recovery import rank_fuzzy,fuzzy_score


def candidate(direction,gain,room,goal=0.,valid=True,tried=False):
    return dict(direction=direction,clearance_gain_m=gain,end_clearance_m=room,goal_gain_m=goal,
                distance_m=.1,valid=valid,tried=tried)


class FuzzyTests(unittest.TestCase):
    def test_invalid_geometry_cannot_win_even_with_attractive_features(self):
        items=[candidate('right',10.,10.,10.,valid=False),candidate('left',.05,.04)]
        ranked=rank_fuzzy(items);self.assertEqual([x['direction'] for x in ranked],['left'])

    def test_separation_can_outweigh_a_small_step_toward_goal(self):
        items=[candidate('left',.10,.08,-.02),candidate('backward',.02,.015,.03)]
        self.assertEqual(rank_fuzzy(items)[0]['direction'],'left')

    def test_backward_remains_available_when_it_is_the_only_proven_exit(self):
        self.assertEqual(rank_fuzzy([candidate('backward',.05,.04,-.1)])[0]['direction'],'backward')

    def test_missing_nonfinite_or_unbounded_inputs_are_rejected(self):
        for field in ('clearance_gain_m','end_clearance_m','goal_gain_m','distance_m'):
            for value in (None,float('nan'),float('inf')):
                item=candidate('left',.05,.04);item[field]=value
                self.assertEqual(rank_fuzzy([item]),[])
        item=candidate('left',.05,.04);item['distance_m']=.2
        self.assertEqual(rank_fuzzy([item]),[])

    def test_fuzzy_selector_never_introduces_rotation_forward_or_diagonal_action(self):
        items=[candidate('forward',.1,.1),candidate('diagonal',.1,.1),candidate('spin',.1,.1)]
        self.assertEqual(rank_fuzzy(items),[])

    def test_rules_are_explainable_and_scores_bounded(self):
        for gain in (0.,.01,.03,.1):
            for room in (.005,.02,.1):
                score,rules=fuzzy_score(candidate('left',gain,room))
                self.assertTrue(math.isfinite(score));self.assertTrue(0<=score<=1)
                self.assertTrue(rules);self.assertTrue(all('rule' in x and 'activation' in x for x in rules))

    def test_repeated_direction_is_a_penalty_not_a_permission_to_move_elsewhere(self):
        first=fuzzy_score(candidate('left',.1,.08))[0]
        again=fuzzy_score(candidate('left',.1,.08,tried=True))[0]
        self.assertLess(again,first)
        self.assertEqual(rank_fuzzy([candidate('left',.1,.08,tried=True)])[0]['direction'],'left')

    def test_no_safe_candidates_means_no_choice(self):self.assertEqual(rank_fuzzy([]),[])

    def test_more_goal_progress_does_not_reduce_an_equal_clearance_score(self):
        scores=[fuzzy_score(candidate('left',.05,.04,goal=g))[0] for g in (-.1,-.04,0.,.04,.1)]
        self.assertEqual(scores,sorted(scores))

    def test_more_room_or_separation_never_reduces_the_preference(self):
        scores=[fuzzy_score(candidate('left',g,.04))[0] for g in (.005,.02,.05,.08)]
        self.assertEqual(scores,sorted(scores))
        scores=[fuzzy_score(candidate('left',.04,r))[0] for r in (.005,.02,.05,.08)]
        self.assertEqual(scores,sorted(scores))

    def test_logged_front_right_points_admit_left_exit_in_a_controlled_free_map(self):
        import numpy as np
        from test_t5_frontiers import message
        from go1_navigation.egress_runtime import Raster,check_scene
        from go1_navigation.fuzzy_recovery import clearance_features
        scene={'pose':(2.,2.,0.),'half':(.385,.245),'map_from_odom':(0.,0.,0.),
            'grid':Raster(message(np.zeros((100,100),dtype=int),.05)),
            'points':np.array([[.283,-.242],[.309,-.236],[.317,-.245],[.323,-.240],[.342,-.243]])+2.}
        options=[]
        for name,delta in (('left',(0.,.1)),('right',(0.,-.1)),('backward',(-.1,0.))):
            if not check_scene(scene,scene['pose'],delta)[0]:continue
            gain,room=clearance_features(scene,scene['pose'],delta)
            options.append(candidate(name,gain,room))
        self.assertEqual(rank_fuzzy(options)[0]['direction'],'left')
        self.assertNotIn('right',[x['direction'] for x in options])
