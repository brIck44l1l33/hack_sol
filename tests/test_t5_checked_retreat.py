import math
from pathlib import Path
import unittest
import numpy as np
import yaml
from test_t5_frontiers import message
from go1_navigation.egress_runtime import Raster
from go1_navigation.checked_retreat import retreat_choices
from go1_navigation.rrt_local import SceneCollision
from go1_navigation.policy import swept_translation_clear


def scene(points=(),pose=(2.,2.,0.)):
    return {'grid':Raster(message(np.zeros((100,100),dtype=int),.05)),
        'points':np.asarray(points).reshape(-1,2),'pose':pose,
        'half':(.385,.245),'map_from_odom':(0.,0.,0.)}


class CheckedRetreatTests(unittest.TestCase):
    def test_free_space_produces_sides_back_and_diagonals_with_full_sweep(self):
        data=scene();choices,rejected=retreat_choices(data,(3.,2.))
        self.assertEqual({v['direction'] for v in choices},{'left','right','backward','back_left','back_right'})
        self.assertTrue(all(SceneCollision(data).path_clear(v['path']) for v in choices))
        self.assertTrue(all(v['path'][0][2]==v['path'][-1][2] for v in choices))

    def test_back_left_can_clear_corner_when_pure_back_and_side_cannot(self):
        data=scene([(2.37,2.30),(1.57,1.77),(2.,1.70)])
        choices,rejected=retreat_choices(data,(3.,2.))
        by_name={v['direction']:v for v in choices}
        self.assertIn('back_left',by_name)
        # Pure directions may offer shorter steps, but not the full escape.
        for name in ('left','backward','right'):
            self.assertTrue(name not in by_name or by_name[name]['distance_m']<.15)
        self.assertTrue(SceneCollision(data).path_clear(by_name['back_left']['path']))

    def test_real_known_clearance_is_not_rejected_by_old_extra_cell_disk(self):
        data=scene(pose=(2.,.26,0.));choices,_=retreat_choices(data,(3.,.26))
        self.assertTrue(any(v['direction']=='left' for v in choices))
        self.assertFalse(swept_translation_clear(data['grid'],data['pose'],0.,.15,.385,.245,margin=0.))

    def test_initial_real_overlap_is_reserved_for_receding_exit(self):
        choices,rejected=retreat_choices(scene([(2.2,2.)]),(3.,2.))
        self.assertEqual(choices,[]);self.assertEqual(rejected,[{'reason':'initial_body_not_clear'}])

    def test_new_obstacle_is_never_only_a_soft_penalty(self):
        data=scene([(2.,2.40)]);choices,rejected=retreat_choices(data,(3.,2.))
        self.assertTrue(any(v['direction']=='left' for v in rejected))
        self.assertTrue(all(SceneCollision(data).path_clear(v['path']) for v in choices))

    def test_short_move_has_controller_and_action_checker_same_tolerance(self):
        root=Path(__file__).resolve().parents[1]
        c=yaml.safe_load((root/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']['controller_server']['ros__parameters']
        self.assertIn('CheckedRetreatFollowPath',c['controller_plugins'])
        self.assertIn('checked_retreat_goal_checker',c['goal_checker_plugins'])
        self.assertEqual(c['CheckedRetreatFollowPath']['xy_goal_tolerance'],c['checked_retreat_goal_checker']['xy_goal_tolerance'])
        self.assertLess(c['checked_retreat_goal_checker']['xy_goal_tolerance'],.05/2)
        self.assertLess(c['CheckedRetreatFollowPath']['min_vel_x'],0.)
        self.assertGreater(c['CheckedRetreatFollowPath']['max_vel_y'],0.)
