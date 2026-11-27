"""The combined default preserves baseline movement and removes planning deadlocks."""
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
import numpy as np
import yaml
from test_t5_frontiers import message
from go1_navigation.frontiers import FrontierMap
from go1_navigation.frontier_ranking import FrontierRanking
ROOT=Path(__file__).resolve().parents[1]

class BalancedPolicyTests(unittest.TestCase):
    def candidate(self):
        a=np.full((60,60),100,dtype=int);a[10:50,10:40]=0;a[10:50,40:]=-1
        grid=FrontierMap(message(a),.2)
        return grid,{'xy':(3.5,3.),'yaw':math.pi,'frontier':(3.95,3.),'distance':.5}
    def test_holonomic_body_yaw_does_not_remove_a_visible_frontier(self):
        g,item=self.candidate();ranking=FrontierRanking(strict=False)
        result=ranking.assess(g,item,(3.,3.),(6.,3.))
        self.assertIsNotNone(result);self.assertGreater(result['new_unknown_boundary_m'],0.)
    def test_history_is_a_penalty_not_a_permanent_veto(self):
        g,item=self.candidate();ranking=FrontierRanking(strict=False)
        first=ranking.assess(g,item,(3.,3.),(6.,3.));ranking.record(first)
        retry=ranking.assess(g,item,(3.,3.),(6.,3.))
        self.assertIsNotNone(retry);self.assertTrue(retry['low_information'])
        self.assertGreater(retry['score'],first['score']);self.assertGreaterEqual(retry['priority_tier'],3)
    def test_small_visible_boundary_does_not_leave_the_robot_without_any_goal(self):
        g,item=self.candidate();ranking=FrontierRanking(strict=False,min_new_boundary=.5)
        ranking.visible_unknown=lambda *a:{(30,40)}
        self.assertIsNotNone(ranking.assess(g,item,(3.,3.),(6.,3.)))
    def test_wall_occlusion_remains_a_real_rejection(self):
        g,item=self.candidate();g.grid[10:50,37]=100
        self.assertIsNone(FrontierRanking(strict=False).assess(g,item,(3.,3.),(6.,3.)))
    def test_reachability_is_cached_for_same_map_and_robot_cell(self):
        a=np.zeros((50,50),dtype=int);g=FrontierMap(message(a),.2)
        first=g.reachable_costs((2.,2.));second=g.reachable_costs((2.01,2.01))
        self.assertIs(first,second);self.assertIsNotNone(g.route_distance((2.,2.),(3.,2.)))
    def test_unknown_goal_and_wall_separated_goal_are_not_marked_reachable(self):
        a=np.zeros((50,50),dtype=int);a[:,25]=100;a[30:,30:]=-1;g=FrontierMap(message(a),.2)
        self.assertIsNone(g.route_distance((1.,2.),(4.,2.)))
        self.assertIsNone(g.route_distance((1.,2.),(4.,4.)))

class CombinedConfiguration(unittest.TestCase):
    def test_default_is_2d_and_dwb_with_original_horizon_and_speed_caps(self):
        nav=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']
        c=nav['controller_server']['ros__parameters']['FollowPath']
        self.assertEqual(c['plugin'],'nav2_rotation_shim_controller::RotationShimController');self.assertEqual(c['primary_controller'],'dwb_core::DWBLocalPlanner');self.assertEqual(c['sim_time'],1.5)
        self.assertEqual((c['max_vel_x'],c['min_vel_x'],c['max_vel_y'],c['max_vel_theta']),(.6,0.,.06,.5))
        self.assertIn('ObstacleFootprint',c['critics'])
        self.assertEqual(nav['planner_server']['ros__parameters']['GridBased']['plugin'],'nav2_smac_planner/SmacPlanner2D')
    def test_only_frontier_tree_relaxes_terminal_yaw(self):
        config=ROOT/'src/go1_navigation/config';nav=yaml.safe_load((config/'nav2.yaml').read_text())['t5_nav']
        ctrl=nav['controller_server']['ros__parameters']
        tree=ET.parse(config/'navigate_frontier.xml')
        self.assertEqual(tree.find('.//FollowPath').attrib['goal_checker_id'],'frontier_goal_checker')
        self.assertGreaterEqual(ctrl['frontier_goal_checker']['yaw_goal_tolerance'],math.pi)
        self.assertEqual(ET.parse(config/'navigate.xml').find('.//FollowPath').attrib['goal_checker_id'],'goal_checker')
        self.assertLess(ctrl['goal_checker']['yaw_goal_tolerance'],.2)
    def test_default_build_does_not_require_extra_mppi_apt_layer(self):
        text=(ROOT/'docker/Dockerfile').read_text();self.assertIn('ARG T5_CONTROLLER_PROFILE=dwb',text)
        self.assertIn('if [[ "$T5_CONTROLLER_PROFILE" == mppi ]]',text)
    def test_lidar_mask_is_used_by_all_navigation_scan_sources(self):
        text=(ROOT/'src/go1_navigation/config/nav2.yaml').read_text()
        self.assertNotIn('topic: /scan\n',text)
        self.assertIn('topic: /t5/scan_filtered',text)
        launch=(ROOT/'src/go1_navigation/launch/t5_navigation.launch.py').read_text()
        self.assertIn("'scan_self_filter'",launch)
