import math
from pathlib import Path
import unittest
from types import SimpleNamespace as S
import yaml
from go1_navigation.front_heading import approach_yaw,observation_options

ROOT=Path(__file__).resolve().parents[1]


class FrontHeadingTests(unittest.TestCase):
    def test_observation_heading_uses_approach_after_corner_not_chord_to_goal(self):
        angle=approach_yaw([(0.,0.),(2.,0.),(2.,.2)],0.)
        self.assertAlmostEqual(angle,math.pi/2.)
        self.assertNotAlmostEqual(angle,math.atan2(.2,2.))

    def test_short_straight_path_behind_robot_prefers_facing_its_approach(self):
        self.assertAlmostEqual(abs(approach_yaw([(2.,0.),(1.8,0.)],0.)),math.pi)

    def test_duplicate_path_points_do_not_invent_a_heading(self):
        self.assertEqual(approach_yaw([(1.,1.),(1.,1.)],.7),.7)
        self.assertEqual(approach_yaw([],1.2),1.2)

    def test_invalid_path_does_not_replace_valid_body_yaw(self):
        self.assertEqual(approach_yaw([(1.,1.),(float('nan'),2.)],.4),.4)

    def test_grid_staircase_is_smoothed_without_cutting_a_right_angle(self):
        route=[(0.,0.),(.05,.05),(.05,.1),(.1,.15),(.1,.2),(.15,.25)]
        angle=approach_yaw(route,0.)
        self.assertGreater(angle,.9);self.assertLess(angle,1.3)

    def test_current_yaw_remains_a_fallback_when_preferred_pose_does_not_fit(self):
        grid=S(route_to=lambda *a:[(1.,1.),(2.,1.),(2.,2.)])
        options,heading=observation_options(grid,{'xy':(2.,2.),'yaw':0.},(1.,1.,0.))
        self.assertAlmostEqual(heading,math.pi/2)
        self.assertEqual(options[0],(2.,2.,math.pi/2))
        self.assertIn((2.,2.,0.),options)

    def test_unknown_or_unreachable_guidance_keeps_existing_yaw_options(self):
        grid=S(route_to=lambda *a:[])
        options,heading=observation_options(grid,{'xy':(2.,2.),'yaw':1.},(1.,1.,.3))
        self.assertEqual(heading,.3);self.assertEqual(options[0],(2.,2.,.3))

    def test_native_shim_wraps_dwb_only_on_normal_path_and_overlay_keeps_it(self):
        config=ROOT/'src/go1_navigation/config'
        n=yaml.safe_load((config/'nav2.yaml').read_text())['t5_nav']['controller_server']['ros__parameters']
        f=n['FollowPath'];overlay=yaml.safe_load((config/'controller_dwb.yaml').read_text())['t5_nav']['controller_server']['ros__parameters']['FollowPath']
        self.assertEqual(f['plugin'],'nav2_rotation_shim_controller::RotationShimController')
        self.assertEqual(f['primary_controller'],'dwb_core::DWBLocalPlanner')
        self.assertEqual(overlay['plugin'],f['plugin']);self.assertEqual(overlay['primary_controller'],f['primary_controller'])
        for name in ('RecoveryFollowPath','CornerFollowPath'):
            self.assertEqual(n[name]['plugin'],'dwb_core::DWBLocalPlanner')
            self.assertNotIn('PreferForward',n[name]['critics'])

    def test_rotation_limits_match_guard_and_keep_frontier_yaw_relaxed(self):
        config=ROOT/'src/go1_navigation/config'
        n=yaml.safe_load((config/'nav2.yaml').read_text())['t5_nav']['controller_server']['ros__parameters']
        g=yaml.safe_load((config/'mission.yaml').read_text())['go1_t5_command_guard']['ros__parameters']
        f=n['FollowPath']
        self.assertLessEqual(f['rotate_to_heading_angular_vel'],g['max_angular_radps'])
        self.assertLessEqual(f['max_angular_accel'],g['max_accel_yaw_radps2'])
        self.assertEqual(f['simulate_ahead_time'],2.)
        self.assertEqual(f['angular_dist_threshold'],f['angular_disengage_threshold'])
        self.assertFalse(f['rotate_to_goal_heading']);self.assertFalse(f['closed_loop'])
        self.assertEqual(n['frontier_goal_checker']['yaw_goal_tolerance'],math.pi)
        self.assertEqual(n['goal_checker']['yaw_goal_tolerance'],.08)

    def test_normal_motion_is_forward_and_keeps_lateral_and_turn_options(self):
        f=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']['controller_server']['ros__parameters']['FollowPath']
        self.assertIn('PreferForward',f['critics']);self.assertIn('ObstacleFootprint',f['critics'])
        self.assertEqual(f['PreferForward.theta_scale'],0.)
        self.assertEqual(f['min_vel_x'],0.);self.assertLess(f['min_vel_y'],0.)
        self.assertGreater(f['max_vel_y'],0.)
