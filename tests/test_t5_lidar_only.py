"""Default sensor routing and lidar blindness regressions."""
import math
import pathlib
import unittest
from types import SimpleNamespace as S
import yaml
from go1_navigation.lidar_health import scan_problem

ROOT=pathlib.Path(__file__).resolve().parents[1]

class LidarOnlyTests(unittest.TestCase):
    def scan(self,ranges):
        return S(angle_min=-math.pi,angle_increment=2*math.pi/720,
                 range_min=.1,range_max=10.,ranges=ranges)

    def test_blind_or_malformed_scan_is_not_free_space(self):
        for ranges in ([],[math.nan]*720,[-math.inf]*720,[0.]*720,[[1.]*720]):
            self.assertIsNotNone(scan_problem(self.scan(ranges)))
        scan=self.scan([1.]*720);scan.angle_increment=math.nan
        self.assertEqual(scan_problem(scan),'invalid_scan_geometry')

    def test_partial_circle_cannot_prove_rear_and_side_safety(self):
        scan=self.scan([1.]*720);scan.angle_increment=math.pi/720
        self.assertEqual(scan_problem(scan),'scan_not_full_circle')

    def test_valid_no_return_and_normal_returns_are_usable(self):
        for ranges in ([math.inf]*720,[1.]*720,[math.nan]*100+[1.]*620):
            self.assertIsNone(scan_problem(self.scan(ranges)))

    def test_default_launch_has_rgb_detector_and_no_depth_node(self):
        launch=(ROOT/'src/go1_navigation/launch/t5_navigation.launch.py').read_text()
        self.assertIn("node('go1_aruco','detector'",launch)
        self.assertNotIn("node('go1_navigation','perception'",launch)
        config=yaml.safe_load((ROOT/'src/go1_navigation/config/mission.yaml').read_text())
        for name in ('go1_t5_mission','go1_t5_command_guard'):
            self.assertFalse(config[name]['ros__parameters']['use_depth_obstacles'])
        guard=config['go1_t5_command_guard']['ros__parameters']
        self.assertFalse(guard['require_depth']);self.assertFalse(guard['require_camera_health'])
        nav=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']
        cm=nav['collision_monitor']['ros__parameters']
        self.assertEqual(cm['observation_sources'],['scan']);self.assertNotIn('depth',cm)

    def test_normal_mppi_cannot_request_reverse_forbidden_by_guard(self):
        config=yaml.safe_load((ROOT/'src/go1_navigation/config/controller_mppi.yaml').read_text())
        self.assertEqual(config['t5_nav']['controller_server']['ros__parameters']['FollowPath']['vx_min'],0.)
