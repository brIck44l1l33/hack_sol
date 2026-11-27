import math
import unittest
from types import SimpleNamespace as S
import numpy as np
import yaml
import pathlib
from go1_navigation.policy import required_cameras,camera_problems,swept_translation_clear,recovery_translations,CAMERAS
from go1_navigation.frontiers import FrontierMap
ROOT=pathlib.Path(__file__).resolve().parents[1]


def grid(array):
    return FrontierMap(S(info=S(resolution=.05,width=array.shape[1],height=array.shape[0],
         origin=S(position=S(x=0.,y=0.),orientation=S(x=0.,y=0.,z=0.,w=1.))),data=array.ravel().tolist()))


class PolicyTests(unittest.TestCase):
    def test_side_escape_can_rank_ahead_of_backing_away_from_goal(self):
        m=grid(np.zeros((80,80),dtype=int))
        items=recovery_translations(m,(2.,2.,0.),(3.,2.8),.15,{p:10. for p in CAMERAS},10.)
        self.assertEqual(items[0]['direction'],'left')
        self.assertEqual(items[0]['xy'],(2.,2.15))

    def test_recovery_side_sweep_rejects_an_obstacle_and_unknown_cells(self):
        for blocked in (100,-1):
            a=np.zeros((80,80),dtype=int);a[47,40]=blocked
            items=recovery_translations(grid(a),(2.,2.,0.),(3.,2.8),.15,{p:10. for p in CAMERAS},10.)
            directions={item['direction'] for item in items}
            self.assertNotIn('left',directions)
            self.assertIn('right',directions)

    def test_optional_depth_mode_missing_side_camera_excludes_that_direction(self):
        stamps={p:10. for p in CAMERAS};stamps['/camera_left']=8.
        items=recovery_translations(grid(np.zeros((80,80),dtype=int)),(2.,2.,0.),(3.,2.8),.15,stamps,10.,use_depth_obstacles=True)
        self.assertNotIn('left',{item['direction'] for item in items})

    def test_side_recovery_offset_is_in_body_frame_not_fixed_map_axes(self):
        items=recovery_translations(grid(np.zeros((80,80),dtype=int)),(2.,2.,math.pi/2),(1.,3.),.15,{p:10. for p in CAMERAS},10.)
        left=next(item for item in items if item['direction']=='left')
        np.testing.assert_allclose(left['xy'],(1.85,2.))

    def test_recovery_never_uses_out_of_map_space(self):
        items=recovery_translations(grid(np.zeros((80,80),dtype=int)),(.1,.1,0.),(3.,3.),.15,{p:10. for p in CAMERAS},10.)
        self.assertEqual(items,[])

    def test_forward_side_reverse_select_distinct_observation_sectors(self):
        self.assertEqual(required_cameras(.1,0.,0.),['/camera','/camera_chin'])
        self.assertEqual(required_cameras(0.,.1,0.),['/camera_left'])
        self.assertEqual(required_cameras(0.,-.1,0.),['/camera_right'])
        self.assertEqual(required_cameras(-.1,0.,0.),['/camera_rearDown'])
        self.assertEqual(set(required_cameras(0.,0.,.1)),set(CAMERAS))

    def test_camera_stamp_validation(self):
        self.assertEqual(camera_problems(10.,{'/camera':9.9},['/camera']),[])
        self.assertTrue(camera_problems(10.,{'/camera':9.},['/camera']))
        self.assertTrue(camera_problems(10.,{'/camera':10.2},['/camera']))
        self.assertTrue(camera_problems(10.,{'/camera':float('nan')},['/camera']))
        self.assertTrue(camera_problems(10.,{},['/camera']))

    def test_camera_age_boundaries_tolerate_float_roundoff(self):
        self.assertEqual(camera_problems(10.,{'/camera':10.05},['/camera']),[])
        self.assertEqual(camera_problems(10.,{'/camera':9.6},['/camera']),[])

    def test_reverse_sweep_rejects_obstacle_behind_robot(self):
        a=np.zeros((60,60),dtype=int)
        self.assertTrue(swept_translation_clear(grid(a),(1.5,1.5,0.),-.15,0.))
        a[30,18]=100
        self.assertFalse(swept_translation_clear(grid(a),(1.5,1.5,0.),-.15,0.))

    def test_reverse_sweep_rejects_unknown_and_outside_map(self):
        a=np.zeros((60,60),dtype=int);a[30,18]=-1
        self.assertFalse(swept_translation_clear(grid(a),(1.5,1.5,0.),-.15,0.))
        self.assertFalse(swept_translation_clear(grid(np.zeros((20,20),dtype=int)),(.2,.5,0.),-.15,0.))

    def test_reverse_sweep_uses_robot_yaw(self):
        a=np.zeros((60,60),dtype=int);a[18,30]=100
        self.assertFalse(swept_translation_clear(grid(a),(1.5,1.5,math.pi/2),-.15,0.))
        self.assertTrue(swept_translation_clear(grid(a),(1.5,1.5,0.),-.15,0.))

    def test_one_meter_corridor_preserves_body_with_halved_padding(self):
        nav=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']
        local=nav['local_costmap']['local_costmap']['ros__parameters']
        self.assertGreaterEqual(local['footprint_padding'],0.);self.assertLessEqual(local['footprint_padding'],.02)
        body=yaml.safe_load(local['footprint'])
        self.assertEqual(len(body),4);self.assertGreater(max(p[0] for p in body),0.);self.assertGreater(max(p[1] for p in body),0.)
        stop=nav['collision_monitor']['ros__parameters']['StopZone']['points']
        from go1_navigation.route_geometry import effective_body_size
        envelope=effective_body_size(nav,0.001,0.001)
        # Centred, perfectly flat geometry only. Not a proof of dynamic clearance.
        for angle in np.linspace(0.,math.pi,181):
            length=2*envelope[0];breadth=2*envelope[1]
            width=length*abs(math.sin(angle))+breadth*abs(math.cos(angle))
            self.assertLess(width,1.)

    def test_approach_follows_real_costmap_footprint(self):
        nav=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']
        cm=nav['collision_monitor']['ros__parameters']
        self.assertEqual(cm['SlowZone']['action_type'],'approach')
        self.assertEqual(cm['SlowZone']['time_before_collision'],2.)
        self.assertEqual(cm['SlowZone']['footprint_topic'],'/t5_nav/local_costmap/published_footprint')
        self.assertNotIn('slowdown_ratio',cm['SlowZone'])
        self.assertEqual(cm['cmd_vel_out_topic'],'/t5/cmd_checked')

    def test_recovery_checks_the_same_full_padded_footprint_as_navigation(self):
        nav=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']
        mission=yaml.safe_load((ROOT/'src/go1_navigation/config/mission.yaml').read_text())['go1_t5_mission']['ros__parameters']
        from go1_navigation.route_geometry import effective_body_size
        half=effective_body_size(nav,mission['recovery_half_length_m'],mission['recovery_half_width_m'])
        for name in ('local_costmap','global_costmap'):
            config=nav[name][name]['ros__parameters'];body=yaml.safe_load(config['footprint'])
            self.assertGreaterEqual(half[0]+1e-9,max(abs(p[0]) for p in body)+config['footprint_padding'])
            self.assertGreaterEqual(half[1]+1e-9,max(abs(p[1]) for p in body)+config['footprint_padding'])

    def test_recovery_controller_and_guard_agree_on_low_speed(self):
        nav=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']
        params=yaml.safe_load((ROOT/'src/go1_navigation/config/mission.yaml').read_text())
        mission=params['go1_t5_mission']['ros__parameters'];guard=params['go1_t5_command_guard']['ros__parameters']
        controller=nav['controller_server']['ros__parameters']['RecoveryFollowPath']
        self.assertEqual(controller['max_speed_xy'],mission['recovery_speed_mps'])
        self.assertEqual(controller['max_speed_xy'],guard['max_recovery_linear_mps'])
        self.assertEqual(controller['max_vel_theta'],guard['max_recovery_angular_radps'])

    def test_progress_cannot_be_satisfied_by_endless_rotation(self):
        from go1_navigation.progress import ProgressWatchdog
        w=ProgressWatchdog(0.);w.observe(0.,(0.,0.,0.))
        for i in range(1,20):self.assertTrue(w.observe(float(i),(0.,0.,i*.2)))
        self.assertFalse(w.observe(21.,(0.,0.,4.2)))
