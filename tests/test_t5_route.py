"""Full body sweeps, pose selection, passage ownership and controller contracts."""
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
import numpy as np
import yaml
from test_t5_policy import grid
from go1_navigation.footprint_collision import FootprintCollision
from go1_navigation.route_geometry import (pose_variants,preselection_clearance,
    may_handover,path_is_tight,corner_goal,coupled_corner_path,effective_body_size)
ROOT=Path(__file__).resolve().parents[1]

class FullSweepTests(unittest.TestCase):
    def test_rotation_endpoints_free_does_not_prove_sweep(self):
        a=np.zeros((100,100),dtype=int);a[53,58]=100
        c=FootprintCollision(grid(a),.395,.265);p=(2.5,2.5,0.)
        self.assertTrue(c.pose_clear(p));self.assertTrue(c.pose_clear((2.5,2.5,math.pi/2)))
        self.assertFalse(c.segment_clear(p,(2.5,2.5,math.pi/2)))

    def test_touching_cell_boundary_is_collision_on_either_side(self):
        for row,col in ((30,35),(30,44)):
            a=np.zeros((100,100),dtype=int);a[row,col]=100
            c=FootprintCollision(grid(a),.2,.1)
            self.assertFalse(c.pose_clear((2.,1.55,0.)))

    def test_rotated_map_origin_and_unknown_are_respected(self):
        g=grid(np.zeros((80,80),dtype=int));g.origin=(10.,-3.);g.c=0.;g.s=1.
        c=FootprintCollision(g,.395,.265)
        self.assertTrue(c.pose_clear((8.,-1.,math.pi/2)))
        g.grid[40,40]=-1
        self.assertFalse(c.pose_clear((8.,-1.,math.pi/2)))
        self.assertFalse(c.pose_clear((20.,20.,0.)))

    def test_coupled_sweep_succeeds_where_spinning_at_start_collides(self):
        a=np.full((80,100),100,dtype=int)
        a[:40,20:40]=0;a[20:40,20:95]=0
        c=FootprintCollision(grid(a),.395,.265)
        p=(1.42,1.3,math.pi/2);end=(2.,1.5,0.)
        self.assertFalse(c.segment_clear(p,(*p[:2],0.)))
        # Simultaneous yaw change and displacement through the bend.
        guide=[p,(1.55,1.5,math.pi/3),(1.8,1.5,.25),end]
        result=coupled_corner_path(c,p,end,guide,time_budget=2.)
        self.assertIsNotNone(result);self.assertTrue(c.path_clear(result))
        self.assertTrue(any(math.dist(a[:2],b[:2])>.01 and abs(a[2]-b[2])>.1 for a,b in zip(result,result[1:])))

    def test_search_avoids_obstacle_when_direct_connector_is_blocked(self):
        a=np.zeros((100,100),dtype=int);a[38:42,46:48]=100
        c=FootprintCollision(grid(a),.15,.1);start=(2.,2.,0.);end=(2.6,2.,0.)
        self.assertFalse(c.segment_clear(start,end))
        result=coupled_corner_path(c,start,end,time_budget=3.)
        self.assertIsNotNone(result);self.assertTrue(c.path_clear(result))
        self.assertGreater(max(abs(p[1]-2.) for p in result),.15)

    def test_search_cannot_turn_unknown_space_into_a_route(self):
        a=np.full((60,60),-1,dtype=int);a[15:45,15:45]=0
        c=FootprintCollision(grid(a),.395,.265)
        self.assertIsNone(coupled_corner_path(c,(1.5,1.5,0.),(2.4,1.5,0.),time_budget=.1))

    def test_bounded_search_can_construct_a_new_coupled_route(self):
        # Empty known room: no guide, nontrivial offset/yaw endpoint.
        c=FootprintCollision(grid(np.zeros((100,100),dtype=int)),.395,.265)
        result=coupled_corner_path(c,(2.,2.,0.),(2.2,2.2,math.pi/2),time_budget=3.)
        self.assertIsNotNone(result);self.assertTrue(c.path_clear(result))
        self.assertEqual(result[-1],(2.2,2.2,math.pi/2))

class PosePolicyTests(unittest.TestCase):
    def test_frontier_heading_is_first_choice_current_yaw_is_only_fallback(self):
        poses=pose_variants({'xy':(2.,1.),'yaw':math.pi/2},(1.,1.,-.4))
        self.assertAlmostEqual(poses[0][2],math.pi/2)
        self.assertTrue(any(abs(p[2]+.4)<1e-8 for p in poses))
    def test_adaptive_preselection_does_not_replace_body_check(self):
        self.assertEqual(preselection_clearance(.34,.385,.225),.225)
        self.assertEqual(preselection_clearance(.34,.385,.225,False),.34)
    def test_locked_passage_cannot_switch_goal_by_centre_distance(self):
        self.assertFalse(may_handover((1.,1.,0.),(1.01,1.,0.),True))
        self.assertFalse(may_handover((1.,1.,0.),(1.01,1.,1.),False))
        self.assertTrue(may_handover((1.,1.,0.),(1.01,1.,.1),False))
    def test_corner_goal_is_after_bend_with_final_heading(self):
        p=(2.,2.,0.);poses=[p,(2.2,2.,0.),(2.3,2.1,.8),(2.3,2.3,1.57),(2.3,2.6,1.57)]
        end,guide=corner_goal(poses,p,math.pi/2,.395)
        self.assertEqual(end[:2],(2.3,2.6));self.assertAlmostEqual(end[2],math.pi/2)
        self.assertEqual(guide[-1][:2],end[:2])
    def test_tight_corner_and_narrow_straight_lock_the_route(self):
        g=grid(np.zeros((100,100),dtype=int))
        self.assertTrue(path_is_tight([(2.,2.,0.),(2.2,2.2,1.)],g,.395,.265))
        self.assertFalse(path_is_tight([(2.,2.,0.),(2.2,2.,0.)],g,.395,.265))

class ProfileContracts(unittest.TestCase):
    def test_geometry_cannot_be_smaller_than_actual_nav2_or_stop_envelope(self):
        nav=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']
        for name in ('local_costmap','global_costmap'):
            values=nav[name][name]['ros__parameters'];values['footprint']=[[.38,.25],[.38,-.25],[-.38,-.25],[-.38,.25]];values['footprint_padding']=.015
        nav['collision_monitor']['ros__parameters']['StopZone']['points']=[.395,.265,.395,-.265,-.395,-.265,-.395,.265]
        self.assertEqual(effective_body_size(nav,.3,.1),(.395,.265))
        self.assertEqual(effective_body_size(nav,.45,.3),(.45,.3))

    def test_mppi_is_humble_omni_and_tracks_path_yaw(self):
        config=ROOT/'src/go1_navigation/config'
        base=yaml.safe_load((config/'nav2.yaml').read_text())['t5_nav']['controller_server']['ros__parameters']
        overlay=yaml.safe_load((config/'controller_mppi.yaml').read_text())['t5_nav']['controller_server']['ros__parameters']
        self.assertIn('CornerFollowPath',base['controller_plugins'])
        for name,dt in (('FollowPath',2.8),('CornerFollowPath',4.)):
            p=overlay[name];self.assertEqual(p['motion_model'],'Omni')
            self.assertAlmostEqual(p['model_dt']*p['time_steps'],dt)
            self.assertTrue(p['PathAlignCritic']['use_path_orientations'])
            self.assertFalse(p['PathAngleCritic']['forward_preference'])
            self.assertNotIn('mode',p['PathAngleCritic'])
            self.assertTrue(p['CostCritic']['consider_footprint'])
        self.assertEqual((overlay['FollowPath']['vx_max'],overlay['FollowPath']['vx_min']),(.6,0.))
        self.assertEqual(base['CornerFollowPath']['max_vel_theta'],overlay['CornerFollowPath']['wz_max'])
    def test_regular_bt_replans_periodically_with_controller_active(self):
        tree=ET.parse(ROOT/'src/go1_navigation/config/navigate.xml')
        self.assertEqual(tree.find('.//RateController').attrib['hz'],'1.0')
        self.assertIsNotNone(tree.find('.//RateController//ComputePathToPose'))
        self.assertIsNotNone(tree.find('.//FollowPath'))
        self.assertIsNone(tree.find('.//IsPathValid'))
    def test_mppi_installed_and_diagnostics_not_in_runtime_image(self):
        s=(ROOT/'docker/Dockerfile').read_text()
        self.assertIn('ros-${ROS_DISTRO}-nav2-mppi-controller',s)
        self.assertIn('ARG T5_CONTROLLER_PROFILE=dwb',s)
        self.assertNotIn('COPY --chown=ros diagnostics',s)
