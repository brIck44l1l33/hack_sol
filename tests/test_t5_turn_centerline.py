"""Path-only corner correction, map rotation and actual BT wiring."""
import ast
import copy
import math
from pathlib import Path
from types import SimpleNamespace as S
import unittest
import xml.etree.ElementTree as ET
import numpy as np
from go1_navigation.frontiers import FrontierMap
from go1_navigation.footprint_collision import FootprintCollision
from go1_navigation.turn_centerline import center_turns,refine_path_message
from test_t5_frontiers import message

ROOT=Path(__file__).resolve().parents[1]


class TurnCenterline(unittest.TestCase):
    def scene(self,rotation=0.,mirror=False):
        a=np.full((180,180),100)
        a[40:80,20:120]=0;a[40:160,80:120]=0
        points=[(1.,1.5,0.),(2.1,1.5,0.),(2.5,1.9,math.pi/2),(2.5,3.,math.pi/2)]
        if mirror:
            a=a[::-1].copy();points=[(x,4.5-y,-yaw) for x,y,yaw in points]
        c,s=math.cos(rotation),math.sin(rotation)
        points=[(c*x-s*y,s*x+c*y,yaw+rotation) for x,y,yaw in points]
        msg=message(a,.025,rotation)
        grid=FrontierMap(msg,0.);collision=FootprintCollision(grid,.395,.265)
        return msg,grid,collision,points

    def test_inner_corner_cut_moves_towards_middle(self):
        _,g,c,p=self.scene()
        output,status=center_turns(p,g,c,budget=1.)
        self.assertEqual(status['state'],'centered')
        self.assertGreater(status['clearance_after_m'],status['clearance_before_m']+.015)
        self.assertTrue(c.path_clear(output))
        self.assertEqual(output[0],p[0]);self.assertEqual(output[-1],p[-1])
        self.assertLessEqual(status['max_shift_m'],.30+1e-8)

    def test_both_turn_directions_and_rotated_map(self):
        for mirror in (False,True):
            for angle in (0.,.7,-1.2):
                _,g,c,p=self.scene(angle,mirror)
                output,status=center_turns(p,g,c,budget=1.)
                self.assertEqual(status['state'],'centered',(mirror,angle,status))
                self.assertTrue(c.path_clear(output))
                self.assertEqual(output[0],p[0]);self.assertEqual(output[-1],p[-1])

    def test_straight_path_is_byte_equivalent_geometry(self):
        _,g,c,_=self.scene();p=[(x,1.5,0.) for x in (1.,1.25,1.5,1.75,2.)]
        result,status=center_turns(p,g,c)
        self.assertEqual(status['reason'],'no_bend');self.assertEqual(result,p)

    def test_deliberate_spin_and_goal_yaw_are_preserved(self):
        _,g,c,_=self.scene();p=[(2.5,1.5,0.),(2.5,1.5,1.),(2.5,2.,1.)]
        result,status=center_turns(p,g,c)
        self.assertEqual(status['reason'],'explicit_rotation');self.assertEqual(result,p)

    def test_obstacle_in_outer_turn_cannot_be_crossed(self):
        msg,g,c,p=self.scene();g.grid[58:62,99:103]=100
        # Recompute the distance field after changing observed occupancy.
        g=FrontierMap(message(g.grid,.025),0.);c=FootprintCollision(g,.395,.265)
        result,status=center_turns(p,g,c,budget=1.)
        if status['state']=='centered':self.assertTrue(c.path_clear(result))
        else:self.assertEqual(result,p)

    def test_unknown_outer_turn_cannot_be_crossed(self):
        msg,g,c,p=self.scene();a=g.grid.copy();a[54:65,97:108]=-1
        g=FrontierMap(message(a,.025),0.);c=FootprintCollision(g,.395,.265)
        result,status=center_turns(p,g,c,budget=1.)
        if status['state']=='centered':self.assertTrue(c.path_clear(result))
        else:self.assertEqual(result,p)

    def test_cancellation_stops_optimisation(self):
        _,g,c,p=self.scene();out,status=center_turns(p,g,c,cancel=lambda:True)
        self.assertIsNone(out);self.assertEqual(status['state'],'canceled')

    def test_invalid_coordinates_not_published(self):
        _,g,c,p=self.scene();p[1]=(float('nan'),1.,0.)
        out,status=center_turns(p,g,c)
        self.assertIsNone(out);self.assertEqual(status['state'],'rejected')

    def test_message_endpoint_headers_goal_orientation_and_input_unchanged(self):
        msg,g,c,p=self.scene()
        def stamped(row):
            x,y,angle=row
            return S(header=S(frame_id='map',stamp=S(sec=123,nanosec=0)),pose=S(position=S(x=x,y=y,z=0.),orientation=S(x=0.,y=0.,z=math.sin(angle/2),w=math.cos(angle/2))))
        path=S(header=S(frame_id='map',stamp=S(sec=123,nanosec=0)),poses=[stamped(v) for v in p])
        original=copy.deepcopy(path)
        result,status=refine_path_message(path,msg,(.395,.265),budget=1.)
        self.assertEqual(status['state'],'centered')
        self.assertEqual(path,original)
        self.assertEqual(result.header,path.header)
        self.assertEqual(result.poses[0],path.poses[0]);self.assertEqual(result.poses[-1],path.poses[-1])

    def test_missing_map_preserves_existing_path(self):
        path=S(header=S(frame_id='map'),poses=[None]*4)
        result,status=refine_path_message(path,None,(.395,.265))
        self.assertIs(result,path)

    def test_controller_gets_refined_path_in_all_normal_trees(self):
        for name in ('navigate.xml','navigate_frontier.xml','navigate_through.xml'):
            tree=ET.parse(ROOT/'src/go1_navigation/config'/name)
            smooth=tree.find('.//SmoothPath');follow=tree.find('.//FollowPath')
            self.assertIsNotNone(smooth)
            self.assertEqual(smooth.get('server_name'),'/t5_nav/center_turn_path')
            self.assertEqual(smooth.get('smoothed_path'),follow.get('path'))
            sequence=tree.find('.//RateController/Sequence')
            self.assertTrue(sequence[0].tag.startswith('ComputePath'))
            self.assertEqual(sequence[0].get('path'),smooth.get('unsmoothed_path'))
            self.assertEqual(sequence[1].tag,'SmoothPath')
        # Recovery behaviour is deliberately untouched.
        self.assertIsNone(ET.parse(ROOT/'src/go1_navigation/config/recover.xml').find('.//SmoothPath'))

    def test_path_server_has_no_velocity_or_control_clients(self):
        source=(ROOT/'src/go1_navigation/go1_navigation/turn_path_server.py').read_text()
        tree=ast.parse(source)
        methods={n.func.attr for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)}
        self.assertNotIn('send_goal_async',methods)
        self.assertNotIn('create_client',methods)
        self.assertNotIn('set_parameters',methods)
        for topic in ('/cmd_vel','/lowcmd','/t5/cmd_nav'):self.assertNotIn(topic,source)
        launch=(ROOT/'src/go1_navigation/launch/t5_navigation.launch.py').read_text()
        self.assertIn("remap=[('plan','raw_plan')]",launch)


if __name__=='__main__':unittest.main()
