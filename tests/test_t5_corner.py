import json
import math
import pathlib
import unittest
import numpy as np
import yaml
from test_t5_policy import grid
from go1_navigation.corner import rotation_clear, corner_plan, path_corner
from go1_navigation.policy import swept_translation_clear

ROOT=pathlib.Path(__file__).resolve().parents[1]


class CornerGeometryTests(unittest.TestCase):
    def test_turn_rejects_intermediate_collision_even_with_free_endpoints(self):
        a=np.zeros((100,100),dtype=int);a[52,59]=100
        g=grid(a);p=(2.5,2.5,0.)
        self.assertTrue(swept_translation_clear(g,p,0.,0.,.395,.265,margin=0.))
        self.assertTrue(swept_translation_clear(g,(2.5,2.5,math.pi/2),0.,0.,.395,.265,margin=0.))
        self.assertFalse(rotation_clear(g,p,math.pi/2))

    def test_one_metre_l_corner_needs_repositioning(self):
        a=np.full((80,100),100,dtype=int)
        a[:40,20:40]=0;a[20:40,20:95]=0
        g=grid(a);p=(1.5,1.3,math.pi/2)
        self.assertFalse(rotation_clear(g,p,0.))
        plan=corner_plan(g,p,{'heading':0.,'anchor':(1.7,1.5)})
        self.assertIsNotNone(plan);self.assertGreater(plan['shift_m'],.04)
        self.assertTrue(swept_translation_clear(g,p,plan['dx'],plan['dy'],.395,.265,margin=0.))
        self.assertTrue(rotation_clear(g,(*plan['xy'],p[2]),plan['heading']))

    def test_unknown_or_too_narrow_space_is_not_an_escape(self):
        for value in (-1,100):
            a=np.full((80,80),value,dtype=int);a[10:65,35:45]=0
            self.assertIsNone(corner_plan(grid(a),(2.,2.,math.pi/2),
                                         {'heading':0.,'anchor':(2.,2.)}))

    def test_map_origin_rotation_is_applied(self):
        g=grid(np.zeros((80,80),dtype=int));g.origin=(10.,-3.)
        g.c=0.;g.s=1.
        self.assertTrue(rotation_clear(g,(8.,-1.,math.pi/2),math.pi))
        self.assertFalse(rotation_clear(g,(20.,20.,0.),1.))

    def test_straight_reverse_path_does_not_force_a_half_turn(self):
        self.assertIsNone(path_corner([(2.,2.),(1.8,2.),(1.6,2.),(1.4,2.)],(2.,2.,0.)))

    def test_lattice_rotation_knots_trigger_without_xy_displacement(self):
        points=[(2.,2.),(2.1,2.),(2.1,2.),(2.1,2.),(2.1,2.3)]
        v=path_corner(points,(2.,2.,0.),headings=[0.,0.,.8,math.pi/2,math.pi/2])
        self.assertIsNotNone(v);self.assertAlmostEqual(v['heading'],math.pi/2)

    def test_short_or_invalid_paths_do_not_trigger(self):
        self.assertIsNone(path_corner([(0,0),(0,.01),(0,.02)],(0,0,0)))
        self.assertIsNone(path_corner([(0,0),(1,float('nan')),(1,1)],(0,0,0)))


class LatticeContractTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.lattice=json.loads((ROOT/'src/go1_navigation/config/go1_omni_lattice.json').read_text())

    def test_humble_metadata_and_contiguous_start_heading_groups(self):
        m=self.lattice['lattice_metadata'];prims=self.lattice['primitives']
        self.assertEqual(m['motion_model'],'omni');self.assertEqual(m['grid_resolution'],.05)
        self.assertEqual(m['num_of_headings'],16);self.assertGreater(m['turning_radius'],0)
        self.assertEqual(len(m['heading_angles']),16)
        self.assertEqual(m['number_of_trajectories'],len(prims))
        groups=[p['start_angle_index'] for p in prims]
        self.assertEqual(groups,sorted(groups));self.assertEqual(set(groups),set(range(16)))
        self.assertEqual([p['trajectory_id'] for p in prims],list(range(len(prims))))

    def test_every_heading_has_forward_both_strafes_and_both_turns(self):
        m=self.lattice['lattice_metadata']
        for index,heading in enumerate(m['heading_angles']):
            c,s=math.cos(heading),math.sin(heading);motions=[]
            for p in self.lattice['primitives']:
                if p['start_angle_index']!=index:continue
                x,y,theta=p['poses'][-1];motions.append((c*x+s*y,-s*x+c*y,math.atan2(math.sin(theta-heading),math.cos(theta-heading))))
            self.assertTrue(any(x>.05 and abs(y)<1e-4 and abs(a)<1e-4 for x,y,a in motions))
            for sign in (-1,1):
                self.assertTrue(any(abs(x)<1e-4 and sign*y>.05 and abs(a)<1e-4 for x,y,a in motions))
                self.assertTrue(any(abs(x)+abs(y)<1e-4 and sign*a>.1 for x,y,a in motions))

    def test_primitive_endpoints_match_grid_and_heading_indices(self):
        m=self.lattice['lattice_metadata']
        for p in self.lattice['primitives']:
            self.assertIs(type(p['left_turn']),bool)
            self.assertTrue(p['poses'])
            for values in p['poses']:self.assertTrue(all(math.isfinite(v) for v in values))
            x,y,a=p['poses'][-1]
            for v in (x,y):self.assertAlmostEqual(v/.05,round(v/.05),places=3)
            heading=m['heading_angles'][p['end_angle_index']]
            self.assertAlmostEqual(math.atan2(math.sin(a-heading),math.cos(a-heading)),0.,places=5)

    def test_straight_and_side_costs_use_actual_lengths_without_left_right_bias(self):
        for p in self.lattice['primitives']:
            if p['arc_length']==0 and p['start_angle_index']==p['end_angle_index']:
                x,y,_=p['poses'][-1]
                self.assertAlmostEqual(p['trajectory_length'],math.hypot(x,y),places=4)

    def test_default_global_planner_returns_to_2d_and_keeps_rectangle(self):
        nav=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']
        p=nav['planner_server']['ros__parameters']['GridBased']
        self.assertEqual(p['plugin'],'nav2_smac_planner/SmacPlanner2D')
        self.assertFalse(p['downsample_costmap'])
        self.assertFalse(p['allow_unknown'])
        cost=nav['global_costmap']['global_costmap']['ros__parameters']
        self.assertIn('footprint',cost)
        body=yaml.safe_load(cost['footprint']);padding=cost['footprint_padding']
        radius=max(math.hypot(abs(x)+padding,abs(y)+padding) for x,y in body)
        self.assertGreater(radius,0.)
        self.assertGreaterEqual(cost['inflation_layer']['inflation_radius'],0.)
