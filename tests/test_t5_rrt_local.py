import math
import unittest
import numpy as np
from types import SimpleNamespace as S
from test_t5_frontiers import message
from go1_navigation.egress_runtime import Raster
from go1_navigation.rrt_local import SceneCollision,rrt_connect,route_window,facing_edge,densify
from go1_navigation.corner import path_corner
from go1_navigation.retreat_memory import RetreatMemory


def scene(grid=None,points=(),half=(.09,.06)):
    if grid is None:grid=np.zeros((120,120),dtype=int)
    return {'grid':Raster(message(grid,.025)),'points':np.asarray(points).reshape(-1,2),
            'map_from_odom':(0.,0.,0.),'half':half}


class LocalRRTTests(unittest.TestCase):
    def test_clear_forward_path_has_checked_dense_segments(self):
        collision=SceneCollision(scene());a=(1.,1.,0.);b=(1.6,1.,0.)
        path,stats=rrt_connect(collision,a,b)
        self.assertEqual(stats['source'],'direct');self.assertEqual(path[0],a)
        self.assertAlmostEqual(path[-1][0],b[0]);self.assertTrue(collision.path_clear(path))
        self.assertLessEqual(max(math.dist(p[:2],q[:2]) for p,q in zip(path,path[1:])),.041)

    def test_rrt_finds_actual_forward_detour_around_depth_hit(self):
        collision=SceneCollision(scene(points=[(1.35,1.)]))
        a=(1.,1.,0.);b=(1.7,1.,0.)
        self.assertFalse(collision.segment_clear(a,b))
        path,stats=rrt_connect(collision,a,b,time_budget=.8,seed=4,gentle=False)
        self.assertIsNotNone(path,stats);self.assertEqual(stats['source'],'rrt_connect')
        self.assertTrue(collision.path_clear(path))
        self.assertTrue(all(facing_edge(p,q) for p,q in zip(path,path[1:])))
        self.assertTrue(any(abs(p[1]-1.)>.08 for p in path))

    def test_small_bend_is_preferred_to_random_path_when_it_fits(self):
        collision=SceneCollision(scene(points=[(1.35,1.)]))
        path,stats=rrt_connect(collision,(1.,1.,0.),(1.7,1.,0.),time_budget=.8)
        self.assertIsNotNone(path,stats);self.assertEqual(stats['source'],'gentle_bend')
        self.assertTrue(collision.path_clear(path))
        self.assertLessEqual(max(abs(p[1]-1.) for p in path),.101)

    def test_unknown_wall_is_not_free_and_no_path_is_only_unknown(self):
        grid=np.zeros((120,120),dtype=int);grid[:,52:56]=-1
        collision=SceneCollision(scene(grid));a=(1.,1.,0.);b=(1.7,1.,0.)
        path,stats=rrt_connect(collision,a,b,time_budget=.05,seed=1)
        self.assertIsNone(path);self.assertNotIn('unreachable',stats['status'])

    def test_goal_beyond_local_radius_does_not_trigger_global_sampling(self):
        path,stats=rrt_connect(SceneCollision(scene()),(1.,1.,0.),(2.2,1.,0.))
        self.assertIsNone(path);self.assertEqual(stats['iterations'],0)

    def test_cancellation_does_not_return_an_executable_path(self):
        path,stats=rrt_connect(SceneCollision(scene()),(1.,1.,0.),(1.5,1.,0.),cancel=lambda:True)
        self.assertIsNone(path);self.assertEqual(stats['status'],'canceled_or_budget')

    def test_footprint_corner_and_sweep_not_just_centre_are_checked(self):
        collision=SceneCollision(scene(points=[(1.06,1.05)]))
        self.assertFalse(collision.pose_clear((1.,1.,0.)))
        path,stats=rrt_connect(collision,(1.,1.,0.),(1.5,1.,0.))
        self.assertIsNone(path);self.assertEqual(stats['status'],'endpoint_not_clear')

    def test_scene_uses_map_odom_transform_for_actual_points(self):
        data=scene(points=[(1.,1.)]);data['map_from_odom']=(1.,1.,math.pi/2)
        collision=SceneCollision(data)
        self.assertFalse(collision.pose_clear((0.,2.,0.)))
        self.assertTrue(collision.pose_clear((1.,1.,0.)))

    def test_turn_has_forward_heading_not_nearest_reverse_heading(self):
        points=[(0.,0.),(0.,-.2),(0.,-.4),(0.,-.6)]
        request=path_corner(points,(0.,0.,math.pi/2),prefer_forward=True)
        self.assertAlmostEqual(request['heading'],-math.pi/2)
        self.assertAlmostEqual(abs(request['angle']),math.pi)

    def test_route_window_tracks_outgoing_tangent_after_corner(self):
        poses=[(1.,1.,0.),(1.2,1.,0.),(1.2,1.2,0.),(1.2,1.5,0.)]
        target,guide=route_window(poses,(1.,1.,0.))
        self.assertAlmostEqual(target[0],1.2);self.assertAlmostEqual(target[1],1.45)
        self.assertAlmostEqual(target[2],math.pi/2)

    def test_real_sized_body_turns_in_one_metre_corridor_with_full_sweep(self):
        grid=np.full((200,200),100,dtype=int)
        grid[20:100,40:80]=0;grid[60:100,40:150]=0
        collision=SceneCollision(scene(grid,half=(.395,.265)))
        start=(1.5,1.3,math.pi/2)
        poses=[start,(1.5,1.6,0.),(1.5,2.,0.),(1.9,2.,0.),(2.2,2.,0.)]
        end,guide=route_window(poses,start)
        self.assertGreater(end[0],1.7);self.assertAlmostEqual(end[1],2.)
        path,stats=rrt_connect(collision,start,end,guide,time_budget=.8,seed=3)
        self.assertIsNotNone(path,stats);self.assertTrue(collision.path_clear(path))
        self.assertTrue(all(facing_edge(a,b) for a,b in zip(path,path[1:])))

    def test_insufficient_corridor_width_does_not_get_softened(self):
        grid=np.full((120,120),100,dtype=int);grid[:,40:58]=0
        collision=SceneCollision(scene(grid,half=(.395,.265)))
        path,stats=rrt_connect(collision,(1.225,1.,math.pi/2),(1.225,1.6,math.pi/2))
        self.assertIsNone(path);self.assertEqual(stats['status'],'endpoint_not_clear')

    def test_route_window_refuses_old_route_far_from_robot(self):
        self.assertIsNone(route_window([(0.,0.,0.),(.5,0.,0.)],(1.,1.,0.)))

    def test_reverse_edge_is_not_a_normal_detour_but_rotation_is_allowed(self):
        self.assertFalse(facing_edge((1.,1.,0.),(.9,1.,0.)))
        self.assertTrue(facing_edge((1.,1.,0.),(1.,1.,math.pi)))

    def test_new_point_invalidates_previously_checked_path(self):
        first=SceneCollision(scene());a=(1.,1.,0.);b=(1.6,1.,0.)
        path,_=rrt_connect(first,a,b)
        self.assertFalse(SceneCollision(scene(points=[(1.3,1.)])).path_clear(path))

    def test_no_shortcut_can_cut_a_corner_through_an_obstacle(self):
        collision=SceneCollision(scene(points=[(1.35,1.)]))
        guide=[(1.,1.,0.),(1.15,1.2,.5),(1.5,1.2,-.5),(1.7,1.,0.)]
        path,_=rrt_connect(collision,(1.,1.,0.),(1.7,1.,0.),guide,time_budget=.8,seed=4)
        self.assertIsNotNone(path);self.assertTrue(collision.path_clear(path))


class RetreatMemoryTests(unittest.TestCase):
    def test_failed_nearby_retreat_gets_lower_priority_without_ban(self):
        m=RetreatMemory();m.record('left',(1.,1.,0.),(1.,1.,0.),10.,False)
        self.assertGreater(m.penalty('left',(1.,1.,0.),11.),m.penalty('right',(1.,1.,0.),11.))
        self.assertLessEqual(m.penalty('left',(1.,1.,0.),11.),1.)

    def test_history_is_local_expires_and_never_crosses_clock_reset(self):
        m=RetreatMemory();m.record('left',(1.,1.,0.),(1.,1.,0.),10.,False)
        for p,now in [((2.,1.,0.),11.),((1.,1.,0.),71.),((1.,1.,0.),1.)]:
            self.assertEqual(m.penalty('left',p,now),0.)

    def test_progress_reset_clears_bounded_history(self):
        m=RetreatMemory()
        for i in range(50):m.record('left',(1.,1.,0.),(1.,1.,0.),float(i),False)
        self.assertEqual(len(m.records),32);m.clear();self.assertFalse(m.records)
