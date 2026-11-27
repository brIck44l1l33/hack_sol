"""Passage selection, centred body sweeps and ownership of normal submode."""
import math
import unittest
import asyncio
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch
import numpy as np
import yaml
from go1_navigation.frontiers import FrontierMap
from go1_navigation.footprint_collision import FootprintCollision
from go1_navigation.narrow_geometry import passage_plan,cross_section
from test_t5_frontiers import message

ROOT=Path(__file__).resolve().parents[1]


class NarrowGeometryTests(unittest.TestCase):
    def corridor(self,width=1.,angle=0.):
        a=np.zeros((120,160),dtype=int)
        middle=60;span=round(width/.025/2)
        a[:middle-span,:]=100;a[middle+span:,:]=100
        g=FrontierMap(message(a,.025,angle),.245)
        def pose(x,y=1.5,yaw=0.):
            return (x*math.cos(angle)-y*math.sin(angle),x*math.sin(angle)+y*math.cos(angle),yaw+angle)
        robot=pose(1.);route=[pose(x) for x in np.arange(1.,3.,.1)]
        return g,FootprintCollision(g,.385,.245),robot,route

    def test_one_metre_corridor_has_centred_proven_path(self):
        g,c,r,route=self.corridor();plan,why=passage_plan(g,c,r,route,(.385,.245))
        self.assertIsNotNone(plan,why);self.assertTrue(c.path_clear(plan['poses']))
        self.assertTrue(.9<plan['width_m']<1.01)
        self.assertTrue(all(abs(p[1]-1.5)<.03 for p in plan['poses']))

    def test_too_narrow_is_not_made_traversable(self):
        g,c,r,route=self.corridor(.48)
        plan,why=passage_plan(g,c,r,route,(.385,.245))
        self.assertIsNone(plan);self.assertEqual(why,'insufficient_width')

    def test_sub_metre_corridors_are_allowed_when_full_body_fits(self):
        for width in (.60,.70,.80,.90):
            with self.subTest(width=width):
                g,c,r,route=self.corridor(width)
                plan,why=passage_plan(g,c,r,route,(.385,.245))
                self.assertIsNotNone(plan,why);self.assertTrue(c.path_clear(plan['poses']))
                self.assertLess(plan['width_m'],1.)

    def test_larger_body_rejects_same_gap_instead_of_shrinking_geometry(self):
        g,c,r,route=self.corridor(.60)
        c=FootprintCollision(g,.395,.30)
        plan,why=passage_plan(g,c,r,route,(.395,.30))
        self.assertIsNone(plan);self.assertEqual(why,'insufficient_width')

    def test_room_and_single_wall_do_not_activate_passage_mode(self):
        g,c,r,route=self.corridor(2.)
        self.assertIsNone(passage_plan(g,c,r,route,(.385,.245),max_width=1.1)[0])
        g.grid[:,:]=0;g.grid[:40,:]=100
        self.assertIsNone(passage_plan(g,c,r,route,(.385,.245))[0])

    def test_unlimited_width_accepts_wide_observed_passage(self):
        # 2.4m observed width used to fail the old 0.85m side-ray limit.
        g,c,r,route=self.corridor(2.4)
        plan,why=passage_plan(g,c,r,route,(.385,.245))
        self.assertIsNotNone(plan,why);self.assertGreater(plan['width_m'],2.)
        self.assertTrue(c.path_clear(plan['poses']))

    def test_off_centre_start_moves_gradually_toward_centre(self):
        g,c,r,route=self.corridor(2.4);r=(r[0],1.,0.)
        route=[(p[0],1.,0.) for p in route]
        plan,why=passage_plan(g,c,r,route,(.385,.245))
        self.assertIsNotNone(plan,why);self.assertTrue(c.path_clear(plan['poses']))
        self.assertGreater(plan['exit'][1],r[1]+.3)
        self.assertLess(abs(plan['exit'][1]-1.5),abs(r[1]-1.5))

    def test_small_extra_margin_is_not_a_fixed_one_metre_minimum(self):
        g,c,r,route=self.corridor(.55)
        plan,why=passage_plan(g,c,r,route,(.385,.245))
        self.assertIsNotNone(plan,why);self.assertTrue(c.path_clear(plan['poses']))

    def test_unknown_space_is_not_a_confirmed_wall_or_free_passage(self):
        g,c,r,route=self.corridor();g.grid[70:,:]=-1
        self.assertIsNone(cross_section(g,(1.5,1.5),0.))
        self.assertIsNone(passage_plan(g,c,r,route,(.385,.245))[0])

    def test_rotated_map_and_body_produce_same_width(self):
        for angle in (.7,1.57,-1.):
            g,c,r,route=self.corridor(angle=angle)
            plan,why=passage_plan(g,c,r,route,(.385,.245))
            self.assertIsNotNone(plan,why);self.assertTrue(c.path_clear(plan['poses']))
            self.assertAlmostEqual(plan['heading'],angle,places=5)

    def test_reverse_route_and_ninety_degree_bend_stay_with_normal_navigation(self):
        g,c,r,route=self.corridor()
        self.assertIsNone(passage_plan(g,c,r,[(r[0]-i*.1,r[1],0.) for i in range(20)],(.385,.245))[0])
        bent=[r,(1.3,1.5,0.),(1.3,1.8,1.57),(1.3,2.2,1.57)]
        self.assertIsNone(passage_plan(g,c,r,bent,(.385,.245))[0])

    def test_gap_between_round_obstacles_is_approached_from_middle(self):
        a=np.zeros((160,200),dtype=int);res=.025
        yy,xx=np.indices(a.shape);x=(xx+.5)*res;y=(yy+.5)*res
        for cy in (1.1,2.3):a[(x-2.2)**2+(y-cy)**2<.22**2]=100
        g=FrontierMap(message(a,res),.245);c=FootprintCollision(g,.385,.245)
        r=(1.3,1.7,0.);route=[(float(x),1.7,0.) for x in np.arange(1.3,3.,.1)]
        plan,why=passage_plan(g,c,r,route,(.385,.245))
        self.assertIsNotNone(plan,why);self.assertTrue(c.path_clear(plan['poses']))
        self.assertGreater(plan['exit'][0],2.4)
        self.assertTrue(all(abs(p[1]-1.7)<.04 for p in plan['poses']))

    def test_whole_swept_body_not_only_centreline_is_checked(self):
        g,c,r,route=self.corridor();g.grid[64,75]=100
        plan,_=passage_plan(g,c,r,route,(.385,.245))
        if plan is not None:
            self.assertTrue(c.path_clear(plan['poses']))
            self.assertTrue(c.segment_clear(plan['poses'][-1],plan['stopping_pose']))
            self.assertLess(plan['stopping_pose'][0]+.385,75*g.res)

    def test_later_bend_does_not_forbid_proven_straight_prefix(self):
        g,c,r,route=self.corridor(.7)
        bent=[r,(1.5,1.5,0.),(2.,1.5,0.),(2.,2.4,1.57)]
        plan,why=passage_plan(g,c,r,bent,(.385,.245))
        self.assertIsNotNone(plan,why);self.assertTrue(plan['segment_shortened'])
        self.assertTrue(c.path_clear(plan['poses']))
        self.assertTrue(c.segment_clear(plan['poses'][-1],plan['stopping_pose']))
        self.assertLess(plan['exit'][0],2.1)

    def test_endpoint_is_backed_off_before_bend_with_full_stopping_room(self):
        a=np.full((160,160),100);a[46:74,:110]=0;a[46:140,82:110]=0
        g=FrontierMap(message(a,.025),.245);c=FootprintCollision(g,.385,.245)
        r=(1.,1.5,0.);route=[r,(1.5,1.5,0.),(2.,1.5,0.),(2.4,1.5,0.),(2.4,2.8,1.57)]
        plan,why=passage_plan(g,c,r,route,(.385,.245))
        self.assertIsNotNone(plan,why);self.assertTrue(plan['segment_shortened'])
        self.assertLess(plan['exit'][0],2.4)
        self.assertTrue(c.path_clear(plan['poses']));self.assertTrue(c.segment_clear(plan['poses'][-1],plan['stopping_pose']))


class NarrowConfigurationTests(unittest.TestCase):
    def test_narrow_monitor_keeps_stop_envelope_with_03s_prediction(self):
        nav=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']
        normal=nav['collision_monitor']['ros__parameters'];tight=nav['narrow_collision_monitor']['ros__parameters']
        self.assertEqual(normal['SlowZone']['time_before_collision'],2.)
        self.assertEqual(tight['SlowZone']['time_before_collision'],.3)
        for key in ('points','action_type','max_points','min_points'):
            self.assertEqual(tight['StopZone'][key],normal['StopZone'][key])
        self.assertEqual(tight['observation_sources'],['scan']);self.assertEqual(tight['scan'],normal['scan'])
        self.assertEqual(tight['cmd_vel_out_topic'],'/t5/cmd_narrow_checked')
        self.assertEqual(normal['cmd_vel_out_topic'],'/t5/cmd_checked')
        launch=(ROOT/'src/go1_navigation/launch/t5_navigation.launch.py').read_text()
        self.assertIn("'narrow_collision_monitor'",launch)
    def test_only_new_profile_is_slow_and_existing_collision_chain_stays(self):
        nav=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']
        c=nav['controller_server']['ros__parameters'];n=c['NarrowFollowPath']
        self.assertEqual(n['plugin'],'dwb_core::DWBLocalPlanner')
        self.assertEqual((n['max_vel_x'],n['max_vel_theta']),(.1,.15))
        self.assertEqual((n['min_vel_y'],n['max_vel_y']),(-.025,.025))
        self.assertIn('ObstacleFootprint',n['critics']);self.assertIn('NarrowFollowPath',c['controller_plugins'])
        self.assertIn('narrow_goal_checker',c['goal_checker_plugins'])
        self.assertEqual(c['FollowPath']['max_vel_x'],.6)


class NarrowOwnershipTests(unittest.IsolatedAsyncioTestCase):
    @classmethod
    def setUpClass(cls):
        from test_t5_mission import MissionTests
        MissionTests.setUpClass();cls.fixture_class=MissionTests

    def setUp(self):
        context=patch.dict(__import__('sys').modules,self.fixture_class.stub_modules)
        context.start();self.addCleanup(context.stop)
        self.fixture=self.fixture_class(methodName='runTest')
        self.m,self.goal=self.fixture.base();self.m.narrow_enabled=True;self.m.clearance_pub=S(publish=lambda _:None)

    async def test_passage_resumes_exact_same_goal_without_recovery(self):
        m,g=self.m,self.goal;calls=[];clock=[10.];m.now=lambda:clock[0]
        m.plan_narrow_passage=lambda *a,**k:{'exit':(2.,1.,0.)}
        async def normal(target,goal,start,duration,exploration):
            calls.append(('normal',target,duration,exploration))
            m.last_travel_reason='narrow_passage_requested' if len(calls)==1 else 'nav_succeeded'
            return m.last_travel_reason=='nav_succeeded'
        async def passage(plan,target,*args):
            calls.append(('passage',target));clock[0]+=5.;m.last_travel_reason='narrow_succeeded';return True
        m.travel_normal=normal;m.run_narrow_passage=passage
        recovery=m.recovery_count
        self.assertTrue(await m.travel(g.request.pose,g,10.,max_duration=20.,exploration=True))
        self.assertEqual([x[0] for x in calls],['normal','passage','normal'])
        self.assertTrue(all(x[1] is g.request.pose for x in calls))
        self.assertEqual(calls[-1][2],15.)
        self.assertEqual(m.recovery_count,recovery)

    async def test_failed_revalidation_returns_to_normal_without_follow_action(self):
        m,g=self.m,self.goal;calls=[]
        async def normal(*args):
            calls.append(1);m.last_travel_reason='narrow_passage_requested' if len(calls)==1 else 'nav_succeeded'
            return len(calls)>1
        m.travel_normal=normal;m.plan_narrow_passage=lambda *a,**k:None
        async def forbidden(*args):self.fail('No passage action without fresh proof')
        m.run_narrow_passage=forbidden
        self.assertTrue(await m.travel(g.request.pose,g,10.));self.assertEqual(len(calls),2)

    async def test_confirmed_stall_is_returned_to_existing_recovery_logic(self):
        m,g=self.m,self.goal;m.plan_narrow_passage=lambda *a,**k:{'exit':(2.,1.,0.)}
        async def normal(*args):m.last_travel_reason='narrow_passage_requested';return False
        async def passage(*args):m.last_travel_reason='confirmed_navigation_stall';m.confirmed_stall=True;return False
        m.travel_normal=normal;m.run_narrow_passage=passage
        self.assertFalse(await m.travel(g.request.pose,g,10.))
        self.assertTrue(m.confirmed_stall);self.assertEqual(m.last_travel_reason,'confirmed_navigation_stall')

    async def test_disabled_mode_calls_only_original_navigation(self):
        m,g=self.m,self.goal;m.narrow_enabled=False;calls=[]
        async def normal(*args):calls.append(args);return True
        m.travel_normal=normal
        self.assertTrue(await m.travel(g.request.pose,g,10.));self.assertEqual(len(calls),1)

    async def test_native_navigation_is_terminal_before_passage_is_rebuilt(self):
        m,g=self.m,self.goal;m.narrow_enabled=True
        result=asyncio.get_running_loop().create_future();events=[]
        def cancel():
            events.append('cancel');result.set_result(S(status=5))
        handle=S(accepted=True,get_result_async=lambda:result,cancel_goal_async=cancel)
        sent=asyncio.get_running_loop().create_future();sent.set_result(handle)
        m.nav=S(send_goal_async=lambda _:sent)
        m.plan_narrow_passage=lambda *a,**k:{'exit':(2.,1.,0.)}
        self.assertFalse(await m.travel_normal(g.request.pose,g,10.))
        self.assertEqual(m.last_travel_reason,'narrow_passage_requested')
        self.assertTrue(result.done());self.assertEqual(events,['cancel']);self.assertFalse(m.motion_allowed)

    async def test_new_obstacle_refuses_follow_path_before_acceptance(self):
        m,g=self.m,self.goal;m.detour_scene=lambda:(None,'sensor_stale')
        self.assertFalse(await m.run_narrow_passage({'poses':[]},g.request.pose,g,10.,30.))

    def runtime(self):
        from test_t5_checked_retreat import scene
        from go1_navigation.rrt_local import densify
        from go1_navigation import narrow_mission
        m=self.m;m.pose=lambda *args:(2.,2.,0.);m.narrow_status={}
        m.narrow_path_pub=S(publish=lambda _:None)
        plan={'poses':densify([(2.,2.,0.),(2.3,2.,0.)]),'stopping_pose':(2.38,2.,0.),
              'entry':(2.08,2.,0.),'exit':(2.3,2.,0.),'heading':0.,'width_m':.8}
        result=asyncio.get_running_loop().create_future();calls=[]
        def cancel():calls.append('cancel');result.set_result(S(status=5))
        handle=S(accepted=True,get_result_async=lambda:result,cancel_goal_async=cancel)
        sent=asyncio.get_running_loop().create_future();sent.set_result(handle)
        m.follow=S(send_goal_async=lambda request:(calls.append(request.controller_id) or sent))
        m.detour_scene=lambda:(scene(),'ready')
        m.observe_confirmed_stall=lambda *args:False
        fake_path=lambda:S(header=S(frame_id='',stamp=None),poses=[])
        return m,plan,result,calls,narrow_mission,fake_path,scene

    async def test_new_hit_after_acceptance_cancels_action_and_stops(self):
        m,plan,result,calls,module,fake_path,scene=self.runtime();reads=[0]
        def live():
            reads[0]+=1
            return scene([(2.15,2.)] if reads[0]>1 else []),'ready'
        m.detour_scene=live
        with patch.object(module,'Path',fake_path):
            self.assertFalse(await m.run_narrow_passage(plan,self.goal.request.pose,self.goal,10.,30.))
        self.assertEqual(calls,['NarrowFollowPath','cancel']);self.assertTrue(result.done())
        self.assertFalse(m.motion_allowed);self.assertEqual(m.last_travel_reason,'narrow_sweep_blocked')
        self.assertEqual(m.recovery_count,0)

    async def test_owned_passage_refreshes_proof_and_finishes_in_idle(self):
        import json
        m,plan,result,calls,module,fake_path,scene=self.runtime();proofs=[];modes=[];clock=[10.]
        m.clearance_pub=S(publish=lambda msg:proofs.append(json.loads(msg.data)))
        m.now=lambda:clock[0]
        original=m.set_motion
        def mode(enabled,value='idle'):modes.append((enabled,value));original(enabled,value)
        m.set_motion=mode
        async def step(*a):clock[0]+=.05;self.goal.is_cancel_requested=True;await asyncio.sleep(0)
        m.sleep=step
        with patch.object(module,'Path',fake_path):
            self.assertFalse(await m.run_narrow_passage(plan,self.goal.request.pose,self.goal,10.,30.))
        self.assertIn((True,'narrow_passage'),modes)
        self.assertTrue(any(x['clear'] and x['mode']=='narrow_passage' for x in proofs))
        self.assertFalse(proofs[-1]['clear']);self.assertEqual(m.motion_mode,'idle')

    async def test_cancel_during_acceptance_never_enables_passage_motion(self):
        m,plan,result,calls,module,fake_path,scene=self.runtime();modes=[]
        async def wait(future,*args):self.goal.is_cancel_requested=True;return future.result()
        m.wait=wait;m.set_motion=lambda enabled,mode='idle':modes.append(enabled)
        with patch.object(module,'Path',fake_path):
            self.assertFalse(await m.run_narrow_passage(plan,self.goal.request.pose,self.goal,10.,30.))
        self.assertNotIn(True,modes);self.assertTrue(result.done());self.assertEqual(calls[-1],'cancel')

    async def test_stale_scene_mid_passage_stops_without_bypassing_monitor(self):
        m,plan,result,calls,module,fake_path,scene=self.runtime();reads=[0]
        def live():
            reads[0]+=1
            return (scene(),'ready') if reads[0]==1 else (None,'scene_tf_pending')
        m.detour_scene=live
        with patch.object(module,'Path',fake_path):
            self.assertFalse(await m.run_narrow_passage(plan,self.goal.request.pose,self.goal,10.,30.))
        self.assertFalse(m.motion_allowed);self.assertTrue(result.done())
        self.assertEqual(m.last_travel_reason,'scene_tf_pending')


if __name__=='__main__':unittest.main()
