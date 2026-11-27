"""Exercise actual mission cancellation/finalization using async Action doubles."""
import asyncio
import json
import importlib
import math
import sys
import threading
import types
import unittest
from types import SimpleNamespace as S
from unittest.mock import patch
import numpy as np


class Pose:
    def __init__(self):
        self.header=S(frame_id='map',stamp=None)
        self.pose=S(position=S(x=0.,y=0.,z=0.),orientation=S(x=0.,y=0.,z=0.,w=1.))


class Action:
    class Goal:
        def __init__(self):self.target=S(x=0.,y=0.,z=0.)
    class Result:pass
    class Feedback:pass


class MissionTests(unittest.IsolatedAsyncioTestCase):
    @classmethod
    def setUpClass(cls):
        names=['rclpy','rclpy.node','rclpy.action','rclpy.callback_groups','rclpy.executors','rclpy.duration',
               'rclpy.time','rclpy.task','rclpy.clock','action_msgs','action_msgs.msg','geometry_msgs',
               'geometry_msgs.msg','nav_msgs','nav_msgs.msg','nav2_msgs','nav2_msgs.action','std_msgs','std_msgs.msg','tf2_ros']
        mods={n:types.ModuleType(n) for n in names};mods['rclpy'].ok=lambda:True
        mods['rclpy.node'].Node=object
        for k in ('ActionServer','ActionClient','GoalResponse','CancelResponse'):setattr(mods['rclpy.action'],k,object)
        mods['rclpy.callback_groups'].ReentrantCallbackGroup=object
        mods['rclpy.executors'].MultiThreadedExecutor=object
        mods['rclpy.executors'].ExternalShutdownException=type('ExternalShutdownException',(Exception,),{})
        mods['rclpy.duration'].Duration=lambda **_:S(to_msg=lambda:None)
        mods['rclpy.time'].Time=type('Time',(),{'from_msg':staticmethod(lambda stamp:S(stamp=stamp))});mods['rclpy.task'].Future=asyncio.Future
        mods['rclpy.clock'].Clock=object;mods['rclpy.clock'].ClockType=object
        mods['action_msgs.msg'].GoalStatus=S(STATUS_SUCCEEDED=4)
        mods['geometry_msgs.msg'].PoseStamped=Pose;mods['geometry_msgs.msg'].PoseWithCovarianceStamped=object
        mods['nav_msgs.msg'].OccupancyGrid=object;mods['nav_msgs.msg'].Path=object
        for k in ('NavigateToPose','ComputePathToPose','BackUp','Spin','DriveOnHeading','FollowPath'):setattr(mods['nav2_msgs.action'],k,Action)
        for k in ('String','Bool'):setattr(mods['std_msgs.msg'],k,lambda **kw:S(**kw))
        for k in ('Buffer','TransformListener','TransformException'):setattr(mods['tf2_ros'],k,Exception)
        cls.stub_modules=mods
        with patch.dict(sys.modules,mods):cls.module=importlib.import_module('go1_navigation.mission')
        cls.module.rclpy=mods['rclpy']

    def setUp(self):
        context=patch.dict(sys.modules,self.stub_modules);context.start();self.addCleanup(context.stop)

    def base(self):
        m=self.module.Mission.__new__(self.module.Mission)
        m.get_clock=lambda:S(now=lambda:S(to_msg=lambda:None,nanoseconds=10_000_000_000))
        m.now=lambda:10.;m.pose=lambda *args:(1.,1.,0.);m.lock=threading.Lock();m.busy=True
        m.context=S(ok=lambda:True);m.active=S(publish=lambda _:None);m.report=lambda *a,**k:None
        m.motion_allowed=False
        m.map_generation=0;m.status_state={};m.nav_pending_result=None
        m.carried_nav=None;m.retiring_nav=[];m.late_request_pending=False;m.motion_mode='idle';m.camera_stamps={}
        m.mode_pub=S(publish=lambda _:None)
        m.handover_distance=.35;m.handover_progress=.12
        m.recovery_limit=2;m.recovery_distance=.15;m.recovery_speed=.1
        m.recovery_total_limit=8;m.recovery_count=0;m.recovery_consecutive=0;m.recovery_tried=set()
        m.recovery_half_length=.395;m.recovery_half_width=.265;m.frontier_retry_s=15.;m.no_frontier_limit=20
        m.recovery_tree='/installed/go1_navigation/config/recover.xml'
        m.last_travel_reason='not_started';m.last_travel_elapsed=0.
        m.forward_enabled=False;m.forward_action_started=False;m.recovery_episode_attempts=0;m.normal_progress_anchor=(1.,1.,0.);m.final_navigation_failures=0
        m.balanced=False;m.carried_tree=None;m.frontier_tree='/installed/go1_navigation/config/navigate_frontier.xml'
        m.pose_validation=False;m.coupled_corner_enabled=False;m.controller_profile='dwb';m.passage_locked=False;m.final_goal_value=None
        m.corner_enabled=False;m.pending_corner=None;m.corner_path=None;m.corner_path_stamp=-1.;m.nav_failures=[] 
        async def sleep(*args):
            m.map_generation+=1
            await asyncio.sleep(0)
        m.sleep=sleep
        m.get_logger=lambda:S(error=lambda _:None,info=lambda _:None)
        m.budget=120.;m.distance_budget=12.;m.timeout=900.;m.leg_timeout=100.
        m.progress_timeout=10.;m.progress_distance=.04;m.progress_angle=.15;m.frontier_arrival=.15
        m.finish_xy=.2;m.finish_yaw=.2;m.clearance=.34;m.map_stamp=10.
        # Ownership tests isolate the separately tested live arrival sampler.
        async def confirmed(*args):
            m.final_completion={'arrival_confirmed':True};return True
        m.confirm_final_arrival=confirmed
        m.nav=S(server_is_ready=lambda:True);m.planner=S(server_is_ready=lambda:True)
        pose=Pose();pose.pose.position.x=pose.pose.position.y=1.
        self.states=[]
        goal=S(is_cancel_requested=False,is_active=True,request=S(pose=pose),
               succeed=lambda:self.states.append('succeeded'),canceled=lambda:self.states.append('canceled'),
               abort=lambda:self.states.append('aborted'),publish_feedback=lambda _:None)
        return m,goal

    async def test_cancel_before_readiness_finishes_action(self):
        m,g=self.base();m.pose=lambda *args:None;m.map=None;g.is_cancel_requested=True
        await m.execute(g)
        self.assertEqual(self.states,['canceled']);self.assertFalse(m.busy)

    async def test_final_success_requires_pose_and_yaw(self):
        m,g=self.base();a=np.full((40,40),100);a[2:-2,2:-2]=0
        m.map=S(header=S(frame_id='map'),info=S(resolution=.1,width=40,height=40,
                  origin=S(position=S(x=0.,y=0.),orientation=S(x=0.,y=0.,z=0.,w=1.))),data=a.ravel().tolist())
        async def reachable(*_):return True
        async def travel(*_,**kw):return True
        m.reachable_goal=reachable;m.travel=travel
        await m.execute(g)
        self.assertEqual(self.states,['succeeded']);self.assertFalse(m.busy)

    async def test_nav2_success_with_wrong_yaw_does_not_succeed_public_action(self):
        m,g=self.base();a=np.full((40,40),100);a[2:-2,2:-2]=0
        m.map=S(info=S(resolution=.1,width=40,height=40,origin=S(position=S(x=0.,y=0.),orientation=S(x=0.,y=0.,z=0.,w=1.))),data=a.ravel().tolist())
        m.pose=lambda *args:(1.,1.,1.)
        async def yes(*_,**kw):return True
        m.reachable_goal=yes;m.travel=yes
        await m.execute(g)
        self.assertEqual(self.states,['aborted']);self.assertFalse(m.busy)

    async def test_cancel_during_travel_cancels_internal_nav2(self):
        m,g=self.base();g.is_cancel_requested=True
        result=asyncio.get_running_loop().create_future();calls=[]
        def cancel():
            calls.append('cancel');result.set_result(S(status=5))
            ack=asyncio.get_running_loop().create_future();ack.set_result(None);return ack
        handle=S(accepted=True,get_result_async=lambda:result,cancel_goal_async=cancel)
        sent=asyncio.get_running_loop().create_future();sent.set_result(handle)
        m.nav=S(send_goal_async=lambda _:sent)
        self.assertFalse(await m.travel(g.request.pose,g,10.))
        self.assertEqual(calls,['cancel'])

    def attach_nav(self,m,status=5):
        loop=asyncio.get_running_loop();result=loop.create_future();calls=[]
        def cancel():
            calls.append('cancel')
            if not result.done():result.set_result(S(status=status))
            ack=loop.create_future();ack.set_result(None);return ack
        handle=S(accepted=True,get_result_async=lambda:result,cancel_goal_async=cancel)
        sent=loop.create_future();sent.set_result(handle)
        m.nav=S(send_goal_async=lambda _:sent)
        return result,calls

    async def test_stationary_leg_cancels_and_returns_before_leg_timeout(self):
        m,g=self.base();result,calls=self.attach_nav(m)
        clock=[10.];m.now=lambda:clock[0]
        async def sleep(*args):clock[0]+=1.;await asyncio.sleep(0)
        m.sleep=sleep
        self.assertFalse(await m.travel(g.request.pose,g,10.))
        self.assertEqual(m.last_travel_reason,'no_odometry_progress')
        self.assertLess(clock[0],10.+m.leg_timeout)
        self.assertEqual(calls,['cancel']);self.assertTrue(result.done())

    async def test_strict_normal_motion_cannot_be_preempted_by_future_path_heuristic(self):
        from test_t5_checked_retreat import scene
        m,g=self.base();result,calls=self.attach_nav(m,status=4)
        m.recovery_only_when_stuck=True;m.rrt_enabled=True;m.ready=True;m.stall_evidence={}
        m.stall_scene_stamp=-1.;m.stall_scene_result=None;m.nav_request=(.1,0.,0.);m.nav_request_stamp=10.
        data=scene([(1.4,.75)],pose=(1.,1.,0.));m.detour_scene=lambda:(data,'ready');m.escape_costmap=S(stamp=10.,at_map=lambda *args:0)
        m.local_detour_needed=lambda *a:self.fail('A future path heuristic must never cancel healthy navigation')
        clock=[10.];m.now=lambda:clock[0];m.pose=lambda *a:(1.+.02*(clock[0]-10.),1.,0.)
        g.request.pose.pose.position.x=2.
        async def tick(*args):
            clock[0]+=.1;m.nav_request_stamp=clock[0];m.escape_costmap.stamp=clock[0]
            if clock[0]>=14.:result.set_result(S(status=4))
            await asyncio.sleep(0)
        m.sleep=tick
        self.assertTrue(await m.travel(g.request.pose,g,10.))
        self.assertEqual(calls,[]);self.assertFalse(m.confirmed_stall)

    async def test_strict_real_standstill_near_obstacle_cancels_only_after_confirmation(self):
        from test_t5_checked_retreat import scene
        m,g=self.base();result,calls=self.attach_nav(m)
        m.recovery_only_when_stuck=True;m.ready=True;m.stall_evidence={}
        m.stall_scene_stamp=-1.;m.stall_scene_result=None;m.nav_request=(.1,0.,0.);m.nav_request_stamp=10.
        data=scene([(1.4,.75)],pose=(1.,1.,0.));m.detour_scene=lambda:(data,'ready');m.escape_costmap=S(stamp=10.,at_map=lambda *args:0)
        clock=[10.];m.now=lambda:clock[0];g.request.pose.pose.position.x=2.
        async def tick(*args):
            clock[0]+=.1;m.nav_request_stamp=clock[0];m.escape_costmap.stamp=clock[0];await asyncio.sleep(0)
        m.sleep=tick
        self.assertFalse(await m.travel(g.request.pose,g,10.))
        self.assertEqual(m.last_travel_reason,'confirmed_navigation_stall');self.assertTrue(m.confirmed_stall)
        self.assertGreaterEqual(clock[0],12.9);self.assertLess(clock[0],13.3);self.assertEqual(calls,['cancel'])

    async def test_exploration_arrival_keeps_navigator_running_without_forcing_final_yaw(self):
        m,g=self.base();result,calls=self.attach_nav(m)
        target=Pose();target.pose.position.x=1.;target.pose.position.y=1.
        target.pose.orientation.z=1.;target.pose.orientation.w=0.
        self.assertTrue(await m.travel(target,g,10.,exploration=True))
        self.assertEqual(m.last_travel_reason,'frontier_position_reached')
        self.assertEqual(calls,[]);self.assertFalse(result.done())
        self.assertIs(m.carried_nav[1],result)

    async def test_cleanup_waits_for_terminal_result_despite_parent_cancel(self):
        m,g=self.base();g.is_cancel_requested=True
        result=asyncio.get_running_loop().create_future();events=[]
        def cancel():
            events.append('requested')
            ack=asyncio.get_running_loop().create_future();ack.set_result(None);return ack
        async def sleep(*args):
            events.append('drained')
            result.set_result(S(status=5));await asyncio.sleep(0)
        m.sleep=sleep
        await m.stop_navigation(S(cancel_goal_async=cancel),result)
        self.assertEqual(events,['requested','drained'])

    async def test_same_map_is_not_counted_repeatedly_as_new_observation(self):
        m,g=self.base();a=np.full((40,40),100);a[2:-2,2:-2]=0
        m.map=S(info=S(resolution=.1,width=40,height=40,origin=S(position=S(x=0.,y=0.),
            orientation=S(x=0.,y=0.,z=0.,w=1.))),data=a.ravel().tolist())
        async def yes(*args):return True
        m.reachable_goal=yes
        calls=[]
        async def sleep(*args):
            calls.append('poll')
            if len(calls)==5:g.is_cancel_requested=True
            await asyncio.sleep(0)
        async def travel(*args,**kwargs):
            self.fail('Final route must not start after two wall polls of one map')
        m.sleep=sleep;m.travel=travel
        await m.execute(g)
        self.assertEqual(self.states,['canceled']);self.assertEqual(len(calls),5)

    async def test_overlapping_internal_leg_is_rejected(self):
        m,g=self.base()
        m.nav_pending_result=asyncio.get_running_loop().create_future()
        with self.assertRaisesRegex(RuntimeError,'Previous internal navigation'):
            await m.travel(g.request.pose,g,10.)

    async def test_frontier_shortcut_is_not_applied_to_final_goal(self):
        m,g=self.base();result,calls=self.attach_nav(m,status=4)
        async def sleep(*args):
            result.set_result(S(status=4));await asyncio.sleep(0)
        m.sleep=sleep
        self.assertTrue(await m.travel(g.request.pose,g,10.,exploration=False))
        self.assertEqual(calls,[])
        self.assertEqual(m.last_travel_reason,'nav_succeeded')

    async def test_motion_is_disabled_before_waiting_for_nav2_cancel(self):
        m,g=self.base();result=asyncio.get_running_loop().create_future()
        enabled=[];m.motion_allowed=True;m.active=S(publish=lambda msg:enabled.append(msg.data))
        def cancel():
            self.assertFalse(m.motion_allowed)
            self.assertEqual(enabled,[False])
            result.set_result(S(status=5))
            ack=asyncio.get_running_loop().create_future();ack.set_result(None);return ack
        await m.stop_navigation(S(cancel_goal_async=cancel),result)

    async def test_handover_preempts_without_stop_between_goals(self):
        m,g=self.base();first_result,cancels=self.attach_nav(m);signals=[]
        m.active=S(publish=lambda msg:signals.append(msg.data))
        target=Pose();target.pose.position.x=target.pose.position.y=1.
        self.assertTrue(await m.travel(target,g,10.,exploration=True))
        self.assertEqual(cancels,[]);self.assertTrue(m.motion_allowed)
        self.assertEqual(signals,[False,True])
        second_result=asyncio.get_running_loop().create_future()
        def send(_):
            # Nav2's accepted preemption terminates the old action without cancel.
            first_result.set_result(S(status=6))
            handle=S(accepted=True,get_result_async=lambda:second_result,
                     cancel_goal_async=lambda:self.fail('No cancellation during smooth preemption'))
            future=asyncio.get_running_loop().create_future();future.set_result(handle);return future
        m.nav=S(send_goal_async=send)
        self.assertTrue(await m.travel(target,g,10.,exploration=True))
        self.assertTrue(m.motion_allowed)
        self.assertEqual(signals,[False,True,True])

    async def test_rejected_handover_stops_and_cancels_old_goal(self):
        m,g=self.base();first,cancels=self.attach_nav(m)
        target=Pose();target.pose.position.x=target.pose.position.y=1.
        await m.travel(target,g,10.,exploration=True)
        reply=asyncio.get_running_loop().create_future();reply.set_result(S(accepted=False))
        m.nav=S(send_goal_async=lambda _:reply)
        self.assertFalse(await m.travel(target,g,10.,exploration=True))
        self.assertFalse(m.motion_allowed);self.assertEqual(cancels,['cancel'])
        self.assertTrue(first.done());self.assertIsNone(m.carried_nav)

    async def test_carried_navigation_is_stopped_on_cleanup(self):
        m,g=self.base();first,cancels=self.attach_nav(m)
        target=Pose();target.pose.position.x=target.pose.position.y=1.
        await m.travel(target,g,10.,exploration=True)
        await m.stop_carried_navigation()
        self.assertFalse(m.motion_allowed);self.assertTrue(first.done())
        self.assertEqual(cancels,['cancel'])

    async def test_early_handover_requires_real_odometry_displacement(self):
        m,g=self.base();result,cancels=self.attach_nav(m)
        target=Pose();target.pose.position.x=1.3;target.pose.position.y=1.
        loops=[]
        async def sleep(*args):
            loops.append(1)
            g.is_cancel_requested=True
            await asyncio.sleep(0)
        m.sleep=sleep
        self.assertFalse(await m.travel(target,g,10.,exploration=True))
        self.assertEqual(loops,[1]);self.assertEqual(cancels,['cancel'])

    async def test_recovery_refuses_missing_rear_camera(self):
        m,g=self.base();m.map=S();m.camera_stamps={};m.last_travel_reason='no_odometry_progress'
        target = Pose()
        target.pose.position.y = 1.
        with patch.object(self.module,'FrontierMap',lambda *_:object()),patch.object(self.module,'recovery_translations',return_value=[]):
            self.assertFalse(await m.recover_once(g, 10., target))
        self.assertFalse(m.motion_allowed)

    async def test_no_backup_without_a_navigation_stall_even_when_target_is_ahead(self):
        m, goal = self.base()
        m.map = S()
        m.camera_stamps = {'/camera_rearDown': 10.}
        m.last_travel_reason = 'not_started'
        target = Pose()
        target.pose.position.x = 3.5
        target.pose.position.y = 1.
        m.backup = S(server_is_ready=lambda: self.fail('must not try BackUp with a goal ahead'))
        reports = []
        m.report = lambda state, **detail: reports.append((state, detail))
        self.assertFalse(m.recovery_warranted())
        self.assertFalse(await m.recover_once(goal, 10., target))
        self.assertFalse(m.motion_allowed)
        self.assertEqual(reports, [('recovery_refused', {'reason': 'no_navigation_stall'})])

    async def test_recovery_can_back_away_from_a_goal_ahead_and_cleans_mode(self):
        from unittest.mock import patch
        m,g=self.base();m.camera_stamps={'/camera_rearDown':10.};m.map=S();m.last_travel_reason='no_odometry_progress'
        target = Pose()
        target.pose.position.x = 2.
        target.pose.position.y = 1.
        position=[1.]
        m.pose = lambda *args: (position[0], 1., 0.)
        sent=[];enabled=[];result=asyncio.get_running_loop().create_future()
        m.active=S(publish=lambda msg:enabled.append((msg.data,m.motion_mode)))
        def send(req):
            sent.append(req)
            handle=S(accepted=True,get_result_async=lambda:result,
                     cancel_goal_async=lambda:self.fail('Successful backup must not be canceled'))
            f=asyncio.get_running_loop().create_future();f.set_result(handle);return f
        m.backup=S(server_is_ready=lambda:True,send_goal_async=send)
        async def sleep(*args):
            position[0]=.85
            result.set_result(S(status=4));await asyncio.sleep(0)
        m.sleep=sleep
        with patch.object(self.module,'FrontierMap',lambda *_:object()),patch.object(self.module,'recovery_translations',return_value=[{'direction':'backward','dx':-.15,'dy':0.,'xy':(.85,1.),'cameras':['/camera_rearDown'],'score':0.,'clearance_m':1.}]):
            self.assertTrue(await m.recover_once(g, 10., target))
        self.assertEqual(len(sent),1)
        self.assertEqual(sent[0].target.x,.15);self.assertEqual(sent[0].speed,.1)
        self.assertIn((True,'recovery_reverse'),enabled)
        self.assertEqual(enabled[-1],(False,'idle'))

    async def test_no_successor_finishes_existing_waypoint_without_new_goal(self):
        m,g=self.base();result,cancels=self.attach_nav(m)
        target=Pose();target.pose.position.x=target.pose.position.y=1.
        await m.travel(target,g,10.,exploration=True)
        m.nav=S(send_goal_async=lambda _:self.fail('Must not submit duplicate goal'))
        self.assertTrue(await m.finish_carried_navigation(g,10.))
        self.assertEqual(cancels,['cancel']);self.assertIsNone(m.carried_nav)
        self.assertFalse(m.motion_allowed)

    async def test_handover_can_start_before_waypoint_only_after_translation(self):
        m,g=self.base();result,cancels=self.attach_nav(m)
        target=Pose();target.pose.position.x=1.4;target.pose.position.y=1.
        position=[1.];signals=[]
        m.pose=lambda *args:(position[0],1.,0.)
        m.active=S(publish=lambda msg:signals.append(msg.data))
        async def sleep(*args):
            position[0]=1.15
            await asyncio.sleep(0)
        m.sleep=sleep
        self.assertTrue(await m.travel(target,g,10.,exploration=True))
        self.assertEqual(m.last_travel_reason,'frontier_handover_ready')
        self.assertEqual(cancels,[]);self.assertFalse(result.done())
        self.assertEqual(signals,[False,True]);self.assertTrue(m.motion_allowed)

    async def test_balanced_validated_frontier_handover_uses_radius_without_cancel(self):
        m,g=self.balanced_fixture();m.handover_distance=.4
        position=[2.];m.pose=lambda *a:(position[0],2.,0.)
        result,cancels=self.attach_nav(m)
        async def tick(*a):position[0]=2.2;await asyncio.sleep(0)
        m.sleep=tick;target=m.make_pose((2.6,2.),0.)
        self.assertTrue(await m.travel(target,g,10.,exploration=True))
        self.assertEqual(m.last_travel_reason,'frontier_handover_ready')
        self.assertEqual(cancels,[]);self.assertFalse(result.done());self.assertTrue(m.motion_allowed)
        # No successor: do not resume driving the remaining 40cm toward the obstacle.
        self.assertTrue(await m.finish_carried_navigation(g,10.))
        self.assertEqual(cancels,['cancel']);self.assertFalse(m.motion_allowed)

    async def test_final_goal_never_uses_radius_handover(self):
        m,g=self.balanced_fixture();m.handover_distance=.4
        m.radius_frontier_ready=lambda *a:self.fail('Final goal cannot use exploration radius')
        m.pose=lambda *a:(2.,2.,0.);result,cancels=self.attach_nav(m)
        async def tick(*a):g.is_cancel_requested=True;await asyncio.sleep(0)
        m.sleep=tick
        self.assertFalse(await m.travel(m.make_pose((2.3,2.),0.),g,10.,exploration=False))
        self.assertEqual(cancels,['cancel'])

    async def test_locked_passage_prevents_radius_handover(self):
        m,g=self.balanced_fixture();m.handover_distance=.4;m.passage_locked=True
        self.assertFalse(m.radius_frontier_ready((2.,2.,0.),m.make_pose((2.3,2.),0.),.2))

    async def test_stale_map_prevents_radius_handover(self):
        m,g=self.balanced_fixture();m.handover_distance=.4;m.map_stamp=1.
        self.assertFalse(m.radius_frontier_ready((2.,2.,0.),m.make_pose((2.3,2.),0.),.2))

    async def test_radius_handover_does_not_record_an_unobserved_boundary(self):
        from test_t5_frontiers import message
        from go1_navigation.frontiers import FrontierMap
        from go1_navigation.frontier_ranking import FrontierRanking
        m,g=self.base();m.pose_validation=True;m.exploration_enabled=True
        m.frontier_ranking=FrontierRanking(strict=False);m.rejected_poses={}
        m.map=message(np.zeros((80,80),dtype=int),.05)
        grid=FrontierMap(m.map,.1);m.route_geometry=lambda:(grid,None)
        g.request.pose=m.make_pose((3.,1.),0.);calls=[0]
        async def reachable(*a):calls[0]+=1;return calls[0]>1
        candidate={'xy':(1.4,1.),'pose':m.make_pose((1.4,1.),0.),'distance':.4,
            'frontier':(1.7,1.),'view_signature':frozenset({(17,10),(17,11),(17,12)})}
        m.exploration_candidates=lambda *a:[candidate] if calls[0]==1 else []
        async def select(*a):return candidate
        async def early(*a,**k):m.last_travel_reason='frontier_handover_ready';return True
        async def final(*a,**k):m.pose=lambda *a:(3.,1.,0.);return True
        m.reachable_goal=reachable;m.select_frontier_pose=select;m.travel_with_retreat=early;m.travel=final
        m.retreat_on_stall=True
        await m.execute(g)
        self.assertEqual(self.states,['succeeded'])
        self.assertEqual(m.frontier_ranking.visits,[])

    async def check_completed_frontier_memory(self,reason,ok):
        from test_t5_frontiers import message
        from go1_navigation.frontiers import FrontierMap
        from go1_navigation.frontier_ranking import FrontierRanking
        m,g=self.base();m.pose_validation=True;m.exploration_enabled=True
        m.frontier_ranking=FrontierRanking(strict=False,reject_low_information=True);m.rejected_poses={}
        m.map=message(np.zeros((80,80),dtype=int),.05)
        grid=FrontierMap(m.map,.1);m.route_geometry=lambda:(grid,None)
        g.request.pose=m.make_pose((3.,1.),0.);calls=[0]
        async def reachable(*a):calls[0]+=1;return calls[0]>1
        candidate={'xy':(1.4,1.),'pose':m.make_pose((1.4,1.),0.),'distance':.4,
            'frontier':(1.7,1.),'view_signature':frozenset({(17,10),(17,11),(17,12)})}
        m.exploration_candidates=lambda *a:[candidate] if calls[0]==1 else []
        async def select(*a):return candidate
        async def approach(*a,**k):m.last_travel_reason=reason;return ok
        async def final(*a,**k):m.pose=lambda *a:(3.,1.,0.);return True
        m.reachable_goal=reachable;m.select_frontier_pose=select
        m.travel_with_retreat=approach;m.travel=final;m.retreat_on_stall=True
        await m.execute(g)
        self.assertEqual(self.states,['succeeded'])
        self.assertEqual(len(m.frontier_ranking.visits),int(ok))
        self.assertEqual(len(m.frontier_ranking.view_visits),int(ok))

    async def test_unchecked_return_does_not_complete_unknown_view(self):
        await self.check_completed_frontier_memory('frontier_reselect_after_unchecked_reverse',False)

    async def test_failed_recovery_budget_does_not_complete_unknown_view(self):
        await self.check_completed_frontier_memory('frontier_recovery_budget_exhausted',False)

    async def test_successful_frontier_still_records_completed_view(self):
        await self.check_completed_frontier_memory('reached',True)

    async def test_recovery_refuses_occupied_swept_map_without_sending_action(self):
        from unittest.mock import patch
        m,g=self.base();m.camera_stamps={'/camera_rearDown':10.};m.map=S();m.last_travel_reason='no_odometry_progress'
        target = Pose()
        target.pose.position.y = 1.
        m.backup=S(server_is_ready=lambda:True,send_goal_async=lambda _:self.fail('Must not move into occupied rear region'))
        with patch.object(self.module,'FrontierMap',lambda *_:object()),patch.object(self.module,'recovery_translations',return_value=[]):
            self.assertFalse(await m.recover_once(g, 10., target))
        self.assertFalse(m.motion_allowed)

    async def test_recovery_stops_if_rear_camera_becomes_stale(self):
        from unittest.mock import patch
        m,g=self.base();m.camera_stamps={'/camera_rearDown':10.};m.map=S();m.last_travel_reason='no_odometry_progress'
        target = Pose()
        target.pose.position.y = 1.
        result,cancels=self.attach_nav(m);m.backup=S(server_is_ready=lambda:True,send_goal_async=m.nav.send_goal_async)
        clock=[10.];m.now=lambda:clock[0]
        async def sleep(*args):clock[0]=10.6;await asyncio.sleep(0)
        m.sleep=sleep
        with patch.object(self.module,'FrontierMap',lambda *_:object()),patch.object(self.module,'recovery_translations',return_value=[{'direction':'backward','dx':-.15,'dy':0.,'xy':(.85,1.),'cameras':['/camera_rearDown'],'score':0.,'clearance_m':1.}]):
            self.assertFalse(await m.recover_once(g, 10., target))
        self.assertFalse(m.motion_allowed);self.assertEqual(cancels,['cancel'])
        self.assertTrue(result.done())

    async def test_recovery_rejects_success_without_measured_displacement(self):
        m,g=self.base();m.map=S();m.camera_stamps={'/camera_rearDown':10.}
        m.last_travel_reason='no_odometry_progress'
        terminal=asyncio.get_running_loop().create_future();terminal.set_result(S(status=4))
        handle=S(accepted=True,get_result_async=lambda:terminal)
        accepted=asyncio.get_running_loop().create_future();accepted.set_result(handle)
        m.backup=S(server_is_ready=lambda:True,send_goal_async=lambda _:accepted)
        with patch.object(self.module,'FrontierMap',lambda *_:object()),patch.object(self.module,'recovery_translations',return_value=[{'direction':'backward','dx':-.15,'dy':0.,'xy':(.85,1.),'cameras':['/camera_rearDown'],'score':0.,'clearance_m':1.}]):
            self.assertFalse(await m.recover_once(g,10.,g.request.pose))
        self.assertEqual(m.recovery_count,1)
        self.assertFalse(m.motion_allowed)

    async def test_recovery_budget_limits_consecutive_and_total_attempts(self):
        for total,consecutive in ((8,0),(1,2)):
            m,g=self.base();m.map=S();m.camera_stamps={'/camera_rearDown':10.}
            m.last_travel_reason='no_odometry_progress'
            m.recovery_count=total;m.recovery_consecutive=consecutive
            m.backup=S(server_is_ready=lambda:self.fail('Exhausted budget must not submit recovery'))
            self.assertFalse(await m.recover_once(g,10.,g.request.pose))
            self.assertFalse(m.motion_allowed)

    async def test_recovery_does_not_count_forward_displacement_as_escape(self):
        m,g=self.base();m.map=S();m.camera_stamps={'/camera_rearDown':10.}
        m.last_travel_reason='no_odometry_progress';position=[1.]
        m.pose=lambda *args:(position[0],1.,0.)
        terminal,cancels=self.attach_nav(m)
        m.backup=S(server_is_ready=lambda:True,send_goal_async=m.nav.send_goal_async)
        async def sleep(*args):
            position[0]=1.15;terminal.set_result(S(status=4));await asyncio.sleep(0)
        m.sleep=sleep
        with patch.object(self.module,'FrontierMap',lambda *_:object()),patch.object(self.module,'recovery_translations',return_value=[{'direction':'backward','dx':-.15,'dy':0.,'xy':(.85,1.),'cameras':['/camera_rearDown'],'score':0.,'clearance_m':1.}]):
            self.assertFalse(await m.recover_once(g,10.,g.request.pose))
        self.assertFalse(m.motion_allowed)

    async def test_excessive_recovery_displacement_cancels_the_action(self):
        m,g=self.base();m.map=S();m.camera_stamps={'/camera_rearDown':10.}
        m.last_travel_reason='no_odometry_progress';position=[1.]
        m.pose=lambda *args:(position[0],1.,0.)
        terminal,cancels=self.attach_nav(m)
        m.backup=S(server_is_ready=lambda:True,send_goal_async=m.nav.send_goal_async)
        async def sleep(*args):position[0]=.7;await asyncio.sleep(0)
        m.sleep=sleep
        with patch.object(self.module,'FrontierMap',lambda *_:object()),patch.object(self.module,'recovery_translations',return_value=[{'direction':'backward','dx':-.15,'dy':0.,'xy':(.85,1.),'cameras':['/camera_rearDown'],'score':0.,'clearance_m':1.}]):
            self.assertFalse(await m.recover_once(g,10.,g.request.pose))
        self.assertEqual(cancels,['cancel']);self.assertTrue(terminal.done())
        self.assertFalse(m.motion_allowed)

    async def test_cancel_prevents_recovery(self):
        m,g=self.base();g.is_cancel_requested=True
        m.last_travel_reason='no_odometry_progress'
        m.backup=S(server_is_ready=lambda:self.fail('Canceled mission must not move'))
        self.assertFalse(await m.recover_once(g,10.,g.request.pose))

    async def test_lateral_recovery_uses_private_nav2_and_measures_side_progress(self):
        m,g=self.base();m.map=S();m.camera_stamps={'/camera_left':10.}
        m.last_travel_reason='no_odometry_progress';position=[1.];sent=[];signals=[]
        m.pose=lambda *args:(1.,position[0],0.)
        terminal=asyncio.get_running_loop().create_future()
        def send(req):
            sent.append(req)
            handle=S(accepted=True,get_result_async=lambda:terminal)
            accepted=asyncio.get_running_loop().create_future();accepted.set_result(handle);return accepted
        m.nav=S(server_is_ready=lambda:True,send_goal_async=send)
        m.active=S(publish=lambda msg:signals.append((msg.data,m.motion_mode)))
        option={'direction':'left','dx':0.,'dy':.15,'xy':(1.,1.15),'cameras':['/camera_left'],'score':1.,'clearance_m':.5}
        async def sleep(*args):
            position[0]=1.15;terminal.set_result(S(status=4));await asyncio.sleep(0)
        m.sleep=sleep
        with patch.object(self.module,'FrontierMap',lambda *_:object()),patch.object(self.module,'recovery_translations',return_value=[option]):
            self.assertTrue(await m.recover_once(g,10.,g.request.pose))
        self.assertEqual(len(sent),1)
        self.assertEqual(sent[0].behavior_tree,m.recovery_tree)
        self.assertEqual(sent[0].pose.pose.position.y,1.15)
        self.assertIn((True,'recovery_lateral'),signals)
        self.assertEqual(signals[-1],(False,'idle'))
        self.assertEqual(m.recovery_tried,{'left'})

    async def test_lateral_recovery_stops_when_side_camera_becomes_stale(self):
        m,g=self.base();m.map=S();m.camera_stamps={'/camera_left':10.}
        m.last_travel_reason='no_odometry_progress';clock=[10.];m.now=lambda:clock[0]
        terminal,cancels=self.attach_nav(m);m.nav.server_is_ready=lambda:True
        option={'direction':'left','dx':0.,'dy':.15,'xy':(1.,1.15),'cameras':['/camera_left'],'score':1.,'clearance_m':.5}
        async def sleep(*args):clock[0]=10.6;await asyncio.sleep(0)
        m.sleep=sleep
        with patch.object(self.module,'FrontierMap',lambda *_:object()),patch.object(self.module,'recovery_translations',return_value=[option]):
            self.assertFalse(await m.recover_once(g,10.,g.request.pose))
        self.assertEqual(cancels,['cancel']);self.assertTrue(terminal.done())
        self.assertFalse(m.motion_allowed)

    async def test_a_previously_tried_recovery_direction_is_not_repeated(self):
        m,g=self.base();m.map=S();m.camera_stamps={'/camera_left':10.}
        m.last_travel_reason='no_odometry_progress';m.recovery_tried={'left'}
        m.nav=S(server_is_ready=lambda:self.fail('Already tried direction should be skipped'))
        option={'direction':'left','dx':0.,'dy':.15,'xy':(1.,1.15),'cameras':['/camera_left'],'score':1.,'clearance_m':.5}
        with patch.object(self.module,'FrontierMap',lambda *_:object()),patch.object(self.module,'recovery_translations',return_value=[option]):
            self.assertFalse(await m.recover_once(g,10.,g.request.pose))
        self.assertEqual(m.recovery_count,0)

    async def test_lateral_recovery_cancels_if_heading_changes_too_far(self):
        m,g=self.base();m.map=S();m.camera_stamps={'/camera_left':10.}
        m.last_travel_reason='no_odometry_progress';heading=[0.]
        m.pose=lambda *args:(1.,1.,heading[0])
        terminal,cancels=self.attach_nav(m);m.nav.server_is_ready=lambda:True
        option={'direction':'left','dx':0.,'dy':.15,'xy':(1.,1.15),'cameras':['/camera_left'],'score':1.,'clearance_m':.5}
        async def sleep(*args):heading[0]=.5;await asyncio.sleep(0)
        m.sleep=sleep
        with patch.object(self.module,'FrontierMap',lambda *_:object()),patch.object(self.module,'recovery_translations',return_value=[option]):
            self.assertFalse(await m.recover_once(g,10.,g.request.pose))
        self.assertEqual(cancels,['cancel']);self.assertTrue(terminal.done())

    async def test_temporary_frontier_cooldown_does_not_abort_after_twenty_maps(self):
        m,g=self.base();m.map=S();clock=[10.];m.now=lambda:clock[0];reports=[];moves=[]
        m.report=lambda state,**details:reports.append(state)
        candidate={'xy':(2.,1.),'distance':1.}
        grid=S(candidates=lambda robot,goal,excluded:[candidate] if not excluded else [])
        async def reachable(*args):return False
        async def travel(*args,**kwargs):
            moves.append(1);m.last_travel_reason='nav_failed';m.last_travel_elapsed=.1
            return False
        async def sleep(*args):
            clock[0]+=.1;m.map_stamp=clock[0];m.map_generation+=1
            if m.map_generation>=30:g.is_cancel_requested=True
            await asyncio.sleep(0)
        m.reachable_goal=reachable;m.travel=travel;m.sleep=sleep
        with patch.object(self.module,'FrontierMap',lambda *_:grid):await m.execute(g)
        self.assertEqual(self.states,['canceled'])
        self.assertEqual(len(moves),1)
        self.assertIn('waiting_frontier_retry',reports)

    async def test_frontier_is_retried_after_its_temporary_cooldown_expires(self):
        m,g=self.base();m.map=S();clock=[10.];m.now=lambda:clock[0];moves=[]
        candidate={'xy':(2.,1.),'distance':1.}
        grid=S(candidates=lambda robot,goal,excluded:[candidate] if not excluded else [])
        async def reachable(*args):return False
        async def travel(*args,**kwargs):
            moves.append(clock[0]);m.last_travel_reason='nav_failed';m.last_travel_elapsed=.1
            if len(moves)>=2:g.is_cancel_requested=True
            return False
        async def sleep(*args):
            clock[0]+=1.;m.map_stamp=clock[0];m.map_generation+=1
            await asyncio.sleep(0)
        m.reachable_goal=reachable;m.travel=travel;m.sleep=sleep
        with patch.object(self.module,'FrontierMap',lambda *_:grid):await m.execute(g)
        self.assertEqual(self.states,['canceled'])
        self.assertEqual(len(moves),2)
        self.assertGreaterEqual(moves[1]-moves[0],m.frontier_retry_s)

    async def test_genuinely_empty_frontiers_still_end_with_a_bounded_failure(self):
        m,g=self.base();m.map=S()
        async def reachable(*args):return False
        m.reachable_goal=reachable
        with patch.object(self.module,'FrontierMap',lambda *_:S(candidates=lambda *a:[])):
            await m.execute(g)
        self.assertEqual(self.states,['aborted'])
        self.assertFalse(m.motion_allowed)

    async def test_unconfirmed_cancel_blocks_new_public_goal(self):
        from unittest.mock import patch
        m,g=self.base();result=asyncio.get_running_loop().create_future();m.nav_pending_result=result
        wall=[0.]
        async def sleep(*args):wall[0]+=1.;await asyncio.sleep(0)
        m.sleep=sleep
        with patch.object(self.module,'time',S(monotonic=lambda:wall[0])):
            with self.assertRaisesRegex(RuntimeError,'cancellation did not finish'):
                await m.stop_navigation(S(cancel_goal_async=lambda:None),result)
        self.assertFalse(m.motion_allowed)
        m.busy=False;m.get_logger=lambda:S(warning=lambda _:None)
        with patch.object(self.module,'GoalResponse',S(REJECT=0,ACCEPT=1)):
            self.assertEqual(m.accept(g.request),0)

    async def test_quick_planning_failure_does_not_trigger_reverse(self):
        m,g=self.base();m.last_travel_reason='nav_failed';m.last_travel_elapsed=.1
        self.assertFalse(m.recovery_warranted())
        m.last_travel_reason='no_odometry_progress'
        self.assertTrue(m.recovery_warranted())

    async def test_completed_acceptance_future_does_not_release_ownership_before_cleanup(self):
        from unittest.mock import patch
        m,g=self.base();m.busy=False;m.get_logger=lambda:S(warning=lambda _:None)
        callbacks=[]
        send=S(done=lambda:True,result=lambda:S(accepted=False),add_done_callback=callbacks.append)
        m.reserve_late_request(send)
        with patch.object(self.module,'GoalResponse',S(REJECT=0,ACCEPT=1)):
            self.assertEqual(m.accept(g.request),0)
            callbacks[0](send)
            self.assertEqual(m.accept(g.request),1)

    async def test_late_accepted_goal_is_tracked_until_terminal_result(self):
        m,g=self.base();terminal=asyncio.get_running_loop().create_future();calls=[]
        handle=S(accepted=True,get_result_async=lambda:terminal,cancel_goal_async=lambda:calls.append('cancel'))
        callbacks=[];send=S(result=lambda:handle,add_done_callback=callbacks.append)
        m.reserve_late_request(send);callbacks[0](send)
        self.assertIs(m.nav_pending_result,terminal)
        self.assertEqual(calls,['cancel']);self.assertFalse(m.late_request_pending)

    async def test_two_quick_failures_at_same_pose_trigger_recovery(self):
        m,g=self.base();m.last_travel_reason='nav_failed';m.last_travel_elapsed=.1
        m.record_nav_failure();self.assertFalse(m.recovery_warranted())
        m.record_nav_failure();self.assertTrue(m.recovery_warranted())
        m.pose=lambda *args:(1.4,1.,0.)
        m.record_nav_failure();self.assertFalse(m.recovery_warranted())

    async def test_old_failures_do_not_force_recovery_in_new_epoch(self):
        m,g=self.base();m.last_travel_reason='nav_failed';m.last_travel_elapsed=.1
        m.record_nav_failure();m.now=lambda:50.;m.record_nav_failure()
        self.assertFalse(m.recovery_warranted())
        m.now=lambda:0.;m.record_nav_failure();self.assertFalse(m.recovery_warranted())

    async def test_accepted_quick_nav_failures_are_recorded_by_travel(self):
        m,g=self.base();result,calls=self.attach_nav(m)
        result.set_result(S(status=6))
        self.assertFalse(await m.travel(g.request.pose,g,10.))
        self.assertEqual(len(m.nav_failures),1)
        result,calls=self.attach_nav(m);result.set_result(S(status=6))
        self.assertFalse(await m.travel(g.request.pose,g,10.))
        self.assertTrue(m.recovery_warranted())

    async def test_corner_request_cancels_normal_nav_before_new_action(self):
        m,g=self.base();m.corner_enabled=True;result,calls=self.attach_nav(m)
        m.corner_request=lambda _:dict(heading=1.57,anchor=[1.,1.],angle=1.57)
        self.assertFalse(await m.travel(g.request.pose,g,10.))
        self.assertEqual(m.last_travel_reason,'corner_manoeuvre_required')
        self.assertEqual(calls,['cancel']);self.assertTrue(result.done())
        self.assertFalse(m.motion_allowed)

    async def test_retired_or_stale_plan_cannot_trigger_corner(self):
        m,g=self.base();m.corner_enabled=True
        path=S(header=S(frame_id='map'),poses=[Pose(),Pose(),Pose()])
        path.poses[-1].pose.position.x=9.
        m.on_path(path)
        self.assertIsNone(m.corner_request(g.request.pose))
        m.corner_path_stamp=-1.
        self.assertIsNone(m.corner_request(g.request.pose))

    async def test_corner_action_cancel_disables_motion_and_drains_result(self):
        m,g=self.base();result,calls=self.attach_nav(m)
        g.is_cancel_requested=True;m.corner_action_started=False;m.nav.server_is_ready=lambda:True
        self.assertFalse(await m.corner_action(m.nav,Action.Goal(),'corner_turn',
            'corner_turn',g,10.,.08,1.7,heading=1.57))
        self.assertFalse(m.motion_allowed if hasattr(m,'motion_allowed') else False)
        self.assertFalse(m.corner_action_started)

    async def test_corner_action_bounded_rotation_stops_on_translation(self):
        from go1_navigation.policy import CAMERAS
        m,g=self.base();result,calls=self.attach_nav(m)
        m.nav.server_is_ready=lambda:True;m.corner_action_started=False
        m.camera_stamps={p:10. for p in CAMERAS};m.map=S()
        n=[0]
        def pose(*args):
            n[0]+=1
            return (1.,1.,0.) if n[0]==1 else (1.2,1.,0.)
        m.pose=pose
        self.assertFalse(await m.corner_action(m.nav,Action.Goal(),'corner_turn',
            'corner_turn',g,10.,.08,1.7,heading=1.57))
        self.assertEqual(calls,['cancel']);self.assertFalse(m.motion_allowed)
        self.assertEqual(m.recovery_count,1)

    async def test_corner_rejected_goal_does_not_enable_movement(self):
        m,g=self.base();m.corner_action_started=False
        sent=asyncio.get_running_loop().create_future();sent.set_result(S(accepted=False))
        client=S(server_is_ready=lambda:True,send_goal_async=lambda _:sent)
        self.assertFalse(await m.corner_action(client,Action.Goal(),'corner_turn',
            'corner_turn',g,10.,.08,1.7,heading=1.57))
        self.assertFalse(m.motion_allowed);self.assertEqual(m.recovery_count,0)

    def corner_fixture(self):
        from test_t5_policy import grid
        from go1_navigation.policy import CAMERAS
        m,g=self.base();m.corner_enabled=True;m.pending_corner=dict(heading=math.pi/2,anchor=[2.,2.],angle=math.pi/2)
        m.map=S(info=S(resolution=.05,width=100,height=100,
            origin=S(position=S(x=0.,y=0.),orientation=S(x=0.,y=0.,z=0.,w=1.))),
            data=np.zeros((100,100),dtype=int).ravel().tolist())
        m.camera_stamps={p:10. for p in CAMERAS};m.pose=lambda *args:(2.,2.,0.)
        return m,g

    async def test_real_corner_sequence_spins_and_checks_actual_heading(self):
        for reaches_heading in (False,True):
            m,g=self.corner_fixture();sent=[]
            def send(req):
                sent.append(req);terminal=asyncio.get_running_loop().create_future()
                def result():
                    if reaches_heading:m.pose=lambda *args:(2.,2.,math.pi/2)
                    terminal.set_result(S(status=4));return terminal
                f=asyncio.get_running_loop().create_future()
                f.set_result(S(accepted=True,get_result_async=result));return f
            m.spin=S(server_is_ready=lambda:True,send_goal_async=send)
            self.assertEqual(await m.recover_corner(g,10.,g.request.pose),reaches_heading)
            self.assertEqual(len(sent),1);self.assertAlmostEqual(sent[0].target_yaw,math.pi/2)
            self.assertEqual(m.recovery_count,1);self.assertFalse(m.motion_allowed)

    async def test_corner_cancellation_after_acceptance_drains_action(self):
        m,g=self.corner_fixture();m.corner_action_started=False
        result=asyncio.get_running_loop().create_future();calls=[]
        def get_result():g.is_cancel_requested=True;return result
        def cancel():calls.append('cancel');result.set_result(S(status=5))
        sent=asyncio.get_running_loop().create_future()
        sent.set_result(S(accepted=True,get_result_async=get_result,cancel_goal_async=cancel))
        client=S(server_is_ready=lambda:True,send_goal_async=lambda _:sent)
        self.assertFalse(await m.corner_action(client,Action.Goal(),'corner_turn',
            'corner_turn',g,10.,.08,1.7,heading=math.pi/2))
        self.assertEqual(calls,['cancel']);self.assertFalse(m.motion_allowed)

    async def test_late_corner_acceptance_stays_owned_and_cannot_enable_motion(self):
        m,g=self.corner_fixture();m.corner_action_started=False
        future=asyncio.get_running_loop().create_future()
        client=S(server_is_ready=lambda:True,send_goal_async=lambda _:future)
        async def timeout(*args):return None
        m.wait=timeout
        self.assertFalse(await m.corner_action(client,Action.Goal(),'corner_turn',
            'corner_turn',g,10.,.08,1.7,heading=math.pi/2))
        self.assertTrue(m.late_request_pending);self.assertFalse(m.motion_allowed)
        terminal=asyncio.get_running_loop().create_future();calls=[]
        future.set_result(S(accepted=True,get_result_async=lambda:terminal,
                            cancel_goal_async=lambda:calls.append('cancel')))
        await asyncio.sleep(0)
        self.assertEqual(calls,['cancel']);self.assertIs(m.nav_pending_result,terminal)

    async def test_corner_actual_staging_pose_is_rechecked_before_spin(self):
        cm=self.module.CornerMission.recover_corner_legacy.__globals__
        m,g=self.corner_fixture();calls=[]
        m.spin=S(server_is_ready=lambda:True)
        plan=dict(xy=(2.1,2.),heading=math.pi/2,shift_m=.1,angle=math.pi/2)
        async def reposition(*args,**kw):
            calls.append('position');m.corner_action_started=True
            m.pose=lambda *args:(2.1,2.,0.)
            a=np.asarray(m.map.data).reshape(100,100);a[40,42]=100
            m.map.data=a.ravel().tolist();return True
        m.corner_action=reposition
        with patch.dict(cm,corner_plan=lambda *a,**k:plan):
            self.assertFalse(await m.recover_corner(g,10.,g.request.pose))
        self.assertEqual(calls,['position'])

    async def test_corner_manoeuvre_obeys_existing_recovery_budget(self):
        m,g=self.corner_fixture();m.last_travel_reason='corner_manoeuvre_required'
        m.recovery_count=m.recovery_total_limit
        async def unexpected(*args):raise AssertionError('budget must be checked first')
        m.recover_corner=unexpected
        self.assertFalse(await m.recover_once(g,10.,g.request.pose))

    async def test_normal_translation_resets_consecutive_corner_budget_on_long_leg(self):
        m,g=self.base();result,calls=self.attach_nav(m)
        clock=[10.];position=[1.];m.now=lambda:clock[0]
        m.pose=lambda *args:(position[0],1.,0.)
        m.recovery_consecutive=2;m.recovery_tried={'corner','left'};m.recovery_count=4
        m.nav_failures=[(10.,(1.,1.,0.))]
        async def advance(*args):
            clock[0]+=.1;position[0]+=.1
            if position[0]>1.35:result.set_result(S(status=4))
            await asyncio.sleep(0)
        m.sleep=advance
        self.assertTrue(await m.travel(g.request.pose,g,10.))
        self.assertEqual(m.recovery_consecutive,0);self.assertEqual(m.recovery_tried,set())
        self.assertEqual(m.recovery_count,4);self.assertEqual(m.nav_failures,[])

    def advance_episode_clock(self,m):
        clock=[10.];m.now=lambda:clock[0]
        async def tick(*args):
            clock[0]+=.1;m.map_stamp=clock[0]
            await asyncio.sleep(0)
        m.sleep=tick
        return clock

    async def test_unlimited_retreat_exceeds_twenty_until_cancel(self):
        m,g=self.base();m.recovery_limit=0;m.recovery_total_limit=0
        m.last_travel_reason='obstacle_blocked';calls=[];self.advance_episode_clock(m)
        async def fail(*args):
            calls.append(m.recovery_episode_attempts)
            if len(calls)==30:g.is_cancel_requested=True
            return False
        m.recover_once=fail
        self.assertFalse(await m.recover(g,10.,g.request.pose))
        self.assertEqual(len(calls),30);self.assertFalse(m.motion_allowed)

    async def test_unconfirmed_strict_recovery_cannot_cancel_running_navigation(self):
        m,g=self.base();m.recovery_only_when_stuck=True;m.confirmed_stall=False;m.motion_allowed=True
        async def cannot_cancel():self.fail('Unconfirmed recovery must not touch navigation ownership')
        m.stop_carried_navigation=cannot_cancel
        for reason in ('local_route_obstructed','frontier_pose_unreachable','nav_failed','no_odometry_progress'):
            m.last_travel_reason=reason
            self.assertFalse(await m.recover_once(g,10.,g.request.pose))
            self.assertFalse(await m.recover(g,10.,g.request.pose))
            self.assertTrue(m.motion_allowed)

    async def test_strict_stall_uses_short_exit_without_route_detour(self):
        m,g=self.base();m.map=S();m.recovery_only_when_stuck=True;m.confirmed_stall=True
        m.rrt_enabled=True;calls=[]
        async def checked(*args):calls.append('nearest');return True
        async def cannot_detour(*args):self.fail('No long route takeover for a short exit')
        m.recover_checked_retreat=checked;m.recover_local_detour=cannot_detour
        self.assertTrue(await m.recover_once(g,10.,g.request.pose));self.assertEqual(calls,['nearest'])

    async def test_one_completed_reposition_consumes_confirmation_before_next_move(self):
        m,g=self.base();m.recovery_only_when_stuck=True;m.confirmed_stall=True;m.stall_evidence={}
        async def success(*a):return True
        m.recover_once=success
        self.assertTrue(await m.recover(g,10.,g.request.pose))
        self.assertFalse(m.confirmed_stall);self.assertFalse(m.recovery_warranted())

    async def test_strict_checked_exit_executes_nearest_lower_cost_pose(self):
        m,g,scene,requests,proof,paths,result,module,position=self.detour_fixture()
        m.recovery_only_when_stuck=True;m.confirmed_stall=True
        scene['points']=np.array([[2.4,1.75]])
        m.escape_costmap=S(stamp=10.,at_map=lambda xy,s:max(0,80-int(math.dist(xy,(2.4,1.75))*100)))
        with patch.dict(module,Path=lambda:S(header=S(),poses=[])):
            self.assertTrue(await m.recover_checked_retreat(g,10.,g.request.pose))
        self.assertAlmostEqual(math.dist((2.,2.),position[:2]),.05)
        self.assertEqual(m.recovery_selection['method'],'nearest_clear_exit')
        self.assertFalse(m.motion_allowed)

    async def test_fast_native_failure_still_requires_observed_near_obstacle_standstill(self):
        from test_t5_checked_retreat import scene
        m,g=self.base();result,calls=self.attach_nav(m)
        m.recovery_only_when_stuck=True;m.ready=True;m.stall_evidence={}
        m.stall_scene_stamp=-1.;m.stall_scene_result=None;m.nav_request=(.1,0.,0.);m.nav_request_stamp=10.
        data=scene([(1.4,.75)],pose=(1.,1.,0.));m.detour_scene=lambda:(data,'ready');m.escape_costmap=S(stamp=10.,at_map=lambda *args:0)
        clock=[10.];m.now=lambda:clock[0];g.request.pose.pose.position.x=2.
        async def tick(*args):
            clock[0]+=.1;m.escape_costmap.stamp=clock[0]
            if clock[0]>=10.5 and not result.done():result.set_result(S(status=5))
            await asyncio.sleep(0)
        m.sleep=tick
        self.assertFalse(await m.travel(g.request.pose,g,10.))
        self.assertTrue(m.confirmed_stall);self.assertGreaterEqual(clock[0],12.9)
        self.assertEqual(calls,[]);self.assertFalse(m.motion_allowed)

    async def test_recent_progress_is_not_reinterpreted_as_stall_after_native_failure(self):
        m,g=self.base();result,calls=self.attach_nav(m)
        m.recovery_only_when_stuck=True;m.stall_evidence={};ticks=[]
        def progressing(monitor,*args):monitor.last_progress=m.now();return False
        m.observe_confirmed_stall=progressing
        async def tick(*args):ticks.append(1);result.set_result(S(status=5));await asyncio.sleep(0)
        m.sleep=tick
        self.assertFalse(await m.travel(g.request.pose,g,10.))
        self.assertFalse(m.confirmed_stall);self.assertEqual(ticks,[1]);self.assertEqual(calls,[])

    async def test_partial_measured_reposition_returns_to_normal_navigation(self):
        m,g=self.base();m.recovery_only_when_stuck=True;m.confirmed_stall=True;m.stall_evidence={}
        position=[1.,1.,0.];m.pose=lambda *args:tuple(position)
        async def partial(*a):position[1]+=.03;return False
        m.recover_once=partial
        self.assertTrue(await m.recover(g,10.,g.request.pose));self.assertFalse(m.confirmed_stall)

    async def test_admitted_but_motionless_exit_preserves_stall_and_tries_again(self):
        m,g=self.base();m.recovery_only_when_stuck=True;m.confirmed_stall=True;m.stall_evidence={}
        self.advance_episode_clock(m);calls=[]
        async def failed_action(*args):calls.append(1);m.recovery_count+=1;return False
        m.recover_once=failed_action
        self.assertFalse(await m.recover(g,10.,g.request.pose))
        self.assertEqual(len(calls),m.recovery_limit)
        self.assertTrue(m.confirmed_stall);self.assertFalse(m.motion_allowed)

    async def test_shallow_receding_exit_precedes_extended_lateral_release(self):
        m,g=self.base();m.map=S();m.recovery_only_when_stuck=True;m.confirmed_stall=True
        m.egress_enabled=True;m.lateral_release_enabled=True;m.detour_action_started=False
        calls=[]
        async def nearest(*a):calls.append('nearest');return False
        async def egress(*a):calls.append('egress');return True
        async def lateral(*a):self.fail('Lateral release must not preempt a separating egress')
        m.recover_checked_retreat=nearest;m.recover_egress=egress;m.recover_lateral_release=lateral
        self.assertTrue(await m.recover_once(g,10.,g.request.pose))
        self.assertEqual(calls,['nearest','egress'])

    async def test_disappeared_near_obstacle_returns_control_without_a_random_step(self):
        from test_t5_checked_retreat import scene
        m,g=self.base();m.recovery_only_when_stuck=True;m.confirmed_stall=True;m.stall_evidence={}
        m.checked_retreat_enabled=True;m.detour_scene=lambda:(scene(),'ready');m.escape_costmap=S(stamp=10.)
        async def no_step(*args):return False
        m.recover_once=no_step
        self.assertTrue(await m.recover(g,10.,g.request.pose))
        self.assertFalse(m.confirmed_stall);self.assertEqual(m.recovery_count,0)

    async def test_unlimited_wait_keeps_attempts_until_fresh_data(self):
        m,g=self.base();m.recovery_limit=0;m.recovery_total_limit=0;m.egress_enabled=True;m.map=S()
        m.last_travel_reason='obstacle_blocked';clock=self.advance_episode_clock(m)
        m.recovery_inputs_problem=lambda:'scan_missing' if clock[0]<22. else None
        async def success(*a):return True
        m.recover_once=success
        self.assertTrue(await m.recover(g,10.,g.request.pose))
        self.assertEqual(m.recovery_episode_attempts,1);self.assertGreaterEqual(clock[0],22.)

    async def test_retreat_resumes_same_intermediate_target(self):
        m,g=self.base();calls=[];m.last_travel_reason='obstacle_blocked'
        async def travel(target,*a,**k):calls.append(target);return len(calls)==2
        async def recover(*a):return True
        m.travel=travel;m.recover=recover;target=g.request.pose
        self.assertTrue(await m.travel_with_retreat(target,g,10.,100.))
        self.assertEqual(calls,[target,target])

    async def test_frontier_stops_repeating_same_target_after_three_ineffective_returns(self):
        m,g=self.base();m.last_travel_reason='obstacle_blocked';calls=[];repairs=[]
        async def blocked(*a,**k):calls.append(k['max_duration']);return False
        async def repaired(*a):repairs.append(1);return True
        m.travel=blocked;m.recover=repaired
        self.assertFalse(await m.travel_with_retreat(g.request.pose,g,10.,100.))
        self.assertEqual(len(repairs),3);self.assertEqual(len(calls),4)
        self.assertEqual(m.last_travel_reason,'frontier_recovery_budget_exhausted')
        self.assertEqual(m.recovery_deadline,float('inf'))

    async def test_frontier_recovery_and_travel_share_one_time_budget(self):
        m,g=self.base();m.last_travel_reason='obstacle_blocked';clock=[10.];budgets=[]
        m.now=lambda:clock[0]
        async def blocked(*a,**k):budgets.append(k['max_duration']);clock[0]+=2.;return False
        async def repaired(*a):clock[0]+=3.;return True
        m.travel=blocked;m.recover=repaired
        self.assertFalse(await m.travel_with_retreat(g.request.pose,g,10.,6.))
        self.assertEqual(budgets,[6.,1.])
        self.assertEqual(m.last_travel_reason,'frontier_recovery_budget_exhausted')

    async def test_frontier_deadline_also_bounds_unlimited_recovery_input_wait(self):
        m,g=self.base();m.recovery_limit=0;m.egress_enabled=True;m.map=S()
        m.last_travel_reason='obstacle_blocked';clock=self.advance_episode_clock(m)
        m.recovery_deadline=10.5;m.recovery_inputs_problem=lambda:'scan_missing'
        self.assertFalse(await m.recover(g,10.,g.request.pose))
        self.assertLess(clock[0],11.);self.assertEqual(m.recovery_episode_attempts,0)

    async def test_frontier_attempt_ceiling_stops_admission_failures_without_motion(self):
        m,g=self.base();m.recovery_only_when_stuck=True;m.confirmed_stall=True;m.stall_evidence={}
        m.recovery_limit=0;m.recovery_total_limit=0;m.last_travel_reason='confirmed_navigation_stall'
        self.advance_episode_clock(m);tries=[]
        async def blocked(*a,**k):return False
        async def refused(*a):tries.append(1);return False
        m.travel=blocked;m.recover_once=refused
        self.assertFalse(await m.travel_with_retreat(g.request.pose,g,10.,100.))
        self.assertEqual(len(tries),8)
        self.assertEqual(m.last_travel_reason,'frontier_recovery_budget_exhausted')
        self.assertEqual(m.recovery_attempt_ceiling,float('inf'))
        self.assertEqual(m.recovery_count,0)

    def unchecked_mission_fixture(self):
        m,g=self.base();m.unchecked_reverse_on_stall=True;m.confirmed_stall=True
        m.egress_id=None;m.egress_sequence=0;m.egress_cancel_sequence=None;m.egress_status=None
        clock=[10.];m.now=lambda:clock[0];requests=[];begin=[None]
        def send(msg):
            req=json.loads(msg.data);requests.append(req)
            if begin[0] is None and req['active']:begin[0]=clock[0]
            done=begin[0] is not None and clock[0]-begin[0]>=2.-1e-9
            m.on_egress_status(S(data=json.dumps({'lease_id':req['lease_id'],'request_seq':req['sequence'],
                'stamp_sim_s':clock[0],'accepted':req['active'] and not done,
                'reason':'unchecked_reverse_duration_reached' if done else 'unchecked_reverse_active',
                'terminal':not req['active'] or done,'stopped':not req['active'] or done})))
        m.egress_request_pub=S(publish=send)
        async def tick(*a):clock[0]+=.05;await asyncio.sleep(0)
        m.sleep=tick
        return m,g,clock,requests

    async def test_requested_unchecked_reverse_runs_two_seconds_and_acknowledges_stop(self):
        m,g,clock,requests=self.unchecked_mission_fixture()
        self.assertTrue(await m.run_unchecked_reverse(g,10.))
        self.assertGreaterEqual(clock[0]-10.,2.)
        self.assertLessEqual(clock[0]-10.,2.1)  # STOP is followed by the acknowledgement tick.
        self.assertTrue(all(r.get('unchecked_reverse') is True for r in requests))
        self.assertFalse(requests[-1]['active']);self.assertFalse(m.late_request_pending)
        self.assertFalse(m.motion_allowed);self.assertFalse(m.confirmed_stall)
        self.assertEqual(m.recovery_count,1)

    async def test_unchecked_reverse_cancellation_stops_before_two_seconds(self):
        m,g,clock,requests=self.unchecked_mission_fixture();tick=m.sleep
        async def canceled(*a):await tick(*a);g.is_cancel_requested=True
        m.sleep=canceled
        self.assertFalse(await m.run_unchecked_reverse(g,10.))
        self.assertLess(clock[0]-10.,.2);self.assertFalse(requests[-1]['active'])
        self.assertFalse(m.motion_allowed);self.assertFalse(m.late_request_pending)

    async def test_unchecked_reverse_reselects_waypoint_instead_of_resuming_old_target(self):
        m,g,clock,requests=self.unchecked_mission_fixture();calls=[]
        async def blocked(*a,**k):calls.append(1);return False
        m.travel=blocked
        self.assertFalse(await m.travel_with_retreat(g.request.pose,g,10.,100.))
        self.assertEqual(len(calls),1)
        self.assertEqual(m.last_travel_reason,'frontier_reselect_after_unchecked_reverse')
        self.assertFalse(m.motion_allowed)

    async def test_unchecked_reverse_requires_confirmed_stall(self):
        m,g,clock,requests=self.unchecked_mission_fixture();m.confirmed_stall=False
        self.assertFalse(await m.run_unchecked_reverse(g,10.))
        self.assertEqual(requests,[])

    def pre_reverse_fixture(self):
        from test_t5_checked_retreat import scene
        m,g,clock,requests=self.unchecked_mission_fixture()
        m.egress_enabled=True;m.lateral_release_enabled=True
        m.detour_scene=lambda:(scene([(2.363,2.205),(2.372,2.223)]),'ready')
        m.pose=lambda *a:(2.,2.,0.)
        return m,g,clock,requests

    async def test_measured_lateral_release_precedes_blind_reverse_and_resumes_same_target(self):
        m,g,clock,requests=self.pre_reverse_fixture();calls=[]
        async def travel(target,*a,**k):
            calls.append(('travel',target));return len(calls)>1
        async def lateral(*a):
            calls.append(('lateral',None));self.assertEqual(m.lateral_release_limit_m,.10)
            m.lateral_release_started=True;m.pose=lambda *a:(2.,1.925,0.);return True
        async def forbidden(*a):self.fail('Reverse must not replace a successful separation')
        m.travel=travel;m.recover_lateral_release=lateral;m.run_unchecked_reverse=forbidden
        self.assertTrue(await m.travel_with_retreat(g.request.pose,g,10.,100.))
        self.assertEqual([x[0] for x in calls],['travel','lateral','travel'])
        self.assertIs(calls[0][1],calls[2][1]);self.assertFalse(m.confirmed_stall)
        self.assertEqual(m.recovery_audit[0]['stage'],'pre_reverse_lateral_separation')

    async def test_refused_separation_keeps_requested_reverse_fallback_and_audit(self):
        m,g,clock,requests=self.pre_reverse_fixture();calls=[]
        async def blocked(*a,**k):return False
        async def lateral(*a):calls.append('lateral');m.lateral_release_started=False;return False
        m.travel=blocked;m.recover_lateral_release=lateral
        self.assertFalse(await m.travel_with_retreat(g.request.pose,g,10.,100.))
        self.assertEqual(calls,['lateral']);self.assertTrue(requests)
        self.assertEqual(m.last_travel_reason,'frontier_reselect_after_unchecked_reverse')
        self.assertEqual([x['stage'] for x in m.recovery_audit],['pre_reverse_lateral_separation','unchecked_reverse'])

    async def test_release_success_without_odometry_motion_does_not_resume(self):
        m,g,clock,requests=self.pre_reverse_fixture()
        async def lateral(*a):m.lateral_release_started=True;return True
        m.recover_lateral_release=lateral
        self.assertFalse(await m.try_separation_before_reverse(g,10.,g.request.pose))
        self.assertTrue(m.confirmed_stall)
        self.assertFalse(m.pre_reverse_audit['success'])

    async def test_no_sensor_overlap_does_not_create_arbitrary_side_step(self):
        from test_t5_checked_retreat import scene
        m,g,clock,requests=self.pre_reverse_fixture();m.detour_scene=lambda:(scene(),'ready')
        async def forbidden(*a):self.fail('No lateral move without actual overlapping returns')
        m.recover_lateral_release=forbidden
        self.assertFalse(await m.try_separation_before_reverse(g,10.,g.request.pose))
        self.assertEqual(m.recovery_episode_attempts,0)

    async def test_final_navigation_also_tries_measured_separation_first(self):
        m,g,clock,requests=self.pre_reverse_fixture();m.recovery_only_when_stuck=True
        async def lateral(*a):
            m.lateral_release_started=True;m.pose=lambda *a:(2.,1.95,0.);return True
        async def forbidden(*a):self.fail('No blind reverse after a completed separation')
        m.recover_lateral_release=lateral;m.run_unchecked_reverse=forbidden
        self.assertTrue(await m.recover(g,10.,g.request.pose))

    async def test_separation_cannot_push_reverse_past_shared_waypoint_deadline(self):
        m,g,clock,requests=self.pre_reverse_fixture()
        async def blocked(*a,**k):return False
        async def lateral(*a):clock[0]+=2.;m.lateral_release_started=False;return False
        m.travel=blocked;m.recover_lateral_release=lateral
        self.assertFalse(await m.travel_with_retreat(g.request.pose,g,10.,1.))
        self.assertEqual(requests,[])
        self.assertEqual(m.last_travel_reason,'frontier_recovery_budget_exhausted')

    async def test_retreat_policy_prefers_translation_over_corner_forward(self):
        m,g=self.base();m.map=S();m.retreat_on_stall=True;m.last_travel_reason='obstacle_blocked'
        calls=[]
        async def retreat(*a):calls.append('retreat');return True
        m.recover_translation=retreat
        self.assertTrue(await m.recover_once(g,10.,g.request.pose))
        self.assertEqual(calls,['retreat'])

    async def test_episode_really_attempts_twenty_and_not_three(self):
        m,g=self.base();m.recovery_limit=20;m.recovery_total_limit=0
        m.last_travel_reason='no_odometry_progress';calls=[];self.advance_episode_clock(m)
        async def fail(*args):calls.append(m.recovery_episode_attempts);m.recovery_tried.add('left');return False
        m.recover_once=fail
        self.assertFalse(await m.recover(g,10.,g.request.pose))
        self.assertEqual(calls,list(range(1,21)));self.assertEqual(m.recovery_episode_attempts,20)
        self.assertFalse(m.motion_allowed)

    async def test_successful_manoeuvre_does_not_renew_its_own_episode(self):
        m,g=self.base();m.recovery_limit=20;m.recovery_total_limit=0
        m.last_travel_reason='no_odometry_progress';m.pose=lambda *args:(3.,1.,0.)
        async def success(*args):return True
        m.recover_once=success
        self.assertTrue(await m.recover(g,10.,g.request.pose))
        self.assertEqual(m.recovery_episode_attempts,1)
        m.observe_normal_progress((3.,1.,0.));self.assertEqual(m.recovery_episode_attempts,1)
        m.observe_normal_progress((3.24,1.,0.));self.assertEqual(m.recovery_episode_attempts,1)
        m.observe_normal_progress((3.26,1.,0.));self.assertEqual(m.recovery_episode_attempts,0)

    async def test_episode_stops_on_cancel_and_uncertain_action_ownership(self):
        for pending in (False,True):
            m,g=self.base();m.recovery_limit=20;m.recovery_total_limit=0
            m.last_travel_reason='no_odometry_progress';calls=[]
            async def fail(*args):
                calls.append(1)
                if pending:m.late_request_pending=True
                else:g.is_cancel_requested=True
                return False
            m.recover_once=fail
            self.assertFalse(await m.recover(g,10.,g.request.pose))
            self.assertEqual(calls,[1]);self.assertFalse(m.motion_allowed)

    async def test_total_zero_is_unlimited_but_explicit_total_cap_is_honoured(self):
        m,g=self.base();m.recovery_limit=20;m.recovery_total_limit=0;m.recovery_count=100
        m.last_travel_reason='no_odometry_progress';calls=[]
        async def success(*args):calls.append(1);return True
        m.recover_once=success
        self.assertTrue(await m.recover(g,10.,g.request.pose));self.assertEqual(calls,[1])
        m.recovery_total_limit=100
        self.assertFalse(await m.recover(g,10.,g.request.pose));self.assertEqual(calls,[1])

    async def test_episode_rechecks_previously_tried_directions_in_later_round(self):
        m,g=self.base();m.recovery_limit=6;m.recovery_total_limit=0
        m.last_travel_reason='no_odometry_progress';observed=[];self.advance_episode_clock(m)
        async def fail(*args):observed.append(set(m.recovery_tried));m.recovery_tried.add('left');return False
        m.recover_once=fail
        await m.recover(g,10.,g.request.pose)
        self.assertEqual(observed[0],set());self.assertIn('left',observed[1]);self.assertEqual(observed[5],set())

    async def test_three_final_failures_do_not_preempt_twenty_recovery_checks(self):
        m,g=self.base();m.recovery_limit=20;m.recovery_total_limit=0;m.budget=0.
        m.map=S();m.last_travel_reason='no_odometry_progress';calls=[];self.advance_episode_clock(m)
        async def reachable(*args):return True
        async def failed_travel(*args,**kw):m.last_travel_reason='no_odometry_progress';return False
        async def failed_recovery(*args):calls.append(1);return False
        m.reachable_goal=reachable;m.travel=failed_travel;m.recover_once=failed_recovery
        await m.execute(g)
        self.assertEqual(len(calls),20);self.assertEqual(self.states,['aborted'])

    def forward_fixture(self):
        from go1_navigation.recovery_geometry import LaserView
        m,g=self.corner_fixture();m.pending_corner=None;m.corner_enabled=False
        m.forward_enabled=True;m.forward_action_started=False
        m.forward_distance=.2;m.forward_speed=.1;m.forward_duration=3.
        clock=[10.];position=[2.];m.now=lambda:clock[0];m.pose=lambda *args:(position[0],2.,0.)
        m.escape_scan=LaserView(10.,(2.,2.),0.,-math.pi,2*math.pi/720,.05,10.,np.full(720,np.inf))
        m.use_depth_obstacles=True
        m.escape_depth=np.zeros((0,3));m.escape_depth_stamp=m.escape_imu_stamp=10.;m.escape_upright=True
        m.camera_depth_fraction={'/camera':.5,'/camera_chin':.5};m.escape_map_key=None;m.escape_map_grid=None
        messages=[];m.clearance_pub=S(publish=lambda msg:messages.append(msg.data))
        target=Pose();target.pose.position.x=3.;target.pose.position.y=2.
        path=S(header=S(frame_id='map'),poses=[])
        for x in np.linspace(2.,3.,21):
            p=Pose();p.pose.position.x=x;p.pose.position.y=2.;path.poses.append(p)
        m.corner_path=path;m.corner_path_stamp=10.
        result=asyncio.get_running_loop().create_future();events=[]
        def cancel():
            events.append('cancel')
            if not result.done():result.set_result(S(status=5))
        sent=asyncio.get_running_loop().create_future()
        def send(req):
            events.append(('drive',req.target.x,req.speed));sent.set_result(S(accepted=True,get_result_async=lambda:result,cancel_goal_async=cancel));return sent
        m.drive=S(server_is_ready=lambda:True,send_goal_async=send)
        async def tick(*args):
            clock[0]+=.05;position[0]+=.005
            m.map_stamp=clock[0];m.escape_scan.stamp=clock[0]
            m.escape_depth_stamp=m.escape_imu_stamp=clock[0]
            m.camera_stamps={name:clock[0] for name in m.camera_stamps}
            await asyncio.sleep(0)
        m.sleep=tick
        return m,g,target,clock,position,result,events,messages

    async def test_forward_recovery_moves_along_path_with_bounded_owned_action(self):
        m,g,target,clock,position,result,events,messages=self.forward_fixture()
        self.assertTrue(await m.recover_forward(g,10.,target))
        self.assertEqual(events[0],('drive',.2,.1));self.assertIn('cancel',events)
        self.assertLessEqual(position[0]-2.,.23);self.assertFalse(m.motion_allowed)
        self.assertEqual(m.recovery_count,1);self.assertIn('"clear": false',messages[-1])

    async def test_new_live_obstacle_aborts_forward_recovery(self):
        m,g,target,clock,position,result,events,messages=self.forward_fixture();old=m.sleep
        async def obstacle(*args):
            await old(*args)
            if position[0]>2.025:m.escape_depth=np.array([[position[0]+.5,2.,.2]])
        m.sleep=obstacle
        self.assertFalse(await m.recover_forward(g,10.,target))
        self.assertIn('cancel',events);self.assertFalse(m.motion_allowed)
        self.assertLess(position[0]-2.,.05)

    async def test_unknown_map_or_invalid_front_depth_refuses_forward_action(self):
        for kind in ('unknown','invalid_depth','stale_scan','tilt'):
            m,g,target,clock,position,result,events,messages=self.forward_fixture()
            if kind=='unknown':m.map.data=[-1]*len(m.map.data)
            elif kind=='invalid_depth':m.camera_depth_fraction={'/camera':0.,'/camera_chin':0.}
            elif kind=='stale_scan':m.escape_scan.stamp=8.
            else:m.escape_upright=False
            self.assertFalse(await m.recover_forward(g,10.,target));self.assertEqual(events,[])
            self.assertFalse(m.forward_action_started)

    async def test_lidar_forward_recovery_needs_no_front_rear_or_side_depth(self):
        m,g,target,clock,position,result,events,messages=self.forward_fixture()
        m.use_depth_obstacles=False;m.camera_stamps={};m.camera_depth_fraction={}
        m.escape_depth=None;m.escape_depth_stamp=-1.
        self.assertTrue(await m.recover_forward(g,10.,target))
        self.assertEqual(m.recovery_count,1)

    async def test_new_lidar_hit_aborts_lidar_only_forward_recovery(self):
        m,g,target,clock,position,result,events,messages=self.forward_fixture()
        m.use_depth_obstacles=False;m.escape_depth=None;old=m.sleep
        async def obstacle(*args):
            await old(*args)
            if position[0]>2.025:m.escape_scan.ranges[360]=position[0]-2.+.5
        m.sleep=obstacle
        self.assertFalse(await m.recover_forward(g,10.,target))
        self.assertIn('cancel',events);self.assertLess(position[0]-2.,.05)

    def test_lidar_recovery_input_health_ignores_depth_but_requires_scan_and_imu(self):
        from go1_navigation.recovery_geometry import LaserView
        m,g=self.base();m.use_depth_obstacles=False;m.escape_depth=None;m.escape_depth_stamp=-1.
        m.escape_scan=LaserView(10.,(2.,2.),0.,-math.pi,2*math.pi/720,.1,10.,np.full(720,2.))
        m.escape_upright=True;m.escape_imu_stamp=10.
        self.assertIsNone(m.recovery_inputs_problem())
        m.escape_scan.stamp=8.
        self.assertEqual(m.recovery_inputs_problem(),'scan_not_fresh')
        m.escape_scan.stamp=10.;m.escape_imu_stamp=8.
        self.assertEqual(m.recovery_inputs_problem(),'imu_not_level_or_fresh')

    async def test_forward_recovery_rejects_cancel_and_late_acceptance_without_overlap(self):
        m,g,target,clock,position,result,events,messages=self.forward_fixture()
        async def timeout(*args):return None
        m.wait=timeout
        self.assertFalse(await m.recover_forward(g,10.,target))
        self.assertTrue(m.late_request_pending);self.assertTrue(m.forward_action_started)
        await asyncio.sleep(0)
        self.assertIn('cancel',events);self.assertFalse(m.motion_allowed)

    async def test_native_forward_abort_cannot_be_reported_as_success(self):
        m,g,target,clock,position,result,events,messages=self.forward_fixture();old=m.sleep
        async def aborted(*args):
            await old(*args)
            if position[0]>2.045:result.set_result(S(status=6))
        m.sleep=aborted
        self.assertFalse(await m.recover_forward(g,10.,target));self.assertFalse(m.motion_allowed)

    async def test_no_frontier_branch_can_use_twenty_successful_recovery_attempts(self):
        m,g=self.base();m.map=S();m.recovery_limit=20;m.recovery_total_limit=0
        m.last_travel_reason='no_odometry_progress';calls=[];clock=self.advance_episode_clock(m)
        old=m.sleep
        async def tick(*args):await old(*args);m.map_generation+=1
        m.sleep=tick
        async def unreachable(*args):return False
        async def success(*args):calls.append(1);return True
        m.reachable_goal=unreachable;m.recover_once=success
        with patch.object(self.module,'FrontierMap',lambda *_:S(candidates=lambda *a:[])):
            await m.execute(g)
        self.assertEqual(len(calls),20);self.assertEqual(self.states,['aborted'])

    def test_ordinary_progress_also_resets_prior_final_failures(self):
        m,g=self.base();m.final_navigation_failures=2
        m.observe_normal_progress((1.3,1.,0.))
        self.assertEqual(m.final_navigation_failures,0)

    async def test_forward_partial_progress_stops_at_three_sim_seconds(self):
        m,g,target,clock,position,result,events,messages=self.forward_fixture();old=m.sleep
        async def slow(*args):await old(*args);position[0]-=.003
        m.sleep=slow;states=[];m.report=lambda state,**values:states.append((state,values))
        self.assertTrue(await m.recover_forward(g,10.,target))
        self.assertLessEqual(clock[0]-10.,3.051);self.assertLess(position[0]-2.,.15)
        self.assertEqual(states[-1][1]['reason'],'time_limit');self.assertTrue(states[-1][1]['partial'])
        self.assertIn('cancel',events);self.assertFalse(m.motion_allowed)

    async def test_forward_no_actual_progress_stops_without_spending_full_lease(self):
        m,g,target,clock,position,result,events,messages=self.forward_fixture();old=m.sleep
        async def stationary(*args):await old(*args);position[0]=2.
        m.sleep=stationary
        self.assertFalse(await m.recover_forward(g,10.,target))
        self.assertLess(clock[0]-10.,2.);self.assertIn('cancel',events)


    def coupled_fixture(self):
        m,g=self.corner_fixture();m.pose_validation=True;m.coupled_corner_enabled=True
        m.corner_radius=1.;m.corner_duration=20.;m.adaptive_clearance=True
        m.route_cache_key=None;m.route_map=None;m.route_collision=None;m.active_route_target=g.request.pose
        m.selected_path=None;m.plan_cache={};m.rejected_poses={};m.active_route=None
        points=[(2.,2.,0.),(2.2,2.,0.),(2.3,2.1,.8),(2.3,2.3,1.57),(2.3,2.6,1.57)]
        path=S(header=S(frame_id='map'),poses=[m.make_pose(p[:2],p[2]) for p in points])
        m.active_route=path;m.path_matches=lambda *a:True;m.corner_path=path
        m.publish_clearance=lambda *a,**k:None
        cm=self.module.CoupledCorner.recover_corner.__globals__
        return m,g,cm

    async def test_coupled_corner_owns_one_follow_path_and_checks_final_pose(self):
        for reaches_pose in (False,True):
            m,g,cm=self.coupled_fixture();sent=[]
            def send(req):
                sent.append(req);terminal=asyncio.get_running_loop().create_future()
                def result():
                    if reaches_pose:
                        p=req.path.poses[-1];m.pose=lambda *a:(p.pose.position.x,p.pose.position.y,math.pi/2)
                    terminal.set_result(S(status=4));return terminal
                f=asyncio.get_running_loop().create_future()
                f.set_result(S(accepted=True,get_result_async=result));return f
            m.follow=S(server_is_ready=lambda:True,send_goal_async=send)
            with patch.dict(cm,Path=lambda:S(header=S(),poses=[])):
                self.assertEqual(await m.recover_corner(g,10.,g.request.pose),reaches_pose)
            self.assertEqual(sent[0].controller_id,'CornerFollowPath')
            self.assertEqual(sent[0].goal_checker_id,'corner_goal_checker')
            self.assertEqual(len(sent),1);self.assertFalse(m.motion_allowed)

    async def test_coupled_corner_cancellation_drains_before_returning(self):
        m,g,cm=self.coupled_fixture();terminal=asyncio.get_running_loop().create_future();calls=[]
        def get_result():g.is_cancel_requested=True;return terminal
        def cancel():calls.append('cancel');terminal.set_result(S(status=5))
        sent=asyncio.get_running_loop().create_future()
        sent.set_result(S(accepted=True,get_result_async=get_result,cancel_goal_async=cancel))
        m.follow=S(server_is_ready=lambda:True,send_goal_async=lambda _:sent)
        with patch.dict(cm,Path=lambda:S(header=S(),poses=[])):
            self.assertFalse(await m.recover_corner(g,10.,g.request.pose))
        self.assertEqual(calls,['cancel']);self.assertTrue(terminal.done());self.assertFalse(m.motion_allowed)

    async def test_coupled_corner_live_obstacle_cancels_action(self):
        m,g,cm=self.coupled_fixture();terminal=asyncio.get_running_loop().create_future();calls=[]
        def get_result():
            a=np.asarray(m.map.data).reshape(100,100);a[40,40]=100
            m.map.data=a.ravel().tolist();m.map_generation+=1
            return terminal
        def cancel():calls.append('cancel');terminal.set_result(S(status=5))
        sent=asyncio.get_running_loop().create_future()
        sent.set_result(S(accepted=True,get_result_async=get_result,cancel_goal_async=cancel))
        m.follow=S(server_is_ready=lambda:True,send_goal_async=lambda _:sent)
        with patch.dict(cm,Path=lambda:S(header=S(),poses=[])):
            self.assertFalse(await m.recover_corner(g,10.,g.request.pose))
        self.assertEqual(calls,['cancel']);self.assertFalse(m.motion_allowed)

    async def test_frontier_preflight_tries_feasible_heading_instead_of_current_yaw(self):
        m,g,cm=self.coupled_fixture();m.plan_checks=4;m.pose_selection_failures=0;m.pose_failure_generation=None
        m.make_pose=self.module.Mission.make_pose.__get__(m)
        calls=[]
        async def compute(target,goal):
            from go1_navigation.geometry import yaw
            calls.append(yaw(target.pose.orientation));return m.corner_path if len(calls)==2 else None
        m.compute_path=compute
        selected=await m.select_frontier_pose([{'xy':(2.5,2.),'yaw':1.57}],(2.,2.,-.4),g)
        self.assertIsNotNone(selected);self.assertAlmostEqual(calls[0],1.57)
        self.assertAlmostEqual(calls[1],0.);self.assertEqual(selected['selected_yaw'],0.)

    async def test_coupled_corner_takes_priority_over_forward_escape(self):
        m,g=self.base();m.corner_enabled=True;m.forward_enabled=True
        m.last_travel_reason='corner_manoeuvre_required';m.map=S();calls=[]
        async def corner(*a):calls.append('corner');return True
        async def forward(*a):calls.append('forward');return True
        m.recover_corner=corner;m.recover_forward=forward
        self.assertTrue(await m.recover_once(g,10.,g.request.pose));self.assertEqual(calls,['corner'])


    async def test_pose_preflight_cannot_accept_yaw_that_faces_away_from_unknown(self):
        from go1_navigation.frontier_ranking import FrontierRanking
        from go1_navigation.frontiers import FrontierMap
        from test_t5_frontiers import message
        m,g,cm=self.coupled_fixture()
        a=np.full((60,60),100,dtype=int);a[10:50,10:40]=0;a[10:50,40:]=-1
        m.map=message(a);m.route_cache_key=None;m.plan_checks=4
        m.pose_selection_failures=0;m.pose_failure_generation=None;m.frontier_ranking=FrontierRanking()
        g.request.pose.pose.position.x=6.;g.request.pose.pose.position.y=3.
        item=m.frontier_ranking.assess(FrontierMap(m.map,.2),
             {'xy':(3.5,3.),'yaw':0.,'frontier':(3.95,3.),'distance':.5},(3.,3.),(6.,3.))
        calls=[]
        async def compute(target,goal):
            from go1_navigation.geometry import yaw
            angle=yaw(target.pose.orientation);calls.append(angle)
            return m.corner_path if abs(angle)>2. else None
        m.compute_path=compute
        selected=await m.select_frontier_pose([item],(3.,3.,math.pi),g)
        self.assertIsNone(selected);self.assertTrue(calls)
        self.assertTrue(all(abs(angle)<1e-6 for angle in calls))


    def balanced_fixture(self):
        from go1_navigation.frontier_ranking import FrontierRanking
        m,g,cm=self.coupled_fixture();m.balanced=True;m.frontier_ranking=FrontierRanking(strict=False)
        m.frontier_arrival=.15;m.active_route=None;m.active_route_target=g.request.pose
        return m,g

    def alignment_fixture(self):
        from test_t5_checked_retreat import scene
        m,g=self.balanced_fixture();clock=[10.];pose=[(2.,2.,0.)];requests=[];cancels=[]
        m.now=lambda:clock[0];m.pose=lambda *a:pose[0];m.detour_scene=lambda:(scene(),'ready')
        m.clearance_pub=S(publish=lambda msg:None);m.path_alignment_status={}
        m.publish_clearance=self.module.Mission.publish_clearance.__get__(m)
        result=asyncio.get_running_loop().create_future()
        def cancel():cancels.append(1);result.set_result(S(status=5))
        handle=S(accepted=True,get_result_async=lambda:result,cancel_goal_async=cancel)
        sent=asyncio.get_running_loop().create_future();sent.set_result(handle)
        m.spin=S(server_is_ready=lambda:True,send_goal_async=lambda req:(requests.append(req) or sent))
        plan={'start':pose[0],'end':(2.,2.,.3),'heading':.3,'delta':.3}
        return m,g,clock,pose,requests,result,cancels,plan

    async def test_path_alignment_executes_measured_native_spin_and_returns_idle(self):
        m,g,clock,pose,requests,result,cancels,plan=self.alignment_fixture();proofs=[]
        m.clearance_pub=S(publish=lambda msg:proofs.append(json.loads(msg.data)))
        async def step(*a):
            clock[0]+=.05;pose[0]=(2.,2.,min(.3,pose[0][2]+.05))
            if pose[0][2]>=.3:result.set_result(S(status=4))
            await asyncio.sleep(0)
        m.sleep=step
        self.assertTrue(await m.run_path_alignment(plan,g,10.,30.))
        self.assertLessEqual(abs(requests[0].target_yaw),math.radians(20))
        self.assertTrue(any(x['clear'] and x['mode']=='path_alignment' for x in proofs))
        self.assertFalse(proofs[-1]['clear']);self.assertEqual(m.motion_mode,'idle');self.assertEqual(cancels,[])

    async def test_path_alignment_stops_when_new_hit_enters_rotation_sweep(self):
        from test_t5_checked_retreat import scene
        m,g,clock,pose,requests,result,cancels,plan=self.alignment_fixture();reads=[0]
        def live():reads[0]+=1;return scene([(2.,2.)] if reads[0]>1 else []),'ready'
        m.detour_scene=live
        self.assertFalse(await m.run_path_alignment(plan,g,10.,30.))
        self.assertEqual(cancels,[1]);self.assertFalse(m.motion_allowed)
        self.assertEqual(m.last_travel_reason,'rotation_sweep_blocked')

    async def test_path_alignment_refuses_existing_block_before_sending_spin(self):
        from test_t5_checked_retreat import scene
        m,g,clock,pose,requests,result,cancels,plan=self.alignment_fixture()
        m.detour_scene=lambda:(scene([(2.,2.)]),'ready')
        self.assertFalse(await m.run_path_alignment(plan,g,10.,30.));self.assertEqual(requests,[])

    async def test_spin_success_without_measured_yaw_is_not_alignment_success(self):
        m,g,clock,pose,requests,result,cancels,plan=self.alignment_fixture()
        result.set_result(S(status=4))
        self.assertFalse(await m.run_path_alignment(plan,g,10.,30.))
        self.assertEqual(m.last_travel_reason,'alignment_result_not_measured')

    async def test_after_reverse_alignment_uses_new_selected_target_before_navigation(self):
        m,g=self.balanced_fixture();m.narrow_enabled=True;m.post_reverse_alignment_pending=True;calls=[]
        new=m.make_pose((3.,2.),0.)
        def plan(target):calls.append(('plan',target));return {'delta':.2}
        async def turn(*a):calls.append(('turn',None));return True
        async def normal(target,*a):calls.append(('normal',target));m.last_travel_reason='nav_succeeded';return True
        m.plan_path_alignment=plan;m.run_path_alignment=turn;m.travel_normal=normal
        self.assertTrue(await m.travel(new,g,10.,20.))
        self.assertEqual([x[0] for x in calls],['plan','turn','normal'])
        self.assertIs(calls[0][1],new);self.assertIs(calls[2][1],new)
        self.assertFalse(m.post_reverse_alignment_pending)

    async def test_alignment_cancellation_never_starts_following_navigation(self):
        for failure in ('canceled','mission_timeout','leg_timeout','clock_reset'):
            with self.subTest(failure=failure):
                m,g=self.balanced_fixture();m.narrow_enabled=True;m.post_reverse_alignment_pending=True
                m.plan_path_alignment=lambda *a:{'delta':.2}
                async def turn(*a):
                    if failure=='canceled':g.is_cancel_requested=True
                    m.last_travel_reason=failure;return False
                async def forbidden(*a):self.fail('Terminal alignment cannot hand off to motion')
                m.run_path_alignment=turn;m.travel_normal=forbidden
                self.assertFalse(await m.travel(g.request.pose,g,10.,20.))

    async def test_balanced_preflight_keeps_discovered_low_information_frontier(self):
        from go1_navigation.frontiers import FrontierMap
        from go1_navigation.frontier_ranking import FrontierRanking
        from test_t5_frontiers import message
        m,g=self.balanced_fixture()
        a=np.full((60,60),100);a[10:50,10:40]=0;a[10:50,40:]=-1
        grid=FrontierMap(message(a),.2)
        m.route_geometry=lambda:(grid,S(pose_clear=lambda pose:True))
        m.frontier_ranking=FrontierRanking(strict=False,reject_low_information=True,min_new_boundary=.5)
        m.frontier_ranking.visible_unknown=lambda *a:{(30,40)}
        item={'xy':(3.5,3.),'yaw':0.,'frontier':(3.95,3.),'distance':.5,'information_preference_only':True}
        selected=await m.select_frontier_pose([item],(3.,3.,0.),g)
        self.assertIsNotNone(selected);self.assertTrue(selected['low_information'])
        self.assertTrue(m.frontier_ranking.reject_low_information)

    async def test_balanced_preflight_information_flag_cannot_open_a_blocked_view(self):
        from go1_navigation.frontiers import FrontierMap
        from go1_navigation.frontier_ranking import FrontierRanking
        from test_t5_frontiers import message
        m,g=self.balanced_fixture()
        m.pose_failure_generation=None;m.pose_selection_failures=0
        a=np.full((60,60),100);a[10:50,10:40]=0;a[10:50,40:]=-1;a[10:50,37]=100
        grid=FrontierMap(message(a),.1)
        m.route_geometry=lambda:(grid,S(pose_clear=lambda pose:True))
        m.frontier_ranking=FrontierRanking(strict=False,reject_low_information=True)
        item={'xy':(3.5,3.),'yaw':0.,'frontier':(3.95,3.),'distance':.5,'information_preference_only':True}
        self.assertIsNone(await m.select_frontier_pose([item],(3.,3.,0.),g))

    async def test_lateral_episode_stops_after_short_measured_separation(self):
        from test_t5_checked_retreat import scene
        m,g=self.base();position=[2.,2.,0.];calls=[]
        m.recovery_only_when_stuck=True;m.confirmed_stall=True
        m.detour_scene=lambda:(scene([(2.30,2.245-.0360944498)],pose=tuple(position)),'ready')
        async def lease(goal,start,origin,delta,*args):
            calls.append(delta);position[1]+=delta[1];return True
        m.lateral_lease=lease
        self.assertTrue(await m.recover_lateral_release(g,10.,g.request.pose))
        self.assertTrue(all(d[0]==0. and -.100001<=d[1]<0 for d in calls))
        self.assertAlmostEqual(2.-position[1],.05)
        self.assertFalse(m.motion_allowed);self.assertFalse(m.lateral_release_active)

    async def test_lateral_episode_stops_when_new_wall_appears_after_first_segment(self):
        from test_t5_checked_retreat import scene
        m,g=self.base();position=[2.,2.,0.];calls=[]
        m.recovery_only_when_stuck=True;m.confirmed_stall=True
        def live():
            points=[(2.+.385-.036,2.)]
            if calls:points.append((2.,position[1]+math.copysign(.25,calls[0][1])))
            return scene(points,pose=tuple(position)),'ready'
        m.detour_scene=live
        async def lease(goal,start,origin,delta,*args):calls.append(delta);position[1]+=delta[1];return True
        m.lateral_lease=lease
        self.assertFalse(await m.recover_lateral_release(g,10.,g.request.pose))
        self.assertEqual(len(calls),1);self.assertFalse(m.motion_allowed)

    async def test_balanced_goal_probe_does_not_compete_with_bt_planner_action(self):
        m,g=self.balanced_fixture();m.planner=S(send_goal_async=lambda *a:self.fail('No competing planner goal'))
        g.request.pose.pose.position.x=3.;g.request.pose.pose.position.y=2.
        self.assertTrue(await m.reachable_goal(g.request.pose,g))
        g.request.pose.pose.position.x=20.
        self.assertFalse(await m.reachable_goal(g.request.pose,g))

    async def test_balanced_frontier_does_not_wait_for_strict_path_preflight(self):
        m,g=self.balanced_fixture();m.compute_path=lambda *a:self.fail('No required preflight action')
        selected=await m.select_frontier_pose([{'xy':(2.5,2.),'yaw':math.pi/2,'distance':.5}],(2.,2.,0.),g)
        self.assertIsNotNone(selected);self.assertAlmostEqual(selected['selected_yaw'],0.)
        self.assertEqual(selected['goal_precheck'],'endpoint_free')

    async def test_balanced_uncertain_frontier_is_deferred_to_native_safety_checks(self):
        m,g=self.balanced_fixture();grid,collision=m.route_geometry()
        m.route_geometry=lambda:(grid,S(pose_clear=lambda _:False))
        selected=await m.select_frontier_pose([{'xy':(2.5,2.),'yaw':0.,'distance':.5}],(2.,2.,0.),g)
        self.assertIsNotNone(selected);self.assertEqual(selected['goal_precheck'],'native_costmap')
        self.assertFalse(getattr(m,'motion_allowed',False))

    async def test_rear_clean_slam_pose_cannot_replace_front_native_candidate(self):
        m,g=self.balanced_fixture();grid,_=m.route_geometry()
        m.route_geometry=lambda:(grid,S(pose_clear=lambda p:p[0]<2.))
        selected=await m.select_frontier_pose([
            {'xy':(2.5,2.),'yaw':0.,'distance':.5,'departure_tier':0},
            {'xy':(1.5,2.),'yaw':math.pi,'distance':.5,'departure_tier':2}],(2.,2.,0.),g)
        self.assertGreater(selected['xy'][0],2.)
        self.assertEqual(selected['goal_precheck'],'native_costmap')

    async def test_rear_is_still_available_if_no_front_candidate_exists(self):
        m,g=self.balanced_fixture()
        selected=await m.select_frontier_pose([
            {'xy':(1.5,2.),'yaw':math.pi,'distance':.5,'departure_tier':2}],(2.,2.,0.),g)
        self.assertIsNotNone(selected);self.assertLess(selected['xy'][0],2.)

    def test_balanced_waypoint_arrival_does_not_require_terminal_yaw(self):
        m,g=self.balanced_fixture();target=m.make_pose((2.,2.),math.pi)
        self.assertTrue(m.route_handover_ready((2.,2.,0.),target))
        self.assertFalse(m.route_handover_ready((2.3,2.,0.),target))

    async def test_balanced_native_controller_gets_chance_before_corner_recovery(self):
        m,g=self.balanced_fixture();m.corner_enabled=True;m.pose_validation=False
        result,calls=self.attach_nav(m);m.corner_request=lambda _:self.fail('No proactive corner preemption')
        async def advance(*a):result.set_result(S(status=4));await asyncio.sleep(0)
        m.sleep=advance
        self.assertTrue(await m.travel(g.request.pose,g,10.));self.assertEqual(calls,[])

    async def test_balanced_confirmed_stall_prefers_corner_before_forward_escape(self):
        m,g=self.balanced_fixture();m.corner_enabled=True;m.forward_enabled=True
        m.last_travel_reason='no_odometry_progress';calls=[]
        m.corner_request=lambda _:dict(heading=math.pi/2,anchor=[2.,2.])
        async def corner(*a):calls.append('corner');return True
        async def forward(*a):calls.append('forward');return True
        m.recover_corner=corner;m.recover_forward=forward
        self.assertTrue(await m.recover_once(g,10.,g.request.pose));self.assertEqual(calls,['corner'])

    async def test_balanced_switch_from_frontier_to_final_tree_drains_previous_action(self):
        m,g=self.balanced_fixture();m.pose_validation=False;m.corner_enabled=False
        result,calls=self.attach_nav(m);target=m.make_pose((2.,2.),0.)
        self.assertTrue(await m.travel(target,g,10.,exploration=True))
        self.assertEqual(m.carried_tree,m.frontier_tree)
        requests=[]
        def send(req):
            self.assertTrue(result.done());self.assertEqual(calls,['cancel'])
            requests.append(req);terminal=asyncio.get_running_loop().create_future();terminal.set_result(S(status=4))
            ack=asyncio.get_running_loop().create_future();ack.set_result(S(accepted=True,get_result_async=lambda:terminal));return ack
        m.nav=S(send_goal_async=send)
        self.assertTrue(await m.travel(g.request.pose,g,10.))
        self.assertEqual(requests[0].behavior_tree,'')

    def test_balanced_keeps_native_plan_without_second_full_path_gate(self):
        m,g=self.balanced_fixture();target=m.make_pose((2.5,2.),0.);m.active_route_target=target
        path=S(header=S(frame_id='map'),poses=[m.make_pose((2.,2.),0.),target])
        m.validated_path=lambda *a:self.fail('Normal path should not be rejected by a duplicate planner')
        m.accept_route_path(path);self.assertIs(m.active_route,path)


    async def test_balanced_relaxed_frontier_yaw_keeps_final_judge_yaw_strict(self):
        m,g=self.base();m.balanced=True
        a=np.full((40,40),100);a[2:-2,2:-2]=0
        m.map=S(info=S(resolution=.1,width=40,height=40,origin=S(position=S(x=0.,y=0.),orientation=S(x=0.,y=0.,z=0.,w=1.))),data=a.ravel().tolist())
        m.pose=lambda *a:(1.,1.,1.)
        async def yes(*a,**k):return True
        m.reachable_goal=yes;m.travel=yes
        await m.execute(g)
        self.assertEqual(self.states,['aborted']);self.assertFalse(m.busy)


    def test_recovery_scan_tf_is_retried_without_restamping(self):
        m,g=self.base();m.escape_scan=None;m.pending_escape_scan=None;m.pending_escape_depth=None
        m.recovery_input_errors={};m.escape_depth_stamp=-1.
        scan=S(header=S(frame_id='base_scan',stamp=S(sec=10,nanosec=0)),
               angle_min=-math.pi,angle_increment=2*math.pi/720,range_min=.1,range_max=10.,ranges=[1.]*720)
        module=self.module.ForwardRecovery.on_escape_scan.__globals__;error=module['TransformException']
        tf=S(transform=S(translation=S(x=0.,y=0.,z=0.),rotation=S(x=0.,y=0.,z=0.,w=1.)))
        calls=[0]
        def lookup(*a):
            calls[0]+=1
            if calls[0]==1:raise error('future TF')
            return tf
        m.buffer=S(lookup_transform=lookup)
        with patch.dict(module,Time=S(from_msg=lambda x:x)):
            m.on_escape_scan(scan);self.assertIsNone(m.escape_scan)
            self.assertEqual(m.recovery_input_errors['scan'],'tf_pending')
            m.retry_recovery_inputs()
        self.assertIsNotNone(m.escape_scan);self.assertEqual(m.escape_scan.stamp,10.)
        self.assertIsNone(m.pending_escape_scan)

    async def test_missing_recovery_data_waits_without_spending_attempts(self):
        m,g=self.base();m.egress_enabled=True;m.map=S();m.last_travel_reason='no_odometry_progress';clock=[10.]
        m.now=lambda:clock[0];m.recovery_inputs_problem=lambda:'scan_missing:tf_pending' if clock[0]<10.5 else None
        async def sleep(*a):clock[0]+=.25;await asyncio.sleep(0)
        async def move(*a):return True
        m.sleep=sleep;m.recover_once=move
        self.assertTrue(await m.recover(g,10.,g.request.pose))
        self.assertEqual(m.recovery_episode_attempts,1)

    async def test_permanent_missing_data_times_out_without_burning_twenty_attempts(self):
        m,g=self.base();m.egress_enabled=True;m.map=S();m.last_travel_reason='no_odometry_progress';clock=[10.]
        m.now=lambda:clock[0];m.recovery_inputs_problem=lambda:'depth_missing:waiting'
        async def sleep(*a):clock[0]+=.5;await asyncio.sleep(0)
        m.sleep=sleep
        self.assertFalse(await m.recover(g,10.,g.request.pose));self.assertEqual(m.recovery_episode_attempts,0)

    def detour_fixture(self):
        from go1_navigation.egress_runtime import Raster
        from test_t5_frontiers import message
        m,g=self.base();clock=self.advance_episode_clock(m);position=[2.,2.,0.]
        m.pose=lambda *args:tuple(position);m.rrt_enabled=True;m.rrt_budget=.05
        m.detour_sequence=0;m.detour_check_stamp=-1.;m.last_travel_reason='obstacle_blocked'
        m.corner_path=S(header=S(frame_id='map'),poses=[m.make_pose((x,2.),0.) for x in (2.,2.3,2.65)])
        m.corner_path_stamp=10.;m.path_matches=lambda *args:True
        scene={'pose':tuple(position),'half':(.385,.245),'map_from_odom':(0.,0.,0.),
               'grid':Raster(message(np.zeros((100,100),dtype=int),.05)),'points':np.zeros((0,2))}
        m.detour_scene=lambda:(scene,'ready');requests=[];proof=[];paths=[]
        m.publish_clearance=lambda *args,**kwargs:proof.append(args[0])
        m.local_route_pub=S(publish=paths.append)
        result=asyncio.Future()
        def cancel():
            if not result.done():result.set_result(S(status=5))
        handle=S(accepted=True,get_result_async=lambda:result,cancel_goal_async=cancel)
        def send(req):
            requests.append(req);future=asyncio.Future();future.set_result(handle);return future
        m.follow=S(server_is_ready=lambda:True,send_goal_async=send)
        async def sleep(*args):
            clock[0]+=.1
            end=paths[-1].poses[-1].pose.position if paths else S(x=2.65,y=2.)
            distance=math.dist(position[:2],(end.x,end.y));fraction=min(1.,.03/max(distance,1e-9))
            position[0]+=fraction*(end.x-position[0]);position[1]+=fraction*(end.y-position[1]);scene['pose']=tuple(position)
            if math.dist(position[:2],(end.x,end.y))<1e-6 and not result.done():result.set_result(S(status=4))
            await asyncio.sleep(0)
        m.sleep=sleep
        module=self.module.LocalDetour.recover_local_detour.__globals__
        return m,g,scene,requests,proof,paths,result,module,position

    async def test_rrt_follow_uses_checked_chain_and_returns_to_same_route(self):
        m,g,scene,requests,proof,paths,result,module,position=self.detour_fixture()
        with patch.dict(module,Path=lambda:S(header=S(),poses=[])):
            self.assertTrue(await m.recover_local_detour(g,10.,g.request.pose))
        self.assertEqual(requests[0].controller_id,'DetourFollowPath')
        self.assertEqual(requests[0].goal_checker_id,'corner_goal_checker')
        self.assertEqual(len(paths),1);self.assertFalse(proof[-1]);self.assertFalse(m.motion_allowed)
        self.assertEqual(m.recovery_count,1)

    async def test_rrt_follow_stale_scene_cancels_and_closes_clearance(self):
        m,g,scene,requests,proof,paths,result,module,position=self.detour_fixture();calls=[0]
        def snapshot():
            calls[0]+=1
            return (scene,'ready') if calls[0]<3 else (None,'depth_not_fresh')
        m.detour_scene=snapshot
        with patch.dict(module,Path=lambda:S(header=S(),poses=[])):
            self.assertFalse(await m.recover_local_detour(g,10.,g.request.pose))
        self.assertTrue(result.done());self.assertFalse(proof[-1]);self.assertFalse(m.motion_allowed)

    async def test_rrt_follow_new_obstacle_cancels_native_action(self):
        m,g,scene,requests,proof,paths,result,module,position=self.detour_fixture();calls=[0]
        def snapshot():
            calls[0]+=1
            if calls[0]>=3:scene['points']=np.array([[2.3,2.]])
            return scene,'ready'
        m.detour_scene=snapshot
        with patch.dict(module,Path=lambda:S(header=S(),poses=[])):
            self.assertFalse(await m.recover_local_detour(g,10.,g.request.pose))
        self.assertTrue(result.done());self.assertFalse(proof[-1]);self.assertFalse(m.motion_allowed)

    async def test_rrt_cancellation_at_acceptance_never_leaves_motion_on(self):
        m,g,scene,requests,proof,paths,result,module,position=self.detour_fixture()
        send=m.follow.send_goal_async
        def cancel_at_accept(req):
            future=send(req);g.is_cancel_requested=True;return future
        m.follow.send_goal_async=cancel_at_accept
        with patch.dict(module,Path=lambda:S(header=S(),poses=[])):
            self.assertFalse(await m.recover_local_detour(g,10.,g.request.pose))
        self.assertTrue(result.done());self.assertFalse(proof[-1]);self.assertFalse(m.motion_allowed)

    async def test_rrt_does_not_use_wrong_route_or_missing_scene(self):
        for wrong in (False,True):
            m,g,scene,requests,proof,paths,result,module,position=self.detour_fixture()
            if wrong:m.path_matches=lambda *args:False
            else:m.detour_scene=lambda:(None,'scan_missing')
            self.assertFalse(await m.recover_local_detour(g,10.,g.request.pose))
            self.assertFalse(requests);self.assertFalse(m.detour_action_started)

    async def test_failed_local_detour_yields_priority_to_other_retreats(self):
        from go1_navigation.retreat_memory import RetreatMemory
        m,g,scene,requests,proof,paths,result,module,position=self.detour_fixture()
        m.retreat_memory=RetreatMemory();m.retreat_memory.record('rrt_detour',(2.,2.,0.),(2.,2.,0.),9.,False)
        self.assertFalse(await m.recover_local_detour(g,10.,g.request.pose))
        self.assertFalse(requests);self.assertFalse(m.detour_action_started)

    async def test_checked_retreat_moves_without_a_global_route_or_planner(self):
        m,g,scene,requests,proof,paths,result,module,position=self.detour_fixture()
        m.corner_path=None;m.nav=S(server_is_ready=lambda:False);m.planner=S(server_is_ready=lambda:False)
        with patch.dict(module,Path=lambda:S(header=S(),poses=[])):
            self.assertTrue(await m.recover_checked_retreat(g,10.,g.request.pose))
        self.assertEqual(requests[0].controller_id,'CheckedRetreatFollowPath')
        self.assertEqual(requests[0].goal_checker_id,'checked_retreat_goal_checker')
        self.assertGreater(math.dist((2.,2.),position[:2]),.04)
        self.assertFalse(m.motion_allowed);self.assertFalse(proof[-1])

    async def test_checked_retreat_never_executes_when_real_body_is_blocked(self):
        m,g,scene,requests,proof,paths,result,module,position=self.detour_fixture()
        scene['points']=np.array([[2.2,2.]])
        self.assertFalse(await m.recover_checked_retreat(g,10.,g.request.pose))
        self.assertFalse(requests);self.assertFalse(m.detour_action_started)

    async def test_recovery_audit_keeps_each_refused_stage_before_translation(self):
        m,g=self.base();m.map=S();m.last_travel_reason='obstacle_blocked'
        m.egress_enabled=True;m.rrt_enabled=True;m.checked_retreat_enabled=True
        m.egress_action_started=False;m.detour_action_started=False
        async def no_exit(*a):m.status_state={'state':'recovery_exit_refused','reason':'no_initial_overlap'};return False
        async def no_route(*a):m.status_state={'state':'local_detour_refused','reason':'no_matching_route'};return False
        async def moved(*a):m.status_state={'state':'checked_retreat_complete','reason':'action_succeeded'};return True
        m.recover_egress=no_exit;m.recover_local_detour=no_route;m.recover_checked_retreat=moved
        self.assertTrue(await m.recover_once(g,10.,g.request.pose))
        self.assertEqual([v['stage'] for v in m.recovery_audit],['receding_exit','local_detour','checked_retreat'])
        self.assertEqual([v['reason'] for v in m.recovery_audit],['no_initial_overlap','no_matching_route','action_succeeded'])

    async def test_rrt_is_attempted_before_classic_retreat_but_after_egress(self):
        m,g=self.base();m.map=S();m.rrt_enabled=True;m.retreat_on_stall=True;m.egress_enabled=True
        m.egress_action_started=False;m.last_travel_reason='obstacle_blocked';calls=[]
        async def egress(*a):calls.append('egress');return False
        async def detour(*a):calls.append('rrt');return True
        async def retreat(*a):calls.append('retreat');return True
        m.recover_egress=egress;m.recover_local_detour=detour;m.recover_translation=retreat
        self.assertTrue(await m.recover_once(g,10.,g.request.pose));self.assertEqual(calls,['egress','rrt'])

    def egress_fixture(self,no_stop_ack=False):
        from go1_navigation.egress_runtime import Raster
        from test_t5_frontiers import message
        m,g=self.base();m.egress_enabled=True;m.egress_action_started=False
        m.egress_id=None;m.egress_sequence=0;m.egress_cancel_sequence=None;m.egress_status=None;m.egress_block_stamp=10.
        clock=[10.];wall=[0.];position=[2.,2.,0.];active=[False];requests=[]
        m.now=lambda:clock[0];m.pose=lambda *a:tuple(position)
        scene={'pose':tuple(position),'half':(.385,.245),'map_from_odom':(0.,0.,0.),
               'grid':Raster(message(np.zeros((100,100),dtype=int),.05)),
               'points':np.array([[2.333,1.762],[2.351,1.756]])}
        def publish(msg):
            req=json.loads(msg.data);requests.append(req);active[0]=req['active']
            if not req['active'] and no_stop_ack:return
            progress=position[1]-2.;done=progress>=.095
            payload={'lease_id':req['lease_id'],'request_seq':req['sequence'],'stamp_sim_s':clock[0],
                     'accepted':req['active'] and not done,'reason':'exit_distance_reached' if done else 'ready',
                     'terminal':not req['active'] or done,'stopped':not req['active'] or done}
            m.on_egress_status(S(data=json.dumps(payload)))
        m.egress_request_pub=S(publish=publish)
        async def sleep(*a):
            clock[0]+=.05;wall[0]+=.05
            if active[0]:position[1]+=.0025
            await asyncio.sleep(0)
        m.sleep=sleep;target=m.make_pose((2.,3.),0.)
        module=self.module.EgressMission.recover_egress.__globals__
        return m,g,target,scene,clock,wall,requests,module

    async def test_egress_moves_away_then_waits_for_exact_zero_ack(self):
        m,g,target,scene,clock,wall,requests,module=self.egress_fixture()
        with patch.dict(module,live_scene=lambda *a:(scene,'ready'),time=S(monotonic=lambda:wall[0])):
            self.assertTrue(await m.recover_egress(g,10.,target))
        self.assertEqual(m.recovery_count,1);self.assertFalse(m.motion_allowed);self.assertFalse(m.late_request_pending)
        self.assertEqual(requests[-1]['active'],False);self.assertEqual(requests[-1]['sequence'],m.egress_cancel_sequence)
        self.assertTrue(all(r['delta']==[0.,.1] for r in requests))

    async def test_missing_exit_stop_ack_blocks_further_navigation(self):
        m,g,target,scene,clock,wall,requests,module=self.egress_fixture(no_stop_ack=True)
        with patch.dict(module,live_scene=lambda *a:(scene,'ready'),time=S(monotonic=lambda:wall[0])):
            with self.assertRaisesRegex(RuntimeError,'not acknowledged'):
                await m.recover_egress(g,10.,target)
        self.assertFalse(m.motion_allowed);self.assertTrue(m.late_request_pending)


    async def test_exit_direction_scores_the_goal_in_odom_not_mixed_map_coordinates(self):
        m,g,target,scene,clock,wall,requests,module=self.egress_fixture()
        scene['map_from_odom']=(0.,0.,math.pi/2);scene['grid'].origin=(-5.,0.)
        target=m.make_pose((-3.,2.),0.)
        with patch.dict(module,live_scene=lambda *a:(scene,'ready'),time=S(monotonic=lambda:wall[0])):
            self.assertTrue(await m.recover_egress(g,10.,target))
        self.assertEqual(requests[0]['delta'],[0.,.1])

    def test_live_exit_scene_requires_camera_coverage_and_full_scan(self):
        from go1_navigation.egress_runtime import live_scene
        from go1_navigation.recovery_geometry import LaserView
        from go1_navigation.policy import CAMERAS
        from test_t5_frontiers import message
        m,g=self.base();m.map=message(np.zeros((100,100),dtype=int),.05)
        m.pose=lambda *a:(2.,2.,0.);m.recovery_inputs_problem=lambda:None
        m.escape_scan=LaserView(10.,(2.,2.),0.,-math.pi,2*math.pi/720,.1,10.,np.full(720,2.))
        m.use_depth_obstacles=True
        m.escape_depth=np.array([[2.5,2.,-.1]])
        m.camera_stamps={n:10. for n in CAMERAS};m.camera_depth_fraction={n:.8 for n in CAMERAS}
        def lookup(target,source,*a):
            return S(header=S(stamp=S(sec=10,nanosec=0)),transform=S(
                translation=S(x=0. if target=='map' else 2.,y=0. if target=='map' else 2.,z=0.),
                rotation=S(x=0.,y=0.,z=0.,w=1.)))
        m.buffer=S(lookup_transform=lookup)
        scene,reason=live_scene(m);self.assertIsNotNone(scene,reason)
        m.camera_depth_fraction['/camera_left']=0.
        self.assertEqual(live_scene(m)[1],'depth_coverage_unproven')
        m.use_depth_obstacles=False;m.escape_depth=None;m.camera_stamps={}
        scene,reason=live_scene(m);self.assertIsNotNone(scene,reason)
        self.assertEqual(len(scene['points']),720)
        m.escape_scan.angle_increment=math.pi/720
        self.assertEqual(live_scene(m)[1],'scan_not_full_circle')


    async def test_information_mode_starts_known_final_route_without_empty_map_wait(self):
        from test_t5_frontiers import message
        m,g=self.base();m.exploration_enabled=True
        m.map=message(np.zeros((40,40),dtype=int))
        m.exploration_candidates=lambda *a:[]
        async def reachable(*a):return True
        async def travel(*a,**kw):
            self.assertFalse(kw.get('exploration',False));return True
        async def no_wait(*a):self.fail('Known final route must not wait for empty-frontier map generations')
        m.reachable_goal=reachable;m.travel=travel;m.sleep=no_wait
        await m.execute(g)
        self.assertEqual(self.states,['succeeded']);self.assertFalse(m.motion_allowed)

    async def test_infeasible_balanced_endpoints_count_fresh_maps_not_wall_polls(self):
        m,g=self.balanced_fixture();m.pose_selection_failures=0;m.pose_failure_generation=None
        item={'xy':(100.,100.),'distance':10.}
        for _ in range(3):self.assertIsNone(await m.select_frontier_pose([item],(2.,2.,0.),g))
        self.assertEqual(m.pose_selection_failures,1)
        m.map_generation+=1
        self.assertIsNone(await m.select_frontier_pose([item],(2.,2.,0.),g))
        self.assertEqual(m.pose_selection_failures,2)

    async def test_actual_observation_handover_keeps_existing_nav_until_next_target(self):
        from test_t5_frontiers import message
        from go1_navigation.frontiers import FrontierMap
        from go1_navigation.frontier_ranking import FrontierRanking
        m,g=self.base();m.exploration_enabled=True;m.exploration_leg_generation=0
        m.frontier_ranking=FrontierRanking(min_new_boundary=.25)
        m.exploration_candidate={'view_signature':frozenset({(30,30),(31,30),(32,30)})}
        m.observation_cache=None;m.guidance_status={}
        grid=FrontierMap(message(np.zeros((60,60),dtype=int)),.1)
        m.route_geometry=lambda:(grid,None)
        clock=[10.];position=[1.,1.,0.];m.now=lambda:clock[0];m.pose=lambda *a:tuple(position)
        async def sleep(*a):
            clock[0]+=3.;position[0]+=.4;m.map_generation+=1;await asyncio.sleep(0)
        m.sleep=sleep;result,cancels=self.attach_nav(m)
        target=m.make_pose((5.,1.),0.)
        self.assertTrue(await m.travel(target,g,10.,exploration=True))
        self.assertEqual(m.last_travel_reason,'frontier_observed_on_route')
        self.assertEqual(cancels,[]);self.assertFalse(result.done());self.assertTrue(m.motion_allowed)
        await m.stop_carried_navigation()


    def recovery_queue_fixture(self):
        m,g=self.base();clock=[10.]
        m.get_clock=lambda:S(now=lambda:S(nanoseconds=round(clock[0]*1e9)))
        m.escape_scan=m.escape_depth=None;m.escape_depth_stamp=-1.
        m.escape_imu_stamp=10.;m.escape_upright=True;m.recovery_input_errors={}
        module=self.module.ForwardRecovery.on_escape_scan.__globals__;error=module['TransformException']
        tf=S(transform=S(translation=S(x=0.,y=0.,z=0.),rotation=S(x=0.,y=0.,z=0.,w=1.)))
        def scan(t):
            ns=round(t*1e9)
            return S(header=S(frame_id='base_scan',stamp=S(sec=ns//10**9,nanosec=ns%10**9)),
                angle_min=-math.pi,angle_increment=2*math.pi/720,range_min=.1,range_max=10.,ranges=[1.]*720)
        def lookup(target,source,t):
            stamp=t.sec+t.nanosec*1e-9
            if clock[0]-stamp<.08-1e-8:raise error('requested transform newer than available TF')
            return tf
        m.buffer=S(lookup_transform=lookup)
        return m,clock,scan,module

    def test_continuous_20hz_scans_with_80ms_tf_delay_do_not_starve_recovery(self):
        m,clock,scan,module=self.recovery_queue_fixture()
        with patch.dict(module,Time=S(from_msg=lambda x:x)):
            for i in range(60):
                clock[0]=10.+i*.05;m.on_escape_scan(scan(clock[0]));m.retry_recovery_inputs()
        self.assertIsNotNone(m.escape_scan)
        self.assertLessEqual(clock[0]-m.escape_scan.stamp,.101)
        self.assertEqual(m.recovery_input_stats['scan']['messages'],60)
        self.assertGreater(m.recovery_input_stats['scan']['processed'],40)
        self.assertLessEqual(len(m.input_queues['scan'].items),3)
        self.assertLess(m.escape_scan.stamp,clock[0])  # Actual sensor time, not retry time.

    def test_pending_queue_cannot_turn_expired_measurements_into_free_space(self):
        m,clock,scan,module=self.recovery_queue_fixture()
        m.buffer=S(lookup_transform=lambda *a:(_ for _ in ()).throw(module['TransformException']('no TF')))
        with patch.dict(module,Time=S(from_msg=lambda x:x)):
            m.on_escape_scan(scan(10.));clock[0]=10.6;m.retry_recovery_inputs()
        self.assertIsNone(m.escape_scan);self.assertEqual(m.input_queues['scan'].items,[])
        self.assertTrue(m.recovery_inputs_problem().startswith('scan_missing'))

    def test_recovery_scan_clock_reset_discards_previous_epoch_queue_and_cache(self):
        m,clock,scan,module=self.recovery_queue_fixture()
        with patch.dict(module,Time=S(from_msg=lambda x:x)):
            m.on_escape_scan(scan(10.));clock[0]=10.1;m.retry_recovery_inputs()
            self.assertIsNotNone(m.escape_scan)
            m.on_escape_scan(scan(10.1));clock[0]=1.;m.on_escape_scan(scan(1.))
        self.assertIsNone(m.escape_scan)
        self.assertTrue(all(t<=1.05 for t,_ in m.input_queues['scan'].items))

    def test_recovery_status_distinguishes_arriving_scans_from_transformed_scans(self):
        m,clock,scan,module=self.recovery_queue_fixture()
        with patch.dict(module,Time=S(from_msg=lambda x:x)):
            m.on_escape_scan(scan(10.));clock[0]=10.1;m.retry_recovery_inputs()
            m.on_escape_scan(scan(10.1))
        status=m.recovery_inputs_status()['scan']
        self.assertAlmostEqual(status['received_age_sim_s'],0.)
        self.assertAlmostEqual(status['processed_age_sim_s'],.1)
        self.assertEqual(status['pending'],1);self.assertIn('newer',status['last_tf_error'])


    def test_continuous_depth_packets_also_wait_for_original_stamp_tf(self):
        m,clock,scan,module=self.recovery_queue_fixture()
        fields=[S(name=name,offset=i*4,datatype=7,count=1) for i,name in enumerate(('x','y','z'))]
        with patch.dict(module,Time=S(from_msg=lambda x:x)):
            for i in range(30):
                clock[0]=10.+i*.05
                msg=S(header=scan(clock[0]).header,point_step=12,height=1,width=1,row_step=12,
                    fields=fields,data=np.asarray([[.5,0.,0.]],dtype='<f4').tobytes(),is_bigendian=False)
                m.on_escape_depth(msg);m.retry_recovery_inputs()
        self.assertLessEqual(clock[0]-m.escape_depth_stamp,.101)
        self.assertEqual(m.recovery_input_stats['depth']['messages'],30)

    def test_invalid_new_scan_cannot_be_replaced_by_queued_older_measurement(self):
        m,clock,scan,module=self.recovery_queue_fixture()
        with patch.dict(module,Time=S(from_msg=lambda x:x)):
            m.on_escape_scan(scan(10.));clock[0]=10.02
            invalid=scan(clock[0]);invalid.angle_increment=0.;m.on_escape_scan(invalid)
            clock[0]=10.2;m.retry_recovery_inputs()
        self.assertIsNone(m.escape_scan);self.assertEqual(m.input_queues['scan'].items,[])

    async def test_fuzzy_preferences_are_never_called_for_geometry_rejected_exits(self):
        m,g,target,scene,clock,wall,requests,module=self.egress_fixture()
        with patch.dict(module,live_scene=lambda *a:(scene,'ready'),check_scene=lambda *a:(False,'blocked',None),
                rank_fuzzy=lambda *a:self.fail('Fuzzy cannot override hard geometry')):
            self.assertFalse(await m.recover_egress(g,10.,target))
        self.assertEqual(requests,[]);self.assertEqual(m.recovery_count,0)

    async def test_fuzzy_switch_off_retains_previous_goal_gain_selection(self):
        m,g,target,scene,clock,wall,requests,module=self.egress_fixture();m.fuzzy_recovery=False
        with patch.dict(module,live_scene=lambda *a:(scene,'ready'),time=S(monotonic=lambda:wall[0])):
            self.assertTrue(await m.recover_egress(g,10.,target))
        self.assertEqual(m.recovery_selection['method'],'goal_gain')
        self.assertTrue(all(r['delta']==[0.,.1] for r in requests))


    async def test_balanced_observation_prefers_facing_its_known_approach(self):
        m,g=self.balanced_fixture()
        selected=await m.select_frontier_pose([{'xy':(2.,2.5),'yaw':0.,'distance':.5}],(2.,2.,0.),g)
        self.assertIsNotNone(selected)
        self.assertAlmostEqual(selected['selected_yaw'],math.pi/2)
        self.assertEqual(selected['heading_preference'],'path_approach')


if __name__=='__main__':unittest.main()
