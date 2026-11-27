import asyncio
import math
import sys
import unittest
from types import SimpleNamespace as S
from unittest.mock import patch
from go1_navigation.final_arrival import ArrivalGate,FinalArrival,goal_errors
import test_t5_mission as fixture


class ArrivalGeometry(unittest.TestCase):
    def test_hold_and_fresh_samples_required(self):
        gate=ArrivalGate()
        for i in range(6):self.assertFalse(gate.observe(i*.1,i*.1,(1.02,1.,0.),(1.,1.,0.),(1.,1.,0.)))
        self.assertTrue(gate.observe(.7,.7,(1.02,1.,0.),(1.,1.,0.),(1.,1.,0.)))

    def test_far_position_never_passes(self):
        gate=ArrivalGate()
        for i in range(30):self.assertFalse(gate.observe(i*.1,i*.1,(1.2,1.,0.),(1.,1.,0.),(1.,1.,0.)))
        self.assertEqual(gate.reason,'outside_goal_tolerance')

    def test_wrong_orientation_never_passes(self):
        gate=ArrivalGate()
        self.assertFalse(gate.observe(1.,1.,(1.,1.,.2),(1.,1.,0.),(1.,1.,0.)))

    def test_frozen_tf_cannot_confirm(self):
        gate=ArrivalGate()
        for i in range(20):self.assertFalse(gate.observe(i*.1,0.,(1.,1.,0.),(1.,1.,0.),(1.,1.,0.)))
        self.assertEqual(gate.reason,'pose_stale')

    def test_body_moving_cannot_confirm_stable_map_pose(self):
        gate=ArrivalGate()
        for i in range(20):self.assertFalse(gate.observe(i*.1,i*.1,(1.,1.,0.),(1.+.02*i,1.,0.),(1.,1.,0.)))

    def test_leaving_goal_resets_hold(self):
        gate=ArrivalGate()
        for i in range(5):gate.observe(i*.1,i*.1,(1.,1.,0.),(1.,1.,0.),(1.,1.,0.))
        self.assertFalse(gate.observe(.5,.5,(1.1,1.,0.),(1.,1.,0.),(1.,1.,0.)))
        self.assertFalse(gate.observe(.7,.7,(1.,1.,0.),(1.,1.,0.),(1.,1.,0.)))

    def test_missing_and_nan_poses_fail(self):
        gate=ArrivalGate()
        for pose in (None,(math.nan,1.,0.)):
            self.assertFalse(gate.observe(1.,1.,pose,(0.,0.,0.),(1.,1.,0.)))

    def test_yaw_wrap(self):
        self.assertAlmostEqual(goal_errors((0.,0.,math.pi-.01),(0.,0.,-math.pi+.01))['yaw_error_rad'],.02)


class DirectFinishProof(unittest.TestCase):
    def test_known_corridor_is_visible_but_wall_and_unknown_are_not(self):
        import numpy as np
        from go1_navigation.frontiers import FrontierMap
        from test_t5_frontiers import message
        for obstacle,expected in ((0,True),(100,False),(-1,False)):
            a=np.full((80,100),100);a[5:-5,5:-5]=0
            a[5:-5,40]=obstacle
            grid=FrontierMap(message(a,.05),0.)
            scene={'pose':(1.,1.,0.),'grid':grid,'half':(.43,.30),
                   'map_from_odom':(0.,0.,0.),'points':[]}
            owner=S(detour_scene=lambda:(scene,'ready'))
            target=fixture.Pose();target.pose.position.x=3.;target.pose.position.y=1.
            self.assertEqual(FinalArrival.final_goal_visible(owner,target),expected)

    def test_goal_center_free_is_not_enough_for_whole_body(self):
        import numpy as np
        from go1_navigation.frontiers import FrontierMap
        from test_t5_frontiers import message
        a=np.full((80,100),100);a[5:-5,5:-5]=0
        grid=FrontierMap(message(a,.05),0.)
        scene={'pose':(1.,1.,0.),'grid':grid,'half':(.43,.30),
               'map_from_odom':(0.,0.,0.),'points':[]}
        owner=S(detour_scene=lambda:(scene,'ready'))
        target=fixture.Pose();target.pose.position.x=4.6;target.pose.position.y=1.
        self.assertFalse(FinalArrival.final_goal_visible(owner,target))


class ArrivalIntegration(unittest.IsolatedAsyncioTestCase):
    @classmethod
    def setUpClass(cls):fixture.MissionTests.setUpClass()

    def setUp(self):
        context=patch.dict(sys.modules,fixture.MissionTests.stub_modules)
        context.start();self.addCleanup(context.stop)
        self.harness=fixture.MissionTests('test_final_success_requires_pose_and_yaw')

    async def test_visible_finish_preempts_branch_after_cancel(self):
        m,g=self.harness.base();result,calls=self.harness.attach_nav(m)
        m.final_goal_value=[3.,1.,0.];m.final_goal_visible=lambda _:True
        target=fixture.Pose();target.pose.position.x=1.;target.pose.position.y=1.
        self.assertTrue(await m.travel(target,g,10.,exploration=True))
        self.assertEqual(m.last_travel_reason,'final_goal_visible')
        self.assertTrue(m.finish_committed);self.assertTrue(result.done())
        self.assertEqual(calls,['cancel']);self.assertIsNone(m.carried_nav)

    async def test_visible_finish_has_priority_over_frontiers(self):
        m,g=self.harness.base();m.map=S();m.final_goal_visible=lambda _:True
        sent=[]
        async def travel(target,*args,**kwargs):sent.append(target);return True
        m.travel=travel
        await m.execute(g)
        self.assertEqual(sent,[g.request.pose]);self.assertEqual(self.harness.states,['succeeded'])

    async def test_unconfirmed_arrival_cannot_succeed(self):
        m,g=self.harness.base();m.map=S();m.final_goal_visible=lambda _:True
        async def yes(*args,**kwargs):return True
        async def no(*args,**kwargs):return False
        m.travel=yes;m.confirm_final_arrival=no
        await m.execute(g)
        self.assertEqual(self.harness.states,['aborted'])

    async def test_real_sampler_uses_tf_and_odom_after_stop(self):
        m,g=self.harness.base();m.finish_xy=.05;m.finish_yaw=.1
        clock=[10.];m.now=lambda:clock[0]
        async def tick(*args):clock[0]+=.1;await asyncio.sleep(0)
        m.sleep=tick
        def lookup(*args):
            sec=int(clock[0]);return S(header=S(stamp=S(sec=sec,nanosec=round((clock[0]-sec)*1e9))),
                transform=S(translation=S(x=1.02,y=1.),rotation=S(x=0.,y=0.,z=0.,w=1.)))
        m.buffer=S(lookup_transform=lookup)
        self.assertTrue(await FinalArrival.confirm_final_arrival(m,g.request.pose,g,10.))
        self.assertFalse(m.motion_allowed);self.assertTrue(m.final_completion['arrival_confirmed'])
        self.assertGreaterEqual(m.final_completion['samples'],3)
        self.assertAlmostEqual(m.final_completion['xy_error_m'],.02)

    async def test_tracking_reports_real_remaining_distance(self):
        m,g=self.harness.base();m.final_goal_value=[22.7,0.,0.];m.pose=lambda *args:(21.8,0.,0.)
        metrics=m.final_goal_metrics()
        self.assertAlmostEqual(metrics['xy_error_m'],.9)
        self.assertEqual(metrics['robot_pose_map'],[21.8,0.,0.])


if __name__=='__main__':unittest.main()
