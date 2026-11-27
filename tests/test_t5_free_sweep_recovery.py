import unittest
from types import SimpleNamespace as S
from go1_navigation.checked_retreat import retreat_choices
from go1_navigation.stall_recovery import acceptable_escape_cost,StallRecovery,ConfirmedStandstill
from go1_navigation.rrt_local import SceneCollision
from test_t5_checked_retreat import scene


class FreeSweepRecoveryTests(unittest.TestCase):
    def test_sustained_command_without_motion_can_confirm_stall_in_free_space(self):
        m=StallRecovery();clock=[0.];m.now=lambda:clock[0];m.ready=True
        m.stall_scene_stamp=-1.;m.stall_scene_result=None;m.nav_request=(.1,0.,0.)
        m.egress_block_stamp=-1.;m.escape_costmap=S(stamp=0.,at_map=lambda *args:0)
        m.escape_costmap_problem=lambda:None;m.detour_scene=lambda:(scene(),'ready')
        target=S(pose=S(position=S(x=3.,y=2.),orientation=S(x=0.,y=0.,z=0.,w=1.)))
        monitor=ConfirmedStandstill();observed=[]
        for k in range(40):
            clock[0]=k*.1;m.nav_request_stamp=clock[0];m.escape_costmap.stamp=clock[0]
            observed.append(m.observe_confirmed_stall(monitor,target,(2.,2.,0.)))
        self.assertFalse(any(observed[:29]));self.assertTrue(any(observed[30:]))
        self.assertFalse(m.stall_evidence['near_obstacle']);self.assertTrue(m.stall_evidence['requested_motion'])

    def test_parallel_free_step_is_allowed_without_increasing_minimum_clearance(self):
        data=scene();cost=S(at_map=lambda *args:40)
        options,_=retreat_choices(data,(3.,2.),nearest=True,surface=cost,free_sweep=True)
        self.assertEqual({x['direction'] for x in options},
            {'left','right','backward','back_left','back_right','forward','forward_left','forward_right'})
        self.assertTrue(all(SceneCollision(data).path_clear([*x['path'],x['stopping_pose']]) for x in options))

    def test_soft_cost_increase_is_not_a_collision(self):
        data=scene();surface=S(at_map=lambda xy,s:40 if xy==(2.,2.) else 60)
        ok,why=acceptable_escape_cost(surface,data,(2.,2.),(2.05,2.),0.,.03,free_sweep=True)
        self.assertTrue(ok,why)

    def test_conservative_scalar_clearance_does_not_override_proved_sweep(self):
        ok,why=acceptable_escape_cost(S(at_map=lambda *a:40),scene(),(2.,2.),(2.05,2.),0.,-.01,free_sweep=True)
        self.assertTrue(ok,why)

    def test_nonfinite_clearance_features_are_refused(self):
        ok,_=acceptable_escape_cost(S(at_map=lambda *a:40),scene(),(2.,2.),(2.05,2.),0.,float('nan'),free_sweep=True)
        self.assertFalse(ok)

    def test_unknown_inscribed_and_lethal_costs_stay_forbidden(self):
        for cost in (None,99,100):
            ok,_=acceptable_escape_cost(S(at_map=lambda *args:cost),scene(),(2.,2.),(2.05,2.),0.,.03,free_sweep=True)
            self.assertFalse(ok)

    def test_new_physical_obstacle_cannot_be_overridden_by_soft_cost_policy(self):
        data=scene([(2.42,2.)]);cost=S(at_map=lambda *args:0)
        options,_=retreat_choices(data,(3.,2.),nearest=True,surface=cost,free_sweep=True)
        self.assertNotIn('forward',{x['direction'] for x in options})
        self.assertTrue(options)
        self.assertTrue(all(SceneCollision(data).path_clear([*x['path'],x['stopping_pose']]) for x in options))

    def test_initial_collision_is_not_authorized_as_a_free_sweep(self):
        options,why=retreat_choices(scene([(2.1,2.)]),(3.,2.),nearest=True,
            surface=S(at_map=lambda *args:0),free_sweep=True)
        self.assertFalse(options);self.assertEqual(why,[{'reason':'initial_body_not_clear'}])


if __name__=='__main__':unittest.main()
