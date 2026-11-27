import math
import pathlib
import unittest
import yaml
from go1_navigation.motion import SafeAccelerationRamp

ROOT=pathlib.Path(__file__).resolve().parents[1]


class RampTests(unittest.TestCase):
    def test_start_uses_simulation_time_acceleration(self):
        ramp=SafeAccelerationRamp((.15,.1,.4))
        self.assertEqual(ramp.step(0.,(.4,0.,0.)),(0.,0.,0.))
        out=ramp.step(.05,(.4,0.,0.))
        self.assertAlmostEqual(out[0],.0075)
        for i in range(2,61):out=ramp.step(i*.05,(.4,0.,0.))
        self.assertAlmostEqual(out[0],.4)

    def test_repeated_wall_callbacks_cannot_accelerate_paused_simulation(self):
        ramp=SafeAccelerationRamp();ramp.step(10.,(.4,0.,0.))
        for i in range(100):self.assertEqual(ramp.step(10.,(.4,0.,0.)),(0.,0.,0.))

    def test_explicit_stop_is_immediate(self):
        ramp=SafeAccelerationRamp();ramp.step(0.,(.4,.1,.2))
        ramp.step(.1,(.4,.1,.2))
        self.assertEqual(ramp.step(.11,(0.,0.,0.)),(0.,0.,0.))

    def test_gate_stop_and_resume_start_from_zero(self):
        ramp=SafeAccelerationRamp();ramp.step(0.,(.4,0.,0.));ramp.step(.1,(.4,0.,0.))
        self.assertEqual(ramp.step(.15,(.4,0.,0.),enabled=False),(0.,0.,0.))
        self.assertAlmostEqual(ramp.step(.2,(.4,0.,0.))[0],.0075)

    def test_slowdown_and_sign_change_do_not_hold_old_command(self):
        ramp=SafeAccelerationRamp((1.,1.,1.));ramp.step(0.,(.4,.1,.2))
        for i in range(1,6):ramp.step(.1*i,(.4,.1,.2))
        out=ramp.step(.55,(.04,.01,.02))
        self.assertAlmostEqual(out[0],.04)
        out=ramp.step(.6,(-.08,0.,0.))
        self.assertLessEqual(out[0],0.);self.assertGreaterEqual(out[0],-.05-1e-9)

    def test_checked_twist_curvature_and_direction_are_preserved(self):
        ramp=SafeAccelerationRamp();target=(.4,-.12,.3)
        ramp.step(0.,target);out=ramp.step(.05,target)
        gain=out[0]/target[0]
        self.assertGreater(gain,0.);self.assertLessEqual(gain,1.)
        for a,b in zip(out,target):self.assertAlmostEqual(a,b*gain)

    def test_large_clock_jump_cannot_create_speed_jump(self):
        ramp=SafeAccelerationRamp();ramp.step(0.,(.4,0.,0.))
        self.assertAlmostEqual(ramp.step(100.,(.4,0.,0.))[0],.015)
        self.assertEqual(ramp.step(1.,(.4,0.,0.)),(0.,0.,0.))

    def test_invalid_target_stops(self):
        ramp=SafeAccelerationRamp();ramp.step(0.,(.1,0.,0.))
        self.assertEqual(ramp.step(.1,(float('nan'),0.,0.)),(0.,0.,0.))

    def test_small_alternating_yaw_corrections_do_not_restart_forward_ramp(self):
        ramp=SafeAccelerationRamp((.3,.1,.4));ramp.step(0.,(.2,0.,0.))
        for i in range(1,101):ramp.step(i*.0225,(.2,0.,0.))
        for i in range(101,301):
            target=(.2,0.,.02 if i%2 else -.02)
            out=ramp.step(i*.0225,target)
            self.assertAlmostEqual(out[0],.2)
            self.assertAlmostEqual(out[2],target[2])

    def test_small_lateral_sign_changes_keep_forward_progress(self):
        ramp=SafeAccelerationRamp((.3,.1,.4));ramp.step(0.,(.2,0.,0.))
        for i in range(1,101):ramp.step(i*.0225,(.2,0.,0.))
        for i in range(101,301):
            target=(.2,.025 if i%2 else -.025,.02 if i%2 else -.02)
            out=ramp.step(i*.0225,target)
            self.assertGreater(out[0],.19)
            gain=out[0]/target[0]
            for actual,requested in zip(out,target):
                self.assertAlmostEqual(actual,requested*gain)

    def test_translation_reversal_cannot_inherit_forward_speed(self):
        ramp=SafeAccelerationRamp((.3,.1,.4));ramp.step(0.,(.3,0.,0.))
        for i in range(1,61):ramp.step(i*.05,(.3,0.,0.))
        self.assertAlmostEqual(ramp.step(3.05,(-.3,0.,0.))[0],-.015)

    def test_in_place_rotation_has_angular_acceleration_cap(self):
        ramp=SafeAccelerationRamp((.3,.1,.4));ramp.step(0.,(0.,0.,.3))
        self.assertAlmostEqual(ramp.step(.05,(0.,0.,.3))[2],.02)
        self.assertAlmostEqual(ramp.step(.1,(0.,0.,-.3))[2],-.02)

    def test_lateral_start_uses_lateral_acceleration_limit(self):
        ramp=SafeAccelerationRamp((.3,.1,.4));ramp.step(0.,(0.,.1,0.))
        self.assertAlmostEqual(ramp.step(.05,(0.,.1,0.))[1],.005)

    def test_safety_stop_after_corrections_is_still_immediate(self):
        ramp=SafeAccelerationRamp((.3,.1,.4));ramp.step(0.,(.3,.02,.1))
        for i in range(1,61):ramp.step(i*.05,(.3,.02,.1))
        self.assertEqual(ramp.step(3.05,(0.,0.,0.)),(0.,0.,0.))


class HolonomicConfiguration(unittest.TestCase):
    def test_controller_smoother_and_guard_agree(self):
        nav=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']
        ctrl=nav['controller_server']['ros__parameters']['FollowPath']
        sm=nav['velocity_smoother']['ros__parameters']
        guard=yaml.safe_load((ROOT/'src/go1_navigation/config/mission.yaml').read_text())['go1_t5_command_guard']['ros__parameters']
        self.assertEqual(ctrl['plugin'],'nav2_rotation_shim_controller::RotationShimController');self.assertEqual(ctrl['primary_controller'],'dwb_core::DWBLocalPlanner')
        self.assertEqual(ctrl['max_vel_x'],.60)
        self.assertEqual(ctrl['min_vel_x'],0.)
        self.assertLess(nav['controller_server']['ros__parameters']['RecoveryFollowPath']['min_vel_x'],0.)
        self.assertEqual(ctrl['max_speed_xy'],.60)
        self.assertGreater(ctrl['max_vel_y'],0.);self.assertLess(ctrl['min_vel_y'],0.)
        self.assertLessEqual(ctrl['max_vel_y'],sm['max_velocity'][1])
        self.assertLessEqual(ctrl['max_vel_y'],guard['max_lateral_mps'])
        self.assertEqual(ctrl['max_vel_x'],sm['max_velocity'][0])
        self.assertEqual(ctrl['max_vel_x'],guard['max_linear_mps'])
        self.assertEqual(sm['min_velocity'][0],-guard['max_reverse_mps'])
        self.assertEqual(guard['max_reverse_mps'],.30)
        self.assertEqual(ctrl['max_vel_theta'],.5)
        self.assertEqual(ctrl['max_vel_theta'],sm['max_velocity'][2])
        self.assertEqual(ctrl['max_vel_theta'],guard['max_angular_radps'])
        self.assertEqual(ctrl['acc_lim_y'],guard['max_accel_y_mps2'])
        self.assertEqual(ctrl['acc_lim_x'],guard['max_accel_x_mps2'])
        self.assertEqual(sm['max_accel'][0],guard['max_accel_x_mps2'])
        self.assertEqual(guard['max_accel_x_mps2'],.3)

    def test_soft_path_heading_and_unconstrained_side_recovery_keep_full_footprint(self):
        nav=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']
        ctrl=nav['controller_server']['ros__parameters']['FollowPath']
        self.assertIn('ObstacleFootprint',ctrl['critics'])
        self.assertIn('RotateToGoal',ctrl['critics'])
        self.assertIn('PathAlign',ctrl['critics']);self.assertNotIn('GoalAlign',ctrl['critics'])
        self.assertEqual(ctrl['PathAlign.forward_point_distance'],.2)
        self.assertGreater(ctrl['PathAlign.scale'],0.)
        self.assertLess(ctrl['Twirling.scale'],2.)
        recovery=nav['controller_server']['ros__parameters']['RecoveryFollowPath']
        self.assertNotIn('PathAlign',recovery['critics'])
        self.assertNotIn('GoalAlign',recovery['critics'])
        # The recovery envelope encloses both preserved geometries, even if their margins differ.
        cm=nav['collision_monitor']['ros__parameters']
        footprint=nav['local_costmap']['local_costmap']['ros__parameters']
        raw=yaml.safe_load(footprint['footprint'])
        padding=footprint['footprint_padding']
        hx=max(abs(p[0]) for p in raw)+padding
        hy=max(abs(p[1]) for p in raw)+padding
        from go1_navigation.route_geometry import effective_body_size
        half=effective_body_size(nav,hx,hy)
        self.assertGreaterEqual(half[0],max(abs(x) for x in cm['StopZone']['points'][0::2]))
        self.assertGreaterEqual(half[1],max(abs(y) for y in cm['StopZone']['points'][1::2]))
        self.assertEqual(cm['SlowZone']['action_type'],'approach')
        self.assertEqual(cm['SlowZone']['footprint_topic'],'/t5_nav/local_costmap/published_footprint')
        self.assertTrue(cm['base_shift_correction'])
