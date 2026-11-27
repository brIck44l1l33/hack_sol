"""Source-contract checks and command guard callback tests, without a ROS runtime."""
import ast
import json
from collections import Counter
import importlib
import math
import pathlib
import sys
import types
import unittest
from types import SimpleNamespace as S
from unittest.mock import patch
import yaml

ROOT=pathlib.Path(__file__).resolve().parents[1]


class Contract(unittest.TestCase):
    def test_no_assignments_to_read_only_ros_node_properties(self):
        # Public read-only descriptors of rclpy.node.Node in Humble.
        reserved={'publishers','subscriptions','clients','services','timers','guards',
                  'waitables','context','default_callback_group'}
        for package in ('go1_navigation','go1_aruco'):
            for path in (ROOT/'src'/package/package).glob('*.py'):
                tree=ast.parse(path.read_text())
                for node in ast.walk(tree):
                    if isinstance(node,ast.Attribute) and isinstance(node.ctx,ast.Store):
                        if isinstance(node.value,ast.Name) and node.value.id=='self':
                            self.assertNotIn(node.attr,reserved,(str(path),node.lineno))

    def test_t4_does_not_launch_t5(self):
        code=(ROOT/'src/go1_bringup/launch/t4.launch.py').read_text()
        self.assertNotIn('go1_navigation',code);self.assertIn('go1_odometry',code)

    def test_public_action_and_private_nav2_action(self):
        launch=(ROOT/'src/go1_navigation/launch/t5_navigation.launch.py').read_text()
        manager=(ROOT/'src/go1_navigation/go1_navigation/mission.py').read_text()
        self.assertIn("namespace=('/t5_nav' if package.startswith('nav2_') else '/')",launch)
        self.assertIn("NavigateToPose,'/t5_nav/navigate_to_pose'",manager)
        self.assertIn("ComputePathToPose,'/t5_nav/compute_path_to_pose'",manager)
        self.assertNotIn("('navigate_to_pose','/t5/nav_to_pose')",launch)
        self.assertIn("NavigateToPose,'/navigate_to_pose'",manager)
        self.assertNotIn('ground_truth',manager)

    def test_no_rviz_or_goal_sender_in_participant_launch(self):
        for p in (ROOT/'src').rglob('*t5*.py'):
            s=p.read_text();self.assertNotIn("executable='rviz2'",s);self.assertNotIn('goal.py',s)

    def test_nav2_uses_trunk_and_public_odom(self):
        config=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']
        self.assertEqual(config['bt_navigator']['ros__parameters']['robot_base_frame'],'trunk')
        self.assertEqual(config['controller_server']['ros__parameters']['odom_topic'],'/odom')
        self.assertFalse(config['planner_server']['ros__parameters']['GridBased']['allow_unknown'])
        for name in ('local_costmap','global_costmap'):
            self.assertEqual(config[name][name]['ros__parameters']['robot_base_frame'],'trunk')

    def test_only_guard_publishes_public_cmd_vel(self):
        found=[]
        for p in (ROOT/'src/go1_navigation').rglob('*.py'):
            tree=ast.parse(p.read_text())
            for n in ast.walk(tree):
                if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr=='create_publisher':
                    if len(n.args)>1 and isinstance(n.args[1],ast.Constant) and n.args[1].value=='/cmd_vel':found.append(p.name)
        self.assertEqual(found,['command_guard.py'])

    def test_external_diagnostics_are_excluded_from_runtime_image(self):
        docker=(ROOT/'docker/Dockerfile').read_text()
        self.assertNotIn('COPY --chown=ros tools',docker)
        self.assertNotIn('COPY --chown=ros diagnostics',docker)
        self.assertTrue((ROOT/'diagnostics/check_t5_motion.py').exists())
        for name in ('.dockerignore','docker/Dockerfile.dockerignore'):
            lines=(ROOT/name).read_text().splitlines()
            self.assertIn('diagnostics',lines);self.assertIn('tools',lines)



class Twist:
    def __init__(self):self.linear=S(x=0.,y=0.,z=0.);self.angular=S(x=0.,y=0.,z=0.)


class Guard(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Minimal message and Node doubles exercise the actual callback, not a duplicate implementation.
        modules={}
        for name in ('rclpy','rclpy.node','rclpy.executors','rclpy.qos','rclpy.time','tf2_ros','geometry_msgs','geometry_msgs.msg','nav_msgs','nav_msgs.msg','sensor_msgs','sensor_msgs.msg','std_msgs','std_msgs.msg'):
            modules[name]=types.ModuleType(name)
        modules['rclpy.node'].Node=object
        modules['rclpy.time'].Time=object
        modules['tf2_ros'].TransformException=type('TransformException',(Exception,),{})
        modules['rclpy.executors'].ExternalShutdownException=type('ExternalShutdownException',(Exception,),{})
        for k in ('qos_profile_sensor_data','QoSProfile','ReliabilityPolicy','DurabilityPolicy'):setattr(modules['rclpy.qos'],k,object)
        modules['geometry_msgs.msg'].Twist=Twist
        modules['geometry_msgs.msg'].PolygonStamped=object
        modules['nav_msgs.msg'].Odometry=object
        for k in ('LaserScan','Imu','PointCloud2'):setattr(modules['sensor_msgs.msg'],k,object)
        modules['std_msgs.msg'].Bool=object;modules['std_msgs.msg'].String=lambda **kw:S(**kw)
        cls.stub_modules=modules
        with patch.dict(sys.modules,modules):
            cls.module=importlib.import_module('go1_navigation.command_guard')

    def setUp(self):
        context=patch.dict(sys.modules,self.stub_modules);context.start();self.addCleanup(context.stop)
        self.n=self.module.CommandGuard.__new__(self.module.CommandGuard)
        self.n.mission=True;self.n.mission_sim=10.;self.n.ready=True;self.n.upright=True
        self.n.command=Twist();self.n.command.linear.x=.4;self.n.command.angular.z=.7
        self.n.received_sim=self.n.odom=self.n.scan=self.n.imu=self.n.depth=10.
        self.n.previous_sim=9.9;self.n.last_wall=0.;self.n.max_linear=.2;self.n.max_angular=.35
        from go1_navigation.motion import SafeAccelerationRamp
        self.n.require_camera_health=True;self.n.max_camera_age=.4
        self.n.camera_stamps={p:10. for p in ('/camera','/camera_chin','/camera_left','/camera_right','/camera_rearDown')}
        self.n.health_sim=self.n.footprint_sim=self.n.mode_sim=10.;self.n.motion_mode='normal'
        self.n.recovery_clear=False;self.n.recovery_clear_stamp=-1.;self.n.forward_mode_start=-1.;self.n.corner_mode_start=-1.;self.n.recovery_clear_mode=''
        self.n.max_reverse=.08;self.n.max_lateral=.12
        self.n.max_recovery_linear=.1;self.n.max_recovery_angular=.2;self.n.max_corner_angular=.3
        self.n.ramp=SafeAccelerationRamp((100.,100.,100.));self.n.ramp.last_time=9.9
        self.n.future_tolerance=.05;self.n.reason_counts=Counter()
        self.n.upstream=Twist();self.n.upstream_sim=10.
        self.n.last_gate_state=None;self.n.last_gate_log=-float('inf')
        self.n.get_logger=lambda:S(info=lambda _:None)
        self.details=[];self.n.diagnostics=S(publish=self.details.append)
        self.n.require_depth=True;self.n.get_clock=lambda:S(now=lambda:S(nanoseconds=10_000_000_000))
        self.output=[];self.n.pub=S(publish=self.output.append);self.n.status=S(publish=lambda _:None)

    def test_ready_motion_is_clamped(self):
        self.n.tick();self.assertEqual(self.output[-1].linear.x,.2);self.assertEqual(self.output[-1].angular.z,.35)

    def prepare_narrow(self):
        n=self.n;n.on_mode(S(data='narrow_passage'))
        n.get_clock=lambda:S(now=lambda:S(nanoseconds=10_050_000_000))
        n.recovery_clear=True;n.recovery_clear_stamp=10.;n.recovery_clear_mode='narrow_passage'
        command=Twist();command.linear.x=.15;command.linear.y=.02;command.angular.z=.2
        n.on_narrow_command(command)
        return n

    def test_narrow_motion_uses_owned_checked_channel_and_preserves_curvature(self):
        n=self.prepare_narrow();n.tick();out=self.output[-1]
        self.assertGreater(out.linear.x,0.)
        self.assertLessEqual(math.hypot(out.linear.x,out.linear.y),.100001)
        self.assertLessEqual(abs(out.linear.y),.025001);self.assertLessEqual(abs(out.angular.z),.150001)
        self.assertAlmostEqual(out.angular.z/out.linear.x,.2/.15)

    def test_narrow_channel_cannot_enable_normal_motion(self):
        n=self.n;n.received_sim=-1.;n.command=Twist()
        command=Twist();command.linear.x=.1;n.on_narrow_command(command);n.tick()
        self.assertEqual(self.output[-1].linear.x,0.);self.assertEqual(n.received_sim,-1.)

    def test_normal_monitor_cannot_replace_narrow_monitor_output(self):
        n=self.prepare_narrow();stopped=Twist();n.on_narrow_command(stopped)
        go=Twist();go.linear.x=.15;n.on_command(go);n.tick()
        self.assertEqual(self.output[-1].linear.x,0.)

    def test_narrow_motion_requires_fresh_proof_and_matching_mode(self):
        for stamp,mode in ((9.7,'narrow_passage'),(10.,'recovery_forward')):
            with self.subTest(stamp=stamp,mode=mode):
                n=self.prepare_narrow();n.recovery_clear_stamp=stamp;n.recovery_clear_mode=mode;n.tick()
                self.assertEqual(self.output[-1].linear.x,0.)

    def test_exit_from_narrow_clears_its_command_and_restores_normal_channel(self):
        n=self.prepare_narrow();n.on_mode(S(data='normal'));n.tick()
        self.assertEqual(self.output[-1].linear.x,0.);self.assertEqual(n.received_sim,-1.)
        go=Twist();go.linear.x=.1;n.on_command(go);n.tick()
        n.get_clock=lambda:S(now=lambda:S(nanoseconds=10_100_000_000));n.tick()
        self.assertGreater(self.output[-1].linear.x,0.)

    def test_narrow_mode_heartbeat_does_not_extend_time_limit(self):
        n=self.prepare_narrow();n.narrow_mode_start=1.;n.require_camera_health=False;n.require_depth=False
        n.get_clock=lambda:S(now=lambda:S(nanoseconds=27_000_000_000));n.previous_sim=26.9
        n.mode_sim=n.odom=n.scan=n.imu=n.mission_sim=n.received_sim=n.recovery_clear_stamp=27.
        n.on_mode(S(data='narrow_passage'));n.tick()
        self.assertEqual(self.output[-1].linear.x,0.);self.assertEqual(n.narrow_mode_start,1.)

    def prepare_alignment(self):
        n=self.n;n.on_mode(S(data='path_alignment'))
        n.get_clock=lambda:S(now=lambda:S(nanoseconds=10_050_000_000))
        n.recovery_clear=True;n.recovery_clear_stamp=10.;n.recovery_clear_mode='path_alignment'
        command=Twist();command.angular.z=.3;n.on_narrow_command(command)
        return n

    def test_alignment_guard_caps_rotation_and_does_not_allow_translation(self):
        n=self.prepare_alignment();n.tick();out=self.output[-1]
        self.assertAlmostEqual(out.angular.z,.15);self.assertEqual(out.linear.x,0.)
        n.command.linear.x=.01;n.tick();self.assertEqual(self.output[-1].angular.z,0.)

    def test_alignment_guard_requires_fresh_matching_rotation_proof(self):
        n=self.prepare_alignment();n.recovery_clear_mode='narrow_passage';n.tick()
        self.assertEqual(self.output[-1].angular.z,0.)
        n.recovery_clear_mode='path_alignment';n.recovery_clear_stamp=9.8;n.tick()
        self.assertEqual(self.output[-1].angular.z,0.)

    def test_alignment_cannot_take_commands_from_normal_monitor(self):
        n=self.prepare_alignment();n.command=Twist();go=Twist();go.angular.z=.3
        n.on_command(go);n.tick();self.assertEqual(self.output[-1].angular.z,0.)

    def test_lidar_mode_moves_with_all_cameras_and_depth_unavailable(self):
        self.n.require_depth=False;self.n.require_camera_health=False
        self.n.camera_stamps={};self.n.health_sim=self.n.depth=-1.
        self.n.tick();self.assertGreater(self.output[-1].linear.x,0.)

    def test_lidar_mode_stale_scan_stops_even_with_fresh_cameras(self):
        self.n.require_depth=False;self.n.require_camera_health=False;self.n.scan=8.
        self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)

    def test_invalid_imu_immediately_revokes_older_upright_sample(self):
        self.n.on_imu(S(orientation=S(x=0.,y=0.,z=0.,w=0.),orientation_covariance=[0.]*9))
        self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)
        self.assertFalse(self.n.upright)

    def test_unusable_lidar_scan_revokes_freshness_and_stops(self):
        self.n.require_depth=False;self.n.require_camera_health=False
        scan=S(header=S(frame_id='laser',stamp=S(sec=10,nanosec=0)),
               angle_min=-math.pi,angle_increment=2*math.pi/720,
               range_min=.1,range_max=10.,ranges=[float('nan')]*720)
        self.n.on_guard_scan(scan);self.n.tick()
        self.assertEqual(self.output[-1].linear.x,0.)
        self.assertEqual(self.n.scan_validation,'scan_coverage_unproven')
        scan.ranges=[float('inf')]*720
        self.n.get_clock=lambda:S(now=lambda:S(nanoseconds=10_050_000_000))
        self.n.on_guard_scan(scan);self.n.tick()
        self.assertGreater(self.output[-1].linear.x,0.)

    def test_missing_depth_stops(self):
        self.n.depth=8.;self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)

    def test_finished_mission_stops(self):
        self.n.mission=False;self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)

    def test_stale_command_stops(self):
        self.n.received_sim=9.;self.n.tick();self.assertEqual(self.output[-1].angular.z,0.)

    def test_flipped_robot_stops(self):
        self.n.upright=False;self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)

    def test_clock_backwards_stops(self):
        self.n.previous_sim=11.;self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)

    def test_sensor_just_ahead_of_clock_does_not_generate_spurious_stop(self):
        self.n.scan=10.02;self.n.imu=10.03;self.n.odom=10.01;self.n.depth=10.04
        self.n.tick();self.assertEqual(self.output[-1].linear.x,.2)

    def test_large_future_sensor_timestamp_still_stops(self):
        self.n.scan=10.2;self.n.tick()
        self.assertEqual(self.output[-1].linear.x,0.)
        self.assertIn('scan_future',__import__('json').loads(self.details[-1].data)['reasons'])

    def test_clock_reset_invalidates_all_old_epoch_samples(self):
        self.n.previous_sim=11.;self.n.tick()
        self.assertEqual(self.n.received_sim,-1.)
        self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)

    def test_collision_monitor_zero_is_never_overridden(self):
        self.n.command=Twist();self.n.upstream.linear.x=.2
        self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)
        self.assertEqual(__import__('json').loads(self.details[-1].data)['origin'],
                         'checked_zero_after_nonzero_smoothed')

    def test_invalid_upstream_sample_does_not_crash_diagnostics(self):
        command=Twist();command.linear.x=float('nan')
        self.n.on_upstream(command);self.n.tick()
        self.assertTrue(self.details)
        self.assertEqual(self.n.upstream_sim,-1.)

    def test_invalid_command_cannot_leave_previous_motion_running(self):
        command=Twist();command.linear.x=float('nan')
        self.n.on_command(command);self.n.tick()
        self.assertEqual(self.output[-1].linear.x,0.)

    def test_sideways_command_is_preserved(self):
        self.n.command=Twist();self.n.command.linear.y=.10
        self.n.tick();self.assertAlmostEqual(self.output[-1].linear.y,.10)
        self.assertEqual(self.output[-1].linear.x,0.)

    def test_reverse_is_limited_without_changing_twist_direction(self):
        self.n.motion_mode='recovery_reverse'
        self.n.command=Twist();self.n.command.linear.x=-.4
        self.n.tick();self.assertAlmostEqual(self.output[-1].linear.x,-.08)
        self.assertAlmostEqual(self.output[-1].linear.y,0.)

    def test_diagonal_speed_is_limited_as_a_vector(self):
        import math
        self.n.command=Twist();self.n.command.linear.x=.2;self.n.command.linear.y=.12
        self.n.tick();out=self.output[-1]
        self.assertAlmostEqual(math.hypot(out.linear.x,out.linear.y),.2)
        self.assertAlmostEqual(out.linear.y/out.linear.x,.6)

    def test_lateral_motion_is_zeroed_on_safety_stop(self):
        self.n.command=Twist();self.n.command.linear.y=.1;self.n.upright=False
        self.n.tick();self.assertEqual(self.output[-1].linear.y,0.)

    def test_lateral_collision_stop_is_identified(self):
        import json
        self.n.command=Twist();self.n.upstream=Twist();self.n.upstream.linear.y=.1
        self.n.tick();self.assertEqual(self.output[-1].linear.y,0.)
        self.assertEqual(json.loads(self.details[-1].data)['origin'],'checked_zero_after_nonzero_smoothed')

    def test_normal_mode_rejects_reverse_even_with_fresh_inputs(self):
        import json
        self.n.command=Twist();self.n.command.linear.x=-.05
        self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)
        self.assertIn('reverse_not_authorized',json.loads(self.details[-1].data)['reasons'])

    def test_normal_reverse_stops_whole_twist_instead_of_clipping_curvature(self):
        self.n.max_reverse=.3;self.n.max_linear=.6
        self.n.command=Twist();self.n.command.linear.x=-.6
        self.n.command.linear.y=.12;self.n.command.angular.z=.2
        self.n.tick();out=self.output[-1]
        self.assertEqual(out.linear.x,0.)
        self.assertEqual(out.linear.y,0.)
        self.assertEqual(out.angular.z,0.)

    def test_normal_reverse_requires_fresh_rear_camera(self):
        import json
        self.n.command=Twist();self.n.command.linear.x=-.05
        self.n.camera_stamps['/camera_rearDown']=8.
        self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)
        self.assertIn('camera/camera_rearDown:stale',json.loads(self.details[-1].data)['reasons'])

    def test_straight_reverse_does_not_require_front_cameras(self):
        self.n.motion_mode='recovery_reverse'
        self.n.command=Twist();self.n.command.linear.x=-.05
        self.n.camera_stamps['/camera']=8.;self.n.camera_stamps['/camera_chin']=8.
        self.n.tick();self.assertAlmostEqual(self.output[-1].linear.x,-.05)

    def test_normal_reverse_does_not_override_collision_monitor_stop(self):
        self.n.command=Twist();self.n.upstream=Twist();self.n.upstream.linear.x=-.1
        self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)

    def test_idle_still_rejects_reverse(self):
        import json
        self.n.motion_mode='idle';self.n.command=Twist();self.n.command.linear.x=-.05
        self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)
        self.assertIn('reverse_not_authorized',json.loads(self.details[-1].data)['reasons'])

    def test_lateral_recovery_caps_vector_speed_and_preserves_checked_twist(self):
        self.n.motion_mode='recovery_lateral';self.n.command=Twist()
        self.n.command.linear.x=.2;self.n.command.linear.y=.12;self.n.command.angular.z=.3
        self.n.tick();out=self.output[-1]
        self.assertAlmostEqual(math.hypot(out.linear.x,out.linear.y),.1)
        gain=out.linear.x/.2
        self.assertAlmostEqual(out.linear.y,.12*gain)
        self.assertAlmostEqual(out.angular.z,.3*gain)

    def test_lateral_recovery_requires_fresh_side_camera(self):
        self.n.motion_mode='recovery_lateral';self.n.command=Twist();self.n.command.linear.y=.1
        self.n.camera_stamps['/camera_left']=8.
        self.n.tick();self.assertEqual(self.output[-1].linear.y,0.)

    def test_new_recovery_mode_invalidates_old_normal_command(self):
        self.n.on_mode(S(data='recovery_lateral'))
        self.assertEqual(self.n.motion_mode,'recovery_lateral')
        self.assertEqual(self.n.received_sim,-1.)
        self.assertEqual(self.n.command.linear.x,0.)

    def test_recovery_mode_rejects_leftover_forward_command(self):
        import json
        self.n.motion_mode='recovery_reverse'
        self.n.command=Twist();self.n.command.linear.x=.1
        self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)
        self.assertIn('recovery_command_direction',json.loads(self.details[-1].data)['reasons'])

    def test_sideways_motion_requires_correct_side_camera(self):
        import json
        self.n.command=Twist();self.n.command.linear.y=.1
        self.n.camera_stamps['/camera_left']=8.
        self.n.tick();self.assertEqual(self.output[-1].linear.y,0.)
        self.assertIn('camera/camera_left:stale',json.loads(self.details[-1].data)['reasons'])

    def test_forward_motion_does_not_depend_on_rear_camera(self):
        self.n.command=Twist();self.n.command.linear.x=.1
        self.n.camera_stamps['/camera_rearDown']=8.
        self.n.tick();self.assertGreater(self.output[-1].linear.x,0.)

    def test_rotation_requires_all_camera_sectors(self):
        self.n.command=Twist();self.n.command.angular.z=.2
        self.n.camera_stamps['/camera_rearDown']=8.
        self.n.tick();self.assertEqual(self.output[-1].angular.z,0.)

    def test_no_costmap_footprint_no_motion(self):
        self.n.footprint_sim=-1.;self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)

    def test_mode_change_invalidates_previous_command(self):
        self.n.on_mode(S(data='recovery_reverse'))
        self.assertEqual(self.n.received_sim,-1.)
        self.assertEqual(self.n.command.linear.x,0.)

    def test_corner_turn_rejects_any_translation(self):
        self.n.motion_mode='corner_turn';self.n.command=Twist()
        self.n.command.linear.x=.01;self.n.command.angular.z=.2
        self.n.tick();self.assertEqual(self.output[-1].angular.z,0.)
        self.assertIn('corner_turn_translation',self.details[-1].data)

    def test_corner_turn_has_separate_angular_limit(self):
        self.n.motion_mode='corner_turn';self.n.command=Twist();self.n.command.angular.z=.5
        self.n.tick();self.assertAlmostEqual(self.output[-1].angular.z,.3)

    def test_corner_positioning_caps_total_translation(self):
        self.n.motion_mode='corner_positioning';self.n.command=Twist()
        self.n.command.linear.x=.1;self.n.command.linear.y=.1
        self.n.tick();out=self.output[-1]
        self.assertAlmostEqual(math.hypot(out.linear.x,out.linear.y),.1)

    def forward_mode(self):
        self.n.motion_mode='recovery_forward';self.n.command=Twist();self.n.command.linear.x=.3
        self.n.recovery_clear=True;self.n.recovery_clear_stamp=10.;self.n.forward_mode_start=9.;self.n.recovery_clear_mode='recovery_forward'

    def test_forward_mode_requires_fresh_clearance_and_caps_speed(self):
        self.forward_mode();self.n.tick();self.assertAlmostEqual(self.output[-1].linear.x,.1)
        self.n.recovery_clear_stamp=9.8;self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)
        self.assertIn('recovery_clearance_stale',self.details[-1].data if len(self.details)>1 else str(self.n.reason_counts))

    def test_forward_permission_revocation_and_time_limit_stop(self):
        self.forward_mode();self.n.recovery_clear=False;self.n.tick()
        self.assertEqual(self.output[-1].linear.x,0.);self.assertIn('forward_space_not_proven',self.n.reason_counts)
        self.n.recovery_clear=True;self.n.forward_mode_start=6.;self.n.tick()
        self.assertEqual(self.output[-1].linear.x,0.);self.assertIn('forward_recovery_time_limit',self.n.reason_counts)

    def test_forward_recovery_does_not_allow_sideways_rotation_or_reverse(self):
        for values in ((-.1,0.,0.),(.1,.01,0.),(.1,0.,.01)):
            self.forward_mode();self.n.command.linear.x,self.n.command.linear.y,self.n.command.angular.z=values
            self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)
            self.assertIn('forward_recovery_direction',self.n.reason_counts)

    def test_mode_heartbeat_cannot_extend_forward_lease(self):
        self.n.on_mode(S(data='recovery_forward'));start=self.n.forward_mode_start
        self.n.get_clock=lambda:S(now=lambda:S(nanoseconds=12_000_000_000))
        self.n.on_mode(S(data='recovery_forward'))
        self.assertEqual(self.n.forward_mode_start,start)

    def test_invalid_clearance_message_revokes_permission(self):
        for value in ('{}','{"clear": "true", "stamp_sim_s": 10}',
                      '{"clear": true, "stamp_sim_s": "10"}'):
            self.forward_mode();self.n.on_recovery_clearance(S(data=value))
            self.assertFalse(self.n.recovery_clear);self.assertEqual(self.n.recovery_clear_stamp,-1.)

    def test_forward_mode_has_hard_tenth_metre_speed_cap_even_with_looser_recovery_setting(self):
        self.forward_mode();self.n.max_recovery_linear=.3
        self.n.tick();self.assertAlmostEqual(self.output[-1].linear.x,.1)



    def test_coupled_mode_requires_matching_fresh_lease(self):
        self.n.motion_mode='corner_maneuver';self.n.corner_mode_start=9.
        self.n.recovery_clear=True;self.n.recovery_clear_stamp=10.
        self.n.recovery_clear_mode='recovery_forward'
        self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)
        self.n.recovery_clear_mode='corner_maneuver';self.n.tick()
        self.assertLessEqual(math.hypot(self.output[-1].linear.x,self.output[-1].linear.y),.15)
        self.n.recovery_clear_stamp=9.8;self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)

    def test_checked_local_path_cannot_replace_zero_collision_monitor_command(self):
        self.n.motion_mode='corner_maneuver';self.n.corner_mode_start=9.
        self.n.recovery_clear=True;self.n.recovery_clear_stamp=10.;self.n.recovery_clear_mode='corner_maneuver'
        self.n.command=Twist();self.n.upstream.linear.x=.1
        self.n.tick()
        self.assertEqual((self.output[-1].linear.x,self.output[-1].linear.y,self.output[-1].angular.z),(0.,0.,0.))
        self.assertEqual(json.loads(self.details[-1].data)['reasons'],[])

    def test_coupled_mode_requires_rear_camera_and_has_nonrenewable_time_limit(self):
        self.n.motion_mode='corner_maneuver';self.n.corner_mode_start=9.
        self.n.recovery_clear=True;self.n.recovery_clear_stamp=10.;self.n.recovery_clear_mode='corner_maneuver'
        self.n.camera_stamps['/camera_rearDown']=8.;self.n.tick()
        self.assertEqual(self.output[-1].linear.x,0.)
        self.n.camera_stamps['/camera_rearDown']=10.;self.n.corner_mode_start=-11.
        self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)
        self.assertIn('corner_maneuver_time_limit',self.n.reason_counts)

    def test_mode_heartbeat_cannot_extend_corner_lease(self):
        self.n.on_mode(S(data='corner_maneuver'));first=self.n.corner_mode_start
        self.n.on_mode(S(data='corner_maneuver'))
        self.assertEqual(self.n.corner_mode_start,first)


    def setup_exit(self):
        from go1_navigation.egress_runtime import Raster
        from test_t5_frontiers import message
        import numpy as np
        n=self.n;n.egress_enabled=True;n.motion_mode='recovery_exit'
        n.exit_mode_start=9.9;n.exit_request=None;n.exit_received=-1.;n.exit_active_id=None
        n.exit_origin=None;n.exit_authorized=None;n.exit_started=-1.;n.exit_diag_id=None
        n.exit_result={};n.exit_request_seq=-1;n.exit_used_ids=set();n.last_native_stop=9.9
        n.command=Twist();n.upstream=Twist();n.received_sim=-1.
        self.exit_status=[];n.exit_status_pub=S(publish=lambda msg:self.exit_status.append(json.loads(msg.data)))
        scene={'pose':(2.,2.,0.),'half':(.385,.245),'map_from_odom':(0.,0.,0.),
            'grid':Raster(message(np.zeros((100,100),dtype=int),.05)),
            'points':np.array([[2.333,1.762],[2.351,1.756]])}
        request={'lease_id':'a'*32,'sequence':1,'stamp_sim_s':10.,'active':True,
                 'origin':[2.,2.,0.],'delta':[0.,.1]}
        n.on_exit_request(S(data=json.dumps(request)))
        return scene,request

    def test_lidar_exit_uses_independent_geometry_without_cameras_when_native_command_is_zero(self):
        scene,req=self.setup_exit()
        self.n.require_depth=False;self.n.require_camera_health=False
        self.n.depth=-1.;self.n.camera_stamps={}
        with patch('go1_navigation.egress_runtime.live_scene',return_value=(scene,'ready')):self.n.tick()
        self.assertGreater(self.output[-1].linear.y,0.)
        self.assertLessEqual(self.output[-1].linear.y,.05);self.assertEqual(self.output[-1].angular.z,0.)
        self.assertEqual(self.n.command.linear.y,0.);self.assertTrue(self.exit_status[-1]['accepted'])

    def unchecked_fixture(self):
        scene,req=self.setup_exit();self.n.unchecked_reverse_on_stall=True
        req.update(unchecked_reverse=True,delta=[-.1,0.],sequence=2)
        self.n.on_exit_request(S(data=json.dumps(req)))
        return req

    def test_unchecked_reverse_bypasses_monitor_zero_scan_depth_cameras_and_odom(self):
        req=self.unchecked_fixture()
        self.n.scan=self.n.depth=self.n.odom=-1.;self.n.camera_stamps={};self.n.health_sim=-1.
        with patch('go1_navigation.egress_runtime.live_scene',side_effect=AssertionError('No scene check in requested mode')):
            self.n.tick()
        self.assertLess(self.output[-1].linear.x,0.)
        self.assertEqual(self.output[-1].linear.y,0.);self.assertEqual(self.output[-1].angular.z,0.)
        self.assertTrue(self.exit_status[-1]['accepted'])

    def test_unchecked_reverse_heartbeat_cannot_extend_two_second_limit(self):
        req=self.unchecked_fixture();self.n.tick()
        for now in (11.,12.,12.5):
            self.n.get_clock=lambda now=now:S(now=lambda:S(nanoseconds=round(now*1e9)))
            self.n.mission_sim=self.n.imu=now;self.n.on_mode(S(data='recovery_exit'))
            req.update(sequence=req['sequence']+1,stamp_sim_s=now)
            self.n.on_exit_request(S(data=json.dumps(req)));self.n.tick()
            if now==11.:self.assertLess(self.output[-1].linear.x,0.)
            else:self.assertEqual(self.output[-1].linear.x,0.)
        self.assertIn('unchecked_reverse_duration_reached',self.n.reason_counts)

    def test_unchecked_reverse_keeps_ready_and_imu_stop(self):
        self.unchecked_fixture();self.n.ready=False;self.n.tick()
        self.assertEqual(self.output[-1].linear.x,0.)
        self.n.ready=True;self.n.upright=False;self.n.tick()
        self.assertEqual(self.output[-1].linear.x,0.)

    def test_unchecked_reverse_stale_request_or_inactive_mission_stops_immediately(self):
        self.unchecked_fixture();self.n.tick()
        self.n.mission=False;self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)
        self.n.mission=True;self.n.exit_received=9.8;self.n.tick()
        self.assertEqual(self.output[-1].linear.x,0.)
        self.assertIn('exit_request_missing_or_stale',self.n.reason_counts)

    def test_unchecked_history_return_uses_odom_and_allows_bounded_turning(self):
        from go1_navigation.retreat_trail import RetreatTrail
        self.unchecked_fixture();self.n.unchecked_reverse_use_history=True
        self.n.retreat_trail=RetreatTrail()
        self.n.retreat_trail.add((1.8,2.,0.));self.n.retreat_trail.add((2.,2.,0.))
        self.n.latest_odom_pose=(2.,2.,.2)
        self.n.scan=self.n.depth=-1.;self.n.camera_stamps={};self.n.health_sim=-1.
        with patch('go1_navigation.egress_runtime.live_scene',side_effect=AssertionError('No obstacle admission')):
            self.n.tick()
        self.assertLess(self.output[-1].linear.x,0.)
        self.assertLess(self.output[-1].angular.z,0.)
        self.assertLessEqual(abs(self.output[-1].angular.z),.2)
        self.assertEqual(self.n.exit_result['return_mode'],'odom_trail')

    def test_lost_odom_discards_an_uncertain_return_history_on_stop(self):
        from go1_navigation.retreat_trail import RetreatTrail
        self.unchecked_fixture();self.n.unchecked_reverse_use_history=True
        self.n.retreat_trail=RetreatTrail()
        self.n.retreat_trail.add((1.8,2.,0.));self.n.retreat_trail.add((2.,2.,0.))
        self.n.latest_odom_pose=(2.,2.,0.);self.n.tick()
        self.n.latest_odom_pose=None;self.n.on_mode(S(data='idle'))
        self.assertEqual(self.n.retreat_trail.points,[])

    def test_history_return_stops_when_odom_or_history_is_unavailable(self):
        from go1_navigation.retreat_trail import RetreatTrail
        self.unchecked_fixture();self.n.unchecked_reverse_use_history=True
        self.n.retreat_trail=RetreatTrail();self.n.latest_odom_pose=(2.,2.,0.)
        self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)
        self.assertIn('return_history_missing',self.n.reason_counts)
        self.n.odom=-1.;self.n.tick()
        self.assertIn('return_odom_not_fresh',self.n.reason_counts)

    def test_public_odom_history_records_only_executed_normal_movement(self):
        from go1_navigation.retreat_trail import RetreatTrail
        self.n.retreat_trail=RetreatTrail();self.n.latest_odom_pose=None;self.n.odom=-1.
        msg=S(header=S(frame_id='odom',stamp=S(sec=10,nanosec=0)),child_frame_id='trunk',
            pose=S(pose=S(position=S(x=2.,y=2.),orientation=S(x=0.,y=0.,z=0.,w=1.))))
        self.n.last_actual=(0.,0.,0.);self.n.last_actual_sim=10.
        self.n.on_guard_odom(msg);self.assertEqual(self.n.retreat_trail.points,[])
        msg.header.stamp.nanosec=1;self.n.last_actual=(.1,0.,0.)
        self.n.on_guard_odom(msg);self.assertEqual(len(self.n.retreat_trail.points),1)
        msg.header.stamp.nanosec=2;msg.pose.pose.position.x=2.1;self.n.motion_mode='recovery_exit'
        self.n.on_guard_odom(msg);self.assertEqual(len(self.n.retreat_trail.points),1)

    def test_unchecked_reverse_requires_explicit_guard_enable(self):
        self.unchecked_fixture();self.n.unchecked_reverse_on_stall=False;self.n.tick()
        self.assertEqual(self.output[-1].linear.x,0.)
        self.assertIn('unchecked_reverse_disabled',self.n.reason_counts)

    def test_unchecked_reverse_cannot_change_kind_or_token_during_pulse(self):
        req=self.unchecked_fixture();self.n.tick()
        req.update(unchecked_reverse=False,sequence=3)
        self.n.on_exit_request(S(data=json.dumps(req)));self.n.tick()
        self.assertEqual(self.output[-1].linear.x,0.)
        self.assertIn('exit_unchecked_mode_changed',self.n.reason_counts)
        req.update(unchecked_reverse=True,lease_id='b'*32,sequence=4)
        self.n.on_exit_request(S(data=json.dumps(req)));self.n.tick()
        self.assertEqual(self.output[-1].linear.x,0.)
        self.assertIn('exit_lease_changed',self.n.reason_counts)

    def test_normal_mode_still_requires_scan_after_an_unchecked_reverse(self):
        self.unchecked_fixture();self.n.tick();self.n.on_mode(S(data='normal'))
        self.n.scan=-1.;self.n.command=Twist();self.n.command.linear.x=.1;self.n.received_sim=10.
        self.n.tick();self.assertEqual(self.output[-1].linear.x,0.)
        self.assertIn('scan_missing',self.n.reason_counts)

    def test_lateral_release_guard_accepts_receding_reported_depth(self):
        import numpy as np
        scene,req=self.setup_exit();scene['points']=np.array([[2.30,2.245-.0360944498]])
        req.update(delta=[0.,-.1],lateral_release=True,sequence=2)
        self.n.on_exit_request(S(data=json.dumps(req)))
        with patch('go1_navigation.egress_runtime.live_scene',return_value=(scene,'ready')):self.n.tick()
        self.assertLess(self.output[-1].linear.y,0.)
        self.assertGreaterEqual(self.output[-1].linear.y,-.05)
        self.assertTrue(self.exit_status[-1]['accepted'])

    def test_lateral_release_cannot_change_lease_type_after_acceptance(self):
        scene,req=self.setup_exit()
        with patch('go1_navigation.egress_runtime.live_scene',return_value=(scene,'ready')):
            self.n.tick();req.update(lateral_release=True,sequence=2)
            self.n.on_exit_request(S(data=json.dumps(req)));self.n.tick()
        self.assertEqual(self.output[-1].linear.y,0.)
        self.assertIn('exit_release_mode_changed',self.n.reason_counts)

    def test_lateral_release_stops_for_new_obstacle(self):
        import numpy as np
        scene,req=self.setup_exit();scene['points']=np.array([[2.30,2.245-.0360944498]])
        req.update(delta=[0.,-.1],lateral_release=True,sequence=2)
        self.n.on_exit_request(S(data=json.dumps(req)))
        with patch('go1_navigation.egress_runtime.live_scene',return_value=(scene,'ready')):
            self.n.tick();scene['points']=np.r_[scene['points'],[[2.,1.70]]];self.n.tick()
        self.assertEqual(self.output[-1].linear.y,0.)

    def test_exit_keeps_shared_ready_and_sensor_checks(self):
        scene,req=self.setup_exit();self.n.ready=False
        with patch('go1_navigation.egress_runtime.live_scene',return_value=(scene,'ready')):self.n.tick()
        self.assertEqual(self.output[-1].linear.y,0.);self.assertFalse(self.exit_status[-1]['accepted'])

    def test_exit_new_obstacle_stops_even_with_a_valid_heartbeat(self):
        import numpy as np
        scene,req=self.setup_exit()
        with patch('go1_navigation.egress_runtime.live_scene',return_value=(scene,'ready')):
            self.n.tick();scene['points']=np.r_[scene['points'],[[2.,2.30]]];self.n.tick()
        self.assertEqual(self.output[-1].linear.y,0.)

    def test_exit_lease_refresh_cannot_extend_mode_deadline(self):
        scene,req=self.setup_exit();self.n.exit_mode_start=5.
        with patch('go1_navigation.egress_runtime.live_scene',return_value=(scene,'ready')):self.n.tick()
        self.assertEqual(self.output[-1].linear.y,0.);self.assertIn('exit_mode_timeout',self.n.reason_counts)

    def test_exit_stale_request_stops_and_normal_mode_never_uses_it(self):
        scene,req=self.setup_exit();self.n.exit_received=9.8
        with patch('go1_navigation.egress_runtime.live_scene',return_value=(scene,'ready')):self.n.tick()
        self.assertEqual(self.output[-1].linear.y,0.)
        self.n.motion_mode='normal';self.n.received_sim=10.;self.n.tick()
        self.assertEqual(self.output[-1].linear.y,0.)

    def test_exit_cancellation_ack_identifies_the_processed_sequence(self):
        scene,req=self.setup_exit()
        with patch('go1_navigation.egress_runtime.live_scene',return_value=(scene,'ready')):self.n.tick()
        req.update(sequence=2,active=False);self.n.on_exit_request(S(data=json.dumps(req)));self.n.tick()
        self.assertEqual(self.output[-1].linear.y,0.)
        self.assertEqual(self.exit_status[-1]['request_seq'],2);self.assertTrue(self.exit_status[-1]['stopped'])
        self.assertTrue(self.exit_status[-1]['terminal'])

    def test_exit_replay_and_mid_maneuver_token_change_are_rejected(self):
        scene,req=self.setup_exit()
        with patch('go1_navigation.egress_runtime.live_scene',return_value=(scene,'ready')):
            self.n.tick();req['lease_id']='b'*32;self.n.on_exit_request(S(data=json.dumps(req)));self.n.tick()
            self.assertEqual(self.output[-1].linear.y,0.)
            self.n.reset_exit_mode(10.);self.n.exit_mode_start=10.
            req['lease_id']='a'*32;self.n.on_exit_request(S(data=json.dumps(req)));self.n.tick()
        self.assertEqual(self.output[-1].linear.y,0.);self.assertIn('exit_lease_already_used',self.n.reason_counts)


    def test_exit_cannot_override_stale_depth_or_missing_side_camera(self):
        scene,req=self.setup_exit();self.n.depth=9.
        with patch('go1_navigation.egress_runtime.live_scene',return_value=(scene,'ready')):self.n.tick()
        self.assertEqual(self.output[-1].linear.y,0.)
        self.n.depth=10.;self.n.camera_stamps['/camera_left']=9.
        with patch('go1_navigation.egress_runtime.live_scene',return_value=(scene,'ready')):self.n.tick()
        self.assertEqual(self.output[-1].linear.y,0.)

    def test_exit_rejects_changed_target_or_slam_jump_mid_lease(self):
        scene,req=self.setup_exit()
        with patch('go1_navigation.egress_runtime.live_scene',return_value=(scene,'ready')):
            self.n.tick();req['delta']=[0.,.075];req['sequence']=2
            self.n.on_exit_request(S(data=json.dumps(req)));self.n.tick()
            self.assertEqual(self.output[-1].linear.y,0.)
            req['delta']=[0.,.1];req['sequence']=3;self.n.on_exit_request(S(data=json.dumps(req)))
            scene['map_from_odom']=(.05,0.,0.);self.n.tick()
        self.assertEqual(self.output[-1].linear.y,0.);self.assertIn('exit_map_or_body_changed',self.n.reason_counts)


    def test_current_geometry_retreat_does_not_need_historic_stop(self):
        scene,req=self.setup_exit();self.n.last_native_stop=-1.;self.n.allow_geometry_retreat=True
        with patch('go1_navigation.egress_runtime.live_scene',return_value=(scene,'ready')):self.n.tick()
        self.assertGreater(self.output[-1].linear.y,0.)

    def test_geometry_retreat_still_stops_for_new_collision(self):
        import numpy as np
        scene,req=self.setup_exit();self.n.last_native_stop=-1.;self.n.allow_geometry_retreat=True
        scene['points']=np.r_[scene['points'],[[2.,2.30]]]
        with patch('go1_navigation.egress_runtime.live_scene',return_value=(scene,'ready')):self.n.tick()
        self.assertEqual(self.output[-1].linear.y,0.)

    def test_exit_cannot_be_used_without_a_recent_native_monitor_stop(self):
        scene,req=self.setup_exit();self.n.last_native_stop=-1.
        with patch('go1_navigation.egress_runtime.live_scene',return_value=(scene,'ready')):self.n.tick()
        self.assertEqual(self.output[-1].linear.y,0.);self.assertIn('no_recent_monitor_stop',self.n.reason_counts)

class BehaviorTreeStartup(unittest.TestCase):
    def test_lateral_recovery_has_a_strict_small_goal_and_no_tolerance_fallback(self):
        import xml.etree.ElementTree as ET
        cfg=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']
        tree=ET.parse(ROOT/'src/go1_navigation/config/recover.xml')
        follow=tree.find('.//FollowPath');plan=tree.find('.//ComputePathToPose')
        controller=cfg['controller_server']['ros__parameters'];planner=cfg['planner_server']['ros__parameters']
        self.assertIn(follow.attrib['goal_checker_id'],controller['goal_checker_plugins'])
        self.assertIn(follow.attrib['controller_id'],controller['controller_plugins'])
        self.assertLess(controller[follow.attrib['goal_checker_id']]['xy_goal_tolerance'],.15/2)
        # DWB RotateToGoal also has its own XY tolerance. A 15 cm tolerance
        # would reject translation for a 15 cm recovery even with a strict checker.
        self.assertEqual(controller[follow.attrib['controller_id']]['xy_goal_tolerance'],
                         controller[follow.attrib['goal_checker_id']]['xy_goal_tolerance'])
        self.assertEqual(controller[follow.attrib['controller_id']]['max_speed_xy'],.1)
        self.assertIn(plan.attrib['planner_id'],planner['planner_plugins'])
        self.assertEqual(planner[plan.attrib['planner_id']]['tolerance'],0.)
        self.assertFalse(planner[plan.attrib['planner_id']]['allow_unknown'])

    def test_both_navigators_have_explicit_trees(self):
        source=(ROOT/'src/go1_navigation/launch/t5_navigation.launch.py').read_text()
        self.assertIn('default_nav_to_pose_bt_xml',source)
        self.assertIn('default_nav_through_poses_bt_xml',source)

    def test_trees_only_require_configured_behavior_servers(self):
        import xml.etree.ElementTree as ET
        config=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']
        behaviors=config['behavior_server']['ros__parameters']['behavior_plugins']
        self.assertCountEqual(behaviors,['wait','backup','spin','drive_on_heading'])
        for name in ('navigate.xml','navigate_through.xml'):
            tree=ET.parse(ROOT/'src/go1_navigation/config'/name)
            tags={node.tag for node in tree.iter()}
            self.assertFalse(tags & {'Spin','BackUp','DriveOnHeading'})
            self.assertIn('Wait',tags)
        through=ET.parse(ROOT/'src/go1_navigation/config/navigate_through.xml')
        self.assertIsNotNone(through.find('.//ComputePathThroughPoses'))


class NamespaceContract(unittest.TestCase):
    def test_namespaced_config_matches_costmap_node_paths(self):
        config=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())
        self.assertEqual(list(config),['t5_nav'])
        nav=config['t5_nav']
        for name in ('controller_server','planner_server','bt_navigator','behavior_server','velocity_smoother','collision_monitor'):
            self.assertIn('ros__parameters',nav[name])
        for name in ('local_costmap','global_costmap'):
            self.assertIn('ros__parameters',nav[name][name])
        self.assertEqual(nav['global_costmap']['global_costmap']['ros__parameters']['static_layer']['map_topic'],'/map')

    def test_navigation_scan_is_filtered_and_public_interfaces_are_preserved(self):
        nav=yaml.safe_load((ROOT/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']
        for name in ('local_costmap','global_costmap'):
            sources=nav[name][name]['ros__parameters']['obstacle_layer']
            self.assertEqual(sources['scan']['topic'],'/t5/scan_filtered')
            self.assertNotIn('depth',sources)
            self.assertEqual(sources['observation_sources'],'scan')
            self.assertTrue(sources['scan']['inf_is_valid'])
        self.assertEqual(nav['collision_monitor']['ros__parameters']['cmd_vel_out_topic'],'/t5/cmd_checked')
        self.assertEqual(nav['controller_server']['ros__parameters']['odom_topic'],'/odom')

    def test_idle_heartbeat_is_configured(self):
        source=(ROOT/'src/go1_navigation/go1_navigation/mission.py').read_text()
        self.assertIn("self.status_state={'state':'idle'}",source)
        self.assertIn('self.create_timer(1.,self.emit_status',source)

if __name__=='__main__':unittest.main()
