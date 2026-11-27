"""Single public cmd_vel publisher: reject stale commands and unavailable state."""
import math
import json
from collections import Counter
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy,DurabilityPolicy
from geometry_msgs.msg import Twist,PolygonStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan,Imu,PointCloud2
from std_msgs.msg import Bool,String
from .motion import SafeAccelerationRamp
from .lidar_health import scan_problem
from .recovery_inputs import RecoveryInputs
from .egress_runtime import EgressGuard
from .policy import required_cameras,camera_problems


class CommandGuard(EgressGuard,RecoveryInputs,Node):
    def __init__(self):
        super().__init__('go1_t5_command_guard')
        self.command=Twist();self.received=-1.;self.received_sim=-1.;self.mission_sim=-1.;self.odom=-1.;self.scan=-1.;self.depth=-1.;self.imu=-1.
        self.mission=False;self.mission_wall=-1.;self.ready=False;self.upright=False;self.last_wall=time.monotonic();self.previous_sim=None
        self.max_linear=float(self.declare_parameter('max_linear_mps',.60).value)
        self.max_angular=float(self.declare_parameter('max_angular_radps',.5).value)
        self.max_reverse=float(self.declare_parameter('max_reverse_mps',.30).value)
        self.max_lateral=float(self.declare_parameter('max_lateral_mps',.12).value)
        self.max_recovery_linear=float(self.declare_parameter('max_recovery_linear_mps',.1).value)
        self.max_recovery_angular=float(self.declare_parameter('max_recovery_angular_radps',.2).value)
        self.max_corner_angular=float(self.declare_parameter('max_corner_angular_radps',.3).value)
        accel=(float(self.declare_parameter('max_accel_x_mps2',.30).value),
               float(self.declare_parameter('max_accel_y_mps2',.10).value),
               float(self.declare_parameter('max_accel_yaw_radps2',.40).value))
        self.ramp=SafeAccelerationRamp(accel)
        if not all(math.isfinite(x) and x>=0 for x in (self.max_linear,self.max_reverse,self.max_lateral,self.max_angular,
                                                       self.max_recovery_linear,self.max_recovery_angular,self.max_corner_angular)):
            raise ValueError('velocity limits must be finite and nonnegative')
        self.require_depth=bool(self.declare_parameter('require_depth',False).value)
        self.require_camera_health=bool(self.declare_parameter('require_camera_health',False).value)
        self.max_camera_age=float(self.declare_parameter('max_camera_age_s',.4).value)
        if not math.isfinite(self.max_camera_age) or not 0<self.max_camera_age<=.5:
            raise ValueError('max_camera_age_s must be in (0, 0.5]')
        self.camera_stamps={};self.health_sim=-1.;self.footprint_sim=-1.
        self.motion_mode='idle';self.mode_sim=-1.
        self.recovery_clear=False;self.recovery_clear_stamp=-1.;self.forward_mode_start=-1.;self.corner_mode_start=-1.;self.recovery_clear_mode=''
        if self.require_camera_health:self.create_subscription(String,'/t5/perception_health',self.on_health,10)
        self.create_subscription(String,'/t5/motion_mode',self.on_mode,10)
        self.create_subscription(String,'/t5/recovery_clearance',self.on_recovery_clearance,10)
        self.create_subscription(PolygonStamped,'/t5_nav/local_costmap/published_footprint',self.on_footprint,qos_profile_sensor_data)
        self.future_tolerance=float(self.declare_parameter('sensor_future_tolerance_s',.05).value)
        if not 0<=self.future_tolerance<=.1:
            raise ValueError('sensor_future_tolerance_s must be between 0 and 0.1')
        self.reason_counts=Counter();self.last_gate_state=None;self.last_gate_log=-float('inf')
        self.upstream=Twist();self.upstream_sim=-1.
        self.diagnostics=self.create_publisher(String,'/t5/command_diagnostics',10)
        self.create_subscription(Twist,'/t5/cmd_smoothed',self.on_upstream,10)
        self.pub=self.create_publisher(Twist,'/cmd_vel',10)
        self.status=self.create_publisher(String,'/t5/command_status',10)
        self.create_subscription(Bool,'/t5/mission_active',self.on_mission,10)
        self.create_subscription(Twist,'/t5/cmd_checked',self.on_command,10)
        self.create_subscription(Twist,'/t5/cmd_narrow_checked',self.on_narrow_command,10)
        self.create_subscription(Odometry,'/odom',self.on_guard_odom,10)
        self.create_subscription(LaserScan,'/t5/scan_filtered',self.on_guard_scan,qos_profile_sensor_data)
        if self.require_depth:self.create_subscription(PointCloud2,'/t5/obstacles',self.on_guard_depth,10)
        self.create_subscription(Imu,'/imu/data',self.on_imu,qos_profile_sensor_data)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool,'/go1_ready',lambda m:setattr(self,'ready',m.data),qos)
        self.init_egress_guard()
        # Wall timer is deliberate: send STOP even if /clock stalls.
        from rclpy.clock import Clock,ClockType
        self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    @staticmethod
    def stamp(header):return header.stamp.sec+header.stamp.nanosec*1e-9

    def on_mission(self,m):
        self.mission=m.data;self.mission_wall=time.monotonic();self.mission_sim=self.get_clock().now().nanoseconds*1e-9

    def on_command(self,m):
        if self.motion_mode in ('narrow_passage','path_alignment'):return
        self.accept_checked_command(m)

    def on_narrow_command(self,m):
        if self.motion_mode not in ('narrow_passage','path_alignment'):return
        self.accept_checked_command(m)

    def accept_checked_command(self,m):
        values=(m.linear.x,m.linear.y,m.linear.z,m.angular.x,m.angular.y,m.angular.z)
        if not all(math.isfinite(x) for x in values):
            self.command=Twist();self.received_sim=-1.;return
        self.command=m;self.received=time.monotonic();self.received_sim=self.get_clock().now().nanoseconds*1e-9

    def on_guard_odom(self,m):
        from .retreat_trail import RetreatTrail
        t=self.stamp(m.header);p=m.pose.pose.position;q=m.pose.pose.orientation
        n=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
        if (m.header.frame_id!='odom' or m.child_frame_id!='trunk' or not all(math.isfinite(v) for v in (t,p.x,p.y,n)) or n<1e-8):
            self.odom=-1.;self.latest_odom_pose=None;return
        if t<=self.odom and getattr(self,'latest_odom_pose',None) is not None:return
        self.odom=t;self.latest_odom_pose=(p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),n-2*(q.y*q.y+q.z*q.z)))
        now=self.get_clock().now().nanoseconds*1e-9
        actual=getattr(self,'last_actual',(0.,0.,0.))
        if (self.motion_mode in ('normal','narrow_passage','path_alignment') and -.05<=now-t<=.25 and 0<=now-getattr(self,'last_actual_sim',-1.)<=.2
            and (math.hypot(*actual[:2])>.015 or abs(actual[2])>.03)):
            if not hasattr(self,'retreat_trail'):self.retreat_trail=RetreatTrail()
            self.retreat_trail.add(self.latest_odom_pose)

    def on_guard_scan(self,m):
        try:
            self.scan_validation=scan_problem(m) if m.header.frame_id else 'scan_frame_missing'
        except (ValueError,TypeError,OverflowError):
            self.scan_validation='invalid_scan_values'
        self.scan=self.stamp(m.header) if self.scan_validation is None else -1.

    def on_guard_depth(self,m):
        self.depth=self.stamp(m.header)
        if getattr(self,'egress_enabled',False):self.on_escape_depth(m)

    def on_imu(self,m):
        if getattr(self,'egress_enabled',False):self.on_escape_imu(m)
        q=m.orientation;n=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
        if not math.isfinite(n) or n<1e-8 or m.orientation_covariance[0]<0:
            self.upright=False;self.imu=-1.;return
        self.upright=1-2*(q.x*q.x+q.y*q.y)/n>math.cos(.65)
        self.imu=self.stamp(m.header)

    def on_health(self,msg):
        try:
            value=json.loads(msg.data);stamps=value['camera_stamp_sim_s'];stamp=value['stamp_sim_s']
            if not isinstance(stamps,dict) or not isinstance(stamp,(int,float)) or not math.isfinite(stamp):return
            self.camera_stamps=stamps;self.health_sim=float(stamp)
            self.camera_depth_fraction=value.get('camera_valid_depth_fraction',{})
        except (ValueError,KeyError,TypeError):return

    def on_mode(self,msg):
        if msg.data in ('idle','normal','narrow_passage','path_alignment','recovery_reverse','recovery_lateral','corner_positioning','corner_turn','recovery_forward','corner_maneuver','recovery_exit'):
            if msg.data!=self.motion_mode:
                if getattr(self,'egress_enabled',False):self.reset_exit_mode(self.get_clock().now().nanoseconds*1e-9,msg.data=='recovery_exit')
                self.recovery_clear=False;self.recovery_clear_stamp=-1.
                self.forward_mode_start=self.get_clock().now().nanoseconds*1e-9 if msg.data=='recovery_forward' else -1.
                self.corner_mode_start=self.get_clock().now().nanoseconds*1e-9 if msg.data=='corner_maneuver' else -1.
                self.narrow_mode_start=self.get_clock().now().nanoseconds*1e-9 if msg.data=='narrow_passage' else -1.
                self.alignment_mode_start=self.get_clock().now().nanoseconds*1e-9 if msg.data=='path_alignment' else -1.
                self.recovery_clear_mode=''
                self.command=Twist();self.received_sim=-1.
                self.ramp.step(self.get_clock().now().nanoseconds*1e-9,(0.,0.,0.),enabled=False)
            self.motion_mode=msg.data;self.mode_sim=self.get_clock().now().nanoseconds*1e-9

    def on_recovery_clearance(self,msg):
        self.recovery_clear=False;self.recovery_clear_stamp=-1.
        try:
            value=json.loads(msg.data);stamp=value['stamp_sim_s']
            if type(value['clear']) is not bool or not isinstance(stamp,(int,float)) or not math.isfinite(stamp):return
            self.recovery_clear=value['clear'];self.recovery_clear_stamp=float(stamp)
            self.recovery_clear_mode=value.get('mode','recovery_forward')
        except (ValueError,KeyError,TypeError):pass

    def on_footprint(self,msg):
        if len(msg.polygon.points)>=3 and all(math.isfinite(v) for p in msg.polygon.points for v in (p.x,p.y,p.z)):
            self.footprint_sim=self.stamp(msg.header)

    def on_upstream(self,m):
        values=(m.linear.x,m.linear.y,m.linear.z,m.angular.x,m.angular.y,m.angular.z)
        if not all(math.isfinite(x) for x in values):
            self.upstream=Twist();self.upstream_sim=-1.;return
        self.upstream=m;self.upstream_sim=self.get_clock().now().nanoseconds*1e-9

    def tick(self):
        wall=time.monotonic();now=self.get_clock().now().nanoseconds*1e-9
        if self.previous_sim is None or now>self.previous_sim:self.last_wall=wall
        reset=self.previous_sim is not None and now<self.previous_sim-1e-9
        self.previous_sim=now
        if reset:
            # Old-epoch sensor/command samples must never re-enable movement.
            self.odom=self.scan=self.imu=self.depth=self.received_sim=self.mission_sim=-1.
            self.command=Twist();self.upright=False
            if hasattr(self,'retreat_trail'):self.retreat_trail.clear()
            self.latest_odom_pose=None;self.last_actual=(0.,0.,0.);self.last_actual_sim=-1.
            self.camera_stamps={};self.health_sim=self.footprint_sim=self.mode_sim=-1.;self.motion_mode='idle'
            self.recovery_clear=False;self.recovery_clear_stamp=self.forward_mode_start=self.corner_mode_start=-1.;self.recovery_clear_mode=''
        if getattr(self,'egress_enabled',False):
            if reset:self.last_native_stop=-1.
            elif (self.motion_mode=='normal' and 0<=now-self.received_sim<=.3 and 0<=now-self.upstream_sim<=.3
                  and max(abs(self.command.linear.x),abs(self.command.linear.y),abs(self.command.angular.z))<1e-7
                  and max(abs(self.upstream.linear.x),abs(self.upstream.linear.y),abs(self.upstream.angular.z))>.005):
                self.last_native_stop=now
        reasons=[];ages={}
        exit_command=None
        if self.motion_mode=='recovery_exit':
            if not getattr(self,'egress_enabled',False):reasons.append('egress_disabled')
            else:
                try:exit_command,reason=self.checked_exit(now)
                except Exception as error:
                    exit_command=(0.,0.,0.);reason='egress_scene_error:'+type(error).__name__
                    self.exit_result.update(accepted=False,reason=reason)
                if reason:reasons.append(reason)
        def check(name,stamp,max_age,sensor=False):
            age=now-stamp;ages[name]=age if math.isfinite(age) else None
            tolerance=self.future_tolerance if sensor else 1e-9
            if not math.isfinite(stamp) or stamp<0:reasons.append(name+'_missing')
            elif age < -tolerance-1e-9:reasons.append(name+'_future')
            elif age>max_age+1e-9:reasons.append(name+'_stale')
        unchecked=(self.motion_mode=='recovery_exit' and getattr(self,'exit_unchecked',False)
            and getattr(self,'unchecked_reverse_on_stall',False))
        if reset:reasons.append('clock_reset')
        if not self.mission:reasons.append('mission_inactive')
        check('mission',self.mission_sim,.5)
        if not self.ready:reasons.append('robot_not_ready')
        if not self.upright:reasons.append('imu_not_upright')
        if not unchecked:
            check('odom',self.odom,.25,True)
            check('scan',self.scan,.4,True)
        check('imu',self.imu,.25,True)
        if self.require_depth and not unchecked:check('depth',self.depth,.5,True)
        if self.motion_mode!='recovery_exit':check('checked_command',self.received_sim,.3)
        check('motion_mode',self.mode_sim,.5)
        if self.motion_mode=='idle':reasons.append('motion_mode_idle')
        if self.command.linear.x < -1e-6 and self.motion_mode not in ('recovery_reverse','recovery_lateral','corner_positioning','corner_maneuver','recovery_exit'):
            reasons.append('reverse_not_authorized')
        if self.motion_mode=='recovery_reverse' and (self.command.linear.x>1e-6 or abs(self.command.linear.y)>1e-6 or abs(self.command.angular.z)>1e-6):
            reasons.append('recovery_command_direction')
        if self.motion_mode=='corner_turn' and math.hypot(self.command.linear.x,self.command.linear.y)>1e-6:
            reasons.append('corner_turn_translation')
        if self.motion_mode=='recovery_forward':
            check('recovery_clearance',self.recovery_clear_stamp,.15,True)
            if not self.recovery_clear:reasons.append('forward_space_not_proven')
            if self.recovery_clear_mode!='recovery_forward':reasons.append('recovery_clearance_mode')
            if self.forward_mode_start<0 or now-self.forward_mode_start>3.:reasons.append('forward_recovery_time_limit')
            if self.command.linear.x<0 or abs(self.command.linear.y)>1e-6 or abs(self.command.angular.z)>1e-6:
                reasons.append('forward_recovery_direction')
        if self.motion_mode=='narrow_passage':
            check('narrow_sweep',self.recovery_clear_stamp,.15,True)
            if not self.recovery_clear or self.recovery_clear_mode!='narrow_passage':reasons.append('narrow_space_not_proven')
            if getattr(self,'narrow_mode_start',-1.)<0 or now-self.narrow_mode_start>25.:reasons.append('narrow_time_limit')
        if self.motion_mode=='path_alignment':
            check('alignment_sweep',self.recovery_clear_stamp,.15,True)
            if not self.recovery_clear or self.recovery_clear_mode!='path_alignment':reasons.append('alignment_not_proven')
            if getattr(self,'alignment_mode_start',-1.)<0 or now-self.alignment_mode_start>8.:reasons.append('alignment_time_limit')
            if math.hypot(self.command.linear.x,self.command.linear.y)>1e-6:reasons.append('alignment_translation')
        if self.motion_mode=='corner_maneuver':
            check('maneuver_clearance',self.recovery_clear_stamp,.15,True)
            if not self.recovery_clear or self.recovery_clear_mode!='corner_maneuver':reasons.append('maneuver_space_not_proven')
            if self.corner_mode_start<0 or now-self.corner_mode_start>20.:reasons.append('corner_maneuver_time_limit')
        cameras=required_cameras(self.command.linear.x,self.command.linear.y,self.command.angular.z)
        if self.motion_mode in ('corner_maneuver','recovery_exit'):
            from .policy import CAMERAS
            cameras=list(CAMERAS)
        if self.require_camera_health and not unchecked:
            check('camera_health',self.health_sim,.5,True)
            check('footprint',self.footprint_sim,.5,True)
            reasons.extend('camera'+p for p in camera_problems(now,self.camera_stamps,cameras,self.max_camera_age,self.future_tolerance))
        if wall-self.last_wall>=5.:reasons.append('clock_stalled')
        ok=not reasons
        target=(0.,0.,0.)
        if ok:
            # Uniform scale keeps the direction/curvature checked by CollisionMonitor.
            target=exit_command if exit_command is not None else (self.command.linear.x,self.command.linear.y,self.command.angular.z)
            scale=1.
            for value,limit in zip(target,(self.max_linear if target[0]>=0 else self.max_reverse,self.max_lateral,self.max_angular)):
                if abs(value)>1e-9:scale=min(scale,limit/abs(value))
            speed=math.hypot(target[0],target[1])
            if speed>self.max_linear and speed>0:scale=min(scale,self.max_linear/speed)
            if self.motion_mode in ('recovery_lateral','corner_positioning','recovery_forward'):
                limit=min(.1,self.max_recovery_linear) if self.motion_mode=='recovery_forward' else self.max_recovery_linear
                if speed>0:scale=min(scale,limit/speed)
                if abs(target[2])>0:scale=min(scale,self.max_recovery_angular/abs(target[2]))
            if self.motion_mode=='recovery_exit':
                if speed>0:scale=min(scale,(.10 if unchecked else .05)/speed)
                if abs(target[2])>1e-9:
                    scale=min(scale,.2/abs(target[2])) if unchecked and getattr(self,'exit_history',False) else 0.
            if self.motion_mode=='narrow_passage':
                if speed>0:scale=min(scale,.10/speed)
                if abs(target[1])>1e-9:scale=min(scale,.025/abs(target[1]))
                if abs(target[2])>1e-9:scale=min(scale,.15/abs(target[2]))
            if self.motion_mode=='path_alignment' and abs(target[2])>1e-9:scale=min(scale,.15/abs(target[2]))
            if self.motion_mode=='corner_maneuver':
                if speed>0:scale=min(scale,.15/speed)
                if abs(target[2])>0:scale=min(scale,.4/abs(target[2]))
            if self.motion_mode=='corner_turn' and abs(target[2])>0:
                scale=min(scale,self.max_corner_angular/abs(target[2]))
            target=tuple(x*scale for x in target)
        actual=self.ramp.step(now,target,enabled=ok)
        self.last_actual=actual;self.last_actual_sim=now
        out=Twist();out.linear.x,out.linear.y,out.angular.z=actual
        self.pub.publish(out)
        if getattr(self,'egress_enabled',False):self.publish_exit_status(now,actual,reasons)
        checked_zero=max(abs(self.command.linear.x),abs(self.command.linear.y),abs(self.command.angular.z))<1e-6
        upstream_fresh=0<=now-self.upstream_sim<=.3
        upstream_nonzero=upstream_fresh and (max(abs(self.upstream.linear.x),abs(self.upstream.linear.y),abs(self.upstream.angular.z))>1e-6)
        origin=('guard_stop' if reasons else 'unchecked_reverse' if unchecked else 'controlled_egress' if self.motion_mode=='recovery_exit' else 'checked_zero_after_nonzero_smoothed'
                if checked_zero and upstream_nonzero else 'upstream_zero' if checked_zero else
                'ramping' if any(abs(a-b)>1e-6 for a,b in zip(actual,target)) else 'moving')
        self.reason_counts.update(reasons or [origin])
        state=(tuple(reasons),origin)
        if state!=self.last_gate_state and wall-self.last_gate_log>=1.:
            self.last_gate_state=state;self.last_gate_log=wall
            self.get_logger().info('T5 command gate: '+origin+(' ['+', '.join(reasons)+']' if reasons else ''))
        # Steady-time diagnostics remain visible with paused simulation time.
        if int(wall*2)!=getattr(self,'last_status',None):
            self.last_status=int(wall*2)
            self.status.publish(String(data='enabled' if ok else 'stopped: '+','.join(reasons)))
            self.diagnostics.publish(String(data=json.dumps({
                'version':'0.1.43','enabled':ok,'origin':origin,'reasons':reasons,
                'ages_sim_s':ages,'clock_stall_wall_s':wall-self.last_wall,
                'sensor_future_tolerance_s':self.future_tolerance,
                'scan_validation':getattr(self,'scan_validation',None),
                'checked':[self.command.linear.x,self.command.linear.y,self.command.angular.z],
                'smoothed':[self.upstream.linear.x,self.upstream.linear.y,self.upstream.angular.z],
                'output':[out.linear.x,out.linear.y,out.angular.z],
                'velocity_order':['vx','vy','wz'],'ramp_accel':list(self.ramp.accel),
                'motion_mode':self.motion_mode,
                'checked_channel':'/t5/cmd_narrow_checked' if self.motion_mode in ('narrow_passage','path_alignment') else '/t5/cmd_checked',
                'required_cameras':cameras if self.require_camera_health else [],
                'obstacle_source':'lidar+depth' if getattr(self,'use_depth_obstacles',False) else 'lidar',
                'egress':getattr(self,'exit_result',{}),
                'geometry_retreat_allowed':getattr(self,'allow_geometry_retreat',False),
                'unchecked_reverse_active':unchecked,
                'scene_tf':dict(getattr(self,'scene_transform_status',{})),
                'recovery_inputs':self.recovery_inputs_status() if getattr(self,'egress_enabled',False) else {},
                'recovery_space_clear':self.recovery_clear,'forward_mode_start_sim_s':self.forward_mode_start,
                'tick_counts':dict(self.reason_counts)},allow_nan=False)))


def main(args=None):
    rclpy.init(args=args);node=CommandGuard()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        try:
            if node.context.ok():node.pub.publish(Twist())
        except Exception:
            # A signal can invalidate the context between ok() and publish().
            if node.context.ok():raise
        finally:
            node.destroy_node();node.context.try_shutdown()
