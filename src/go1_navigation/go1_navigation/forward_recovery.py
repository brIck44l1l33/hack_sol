"""Short sensor-checked DriveOnHeading recovery through the existing command chain."""
import json
import math
import time
import numpy as np
from nav2_msgs.action import DriveOnHeading, ComputePathToPose
from rclpy.duration import Duration
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import TransformException
from .geometry import yaw, wrap, transform_points
from .frontiers import FrontierMap
from .policy import camera_problems, swept_translation_clear
from .recovery_geometry import LaserView, forward_path_distance, forward_clearance


from .recovery_inputs import RecoveryInputs
from .egress_geometry import rectangle_distance


class ForwardRecovery(RecoveryInputs):
    async def try_separation_before_reverse(self,goal,mission_start,target):
        """Try a <=10cm proved lateral release when real hits overlap the body.

        The requested two-second return remains the fallback. A short successful
        separation resumes the SAME target rather than revisiting another branch.
        """
        self.pre_reverse_audit=None
        if not (getattr(self,'confirmed_stall',False) and getattr(self,'lateral_release_enabled',False)
                and getattr(self,'egress_enabled',False)):return False
        await self.stop_carried_navigation();self.set_motion(False)
        if (goal.is_cancel_requested or self.now()-mission_start>=self.timeout
            or self.now()>=getattr(self,'recovery_deadline',float('inf')) or self.late_request_pending
            or (self.nav_pending_result is not None and not self.nav_pending_result.done())):return False
        scene,why=self.detour_scene()
        if scene is None:
            self.pre_reverse_audit={'stage':'pre_reverse_lateral_separation','success':False,'reason':why,'started':False}
            return False
        distances=rectangle_distance(scene['points'],scene['pose'],scene['half'])
        if not np.any(distances<-.002):return False
        origin=self.pose('odom');self.recovery_episode_attempts+=1
        previous=getattr(self,'lateral_release_limit_m',None);self.lateral_release_limit_m=.10
        self.lateral_release_started=False;before=self.status_state
        try:
            success=await self.recover_lateral_release(goal,mission_start,target)
        finally:
            self.lateral_release_limit_m=previous
        end=self.pose('odom')
        moved=math.dist(origin[:2],end[:2]) if origin is not None and end is not None else 0.
        owned=(not self.late_request_pending and
               (self.nav_pending_result is None or self.nav_pending_result.done()))
        success=bool(success and moved>=.025 and owned and not goal.is_cancel_requested)
        details=self.status_state if self.status_state is not before else {}
        self.pre_reverse_audit={'stage':'pre_reverse_lateral_separation','success':success,
            'started':self.lateral_release_started,'measured_displacement_m':moved,
            'reason':details.get('reason') or ('separation_reached' if success else 'no_measured_separation'),
            'rejections':details.get('rejections',[])}
        self.recovery_audit=[self.pre_reverse_audit]
        if hasattr(self,'retreat_memory') and getattr(self,'last_recovery_direction',None) is not None:
            self.retreat_memory.record(self.last_recovery_direction,origin,end,self.now(),success)
        if success:
            self.consume_stall();self.narrow_check=-1.;self.narrow_block_until=-1.
            self.report('resuming_after_separation',target=[target.pose.position.x,target.pose.position.y],
                measured_displacement_m=moved,recovery_audit=list(self.recovery_audit))
        return success

    def recovery_budget_available(self):
        return ((not self.recovery_limit or self.recovery_episode_attempts<self.recovery_limit)
            and (not self.recovery_total_limit or self.recovery_count<self.recovery_total_limit))

    async def travel_with_retreat(self,target,goal,mission_start,max_duration,exploration=True):
        """Bound an exploration waypoint, including retreats and input waits."""
        start=self.now();duration=self.leg_timeout if max_duration is None else max_duration
        previous_deadline=getattr(self,'recovery_deadline',float('inf'))
        self.recovery_deadline=min(previous_deadline,start+duration) if exploration else previous_deadline
        previous_ceiling=getattr(self,'recovery_attempt_ceiling',float('inf'))
        returns=0;attempts_used=0;best_distance=None
        p=self.pose()
        if p is not None:best_distance=math.dist(p[:2],(target.pose.position.x,target.pose.position.y))
        try:
            while not goal.is_cancel_requested and self.now()-mission_start<self.timeout:
                remaining=start+duration-self.now() if exploration else duration
                if self.now()<start:self.last_travel_reason='clock_reset';return False
                if remaining<=0:
                    self.last_travel_reason='frontier_recovery_budget_exhausted' if exploration else 'leg_timeout';return False
                if await self.travel(target,goal,mission_start,max_duration=remaining,exploration=exploration):return True
                p=self.pose()
                if p is not None:
                    distance=math.dist(p[:2],(target.pose.position.x,target.pose.position.y))
                    if best_distance is None or best_distance-distance>=.25:
                        best_distance=distance;returns=0;attempts_used=0
                if exploration and (returns>=getattr(self,'frontier_recovery_limit',3) or attempts_used>=getattr(self,'frontier_recovery_attempt_limit',8) or self.now()>=self.recovery_deadline):
                    self.last_travel_reason='frontier_recovery_budget_exhausted';return False
                if exploration and getattr(self,'unchecked_reverse_on_stall',False) and getattr(self,'confirmed_stall',False):
                    before=self.recovery_episode_attempts
                    separated=await self.try_separation_before_reverse(goal,mission_start,target)
                    attempts_used+=max(0,self.recovery_episode_attempts-before)
                    if separated:
                        returns+=1;continue
                    if attempts_used>=getattr(self,'frontier_recovery_attempt_limit',8) or self.now()>=self.recovery_deadline:
                        self.last_travel_reason='frontier_recovery_budget_exhausted';return False
                    preceding=getattr(self,'pre_reverse_audit',None)
                    await self.run_unchecked_reverse(goal,mission_start)
                    if preceding:self.recovery_audit.insert(0,preceding)
                    self.last_travel_reason='canceled' if goal.is_cancel_requested else 'frontier_reselect_after_unchecked_reverse'
                    return False
                if not self.recovery_warranted():return False
                before=self.recovery_episode_attempts
                if exploration:
                    self.recovery_attempt_ceiling=min(previous_ceiling,before+
                        max(0,getattr(self,'frontier_recovery_attempt_limit',8)-attempts_used))
                recovered=await self.recover(goal,mission_start,target)
                attempts_used+=max(0,self.recovery_episode_attempts-before)
                if not recovered:
                    if exploration and (self.now()>=self.recovery_deadline or
                        attempts_used>=getattr(self,'frontier_recovery_attempt_limit',8)):
                        self.last_travel_reason='frontier_recovery_budget_exhausted'
                    return False
                returns+=1
                self.report('resuming_after_retreat',target=[target.pose.position.x,target.pose.position.y],
                    waypoint_recoveries=returns,waypoint_remaining_sim_s=max(0.,start+duration-self.now()))
            return False
        finally:
            self.recovery_deadline=previous_deadline
            self.recovery_attempt_ceiling=previous_ceiling

    def reset_recovery_episode(self):
        self.recovery_episode_attempts=0;self.recovery_consecutive=0
        self.recovery_tried.clear();self.normal_progress_anchor=None
        if hasattr(self,'retreat_memory'):self.retreat_memory.clear()

    def observe_normal_progress(self,pose):
        if pose is None:return
        if self.normal_progress_anchor is None:self.normal_progress_anchor=pose
        elif math.dist(pose[:2],self.normal_progress_anchor[:2])>=.25:
            self.reset_recovery_episode();self.nav_failures=[];self.final_navigation_failures=0
            self.normal_progress_anchor=pose

    async def recover(self,goal,mission_start,target):
        """Repeated bounded manoeuvres; zero attempt limit means unlimited."""
        if not self.recovery_warranted():return False
        if getattr(self,'unchecked_reverse_on_stall',False) and getattr(self,'confirmed_stall',False):
            if await self.try_separation_before_reverse(goal,mission_start,target):return True
            preceding=getattr(self,'pre_reverse_audit',None)
            result=await self.run_unchecked_reverse(goal,mission_start)
            if preceding:self.recovery_audit.insert(0,preceding)
            return result
        await self.stop_carried_navigation();self.set_motion(False)
        health_since=None;health_wall=None;last_sim=self.now();last_wall=time.monotonic()
        try:
            while self.recovery_budget_available():
                if self.recovery_episode_attempts>=getattr(self,'recovery_attempt_ceiling',float('inf')):
                    self.report('frontier_recovery_attempt_limit',attempts=self.recovery_episode_attempts);return False
                now=self.now()
                if now<last_sim:return False
                if now>last_sim:last_sim=now;last_wall=time.monotonic()
                if time.monotonic()-last_wall>5.:return False
                if goal.is_cancel_requested or now-mission_start>=self.timeout or now>=getattr(self,'recovery_deadline',float('inf')):return False
                if self.late_request_pending or (self.nav_pending_result is not None and not self.nav_pending_result.done()):return False
                if self.recovery_total_limit and self.recovery_count>=self.recovery_total_limit:return False
                if getattr(self,'egress_enabled',False):
                    problem=self.recovery_inputs_problem()
                    if problem is None and (self.pose('odom') is None or self.pose() is None):problem='recovery_tf_missing'
                    if problem is None and (getattr(self,'map',None) is None or not -.05<=now-self.map_stamp<=5.):problem='map_not_fresh'
                    if problem is None and getattr(self,'checked_retreat_enabled',False):
                        scene,scene_reason=self.detour_scene()
                        if scene is None:problem=scene_reason
                    if problem is None and getattr(self,'recovery_only_when_stuck',False):problem=self.escape_costmap_problem()
                    if problem:
                        if health_since is None:health_since=now;health_wall=time.monotonic()
                        self.report('recovery_waiting_inputs',reason=problem,attempts_preserved=True)
                        if now-health_since>=10. or time.monotonic()-health_wall>=30.:
                            if self.recovery_limit:
                                self.report('recovery_wait_timeout',reason=problem);return False
                            health_since=now;health_wall=time.monotonic()
                        await self.sleep(.05);continue
                    health_since=None;health_wall=None
                self.recovery_episode_attempts+=1
                # Re-evaluate all directions in a new round, always with new
                # geometry/sensor checks. A tried set must not cap us at 3 moves.
                if self.recovery_episode_attempts>1 and (self.recovery_episode_attempts-1)%5==0:
                    self.recovery_tried.clear()
                self.report('recovery_attempt',attempt=self.recovery_episode_attempts,
                            attempt_limit=self.recovery_limit)
                origin=self.pose('odom');count=self.recovery_count;self.last_recovery_direction=None
                success=await self.recover_once(goal,mission_start,target)
                if getattr(self,'checked_retreat_enabled',False):
                    self.report('recovery_attempt_result',success=bool(success),
                                recovery_audit=list(getattr(self,'recovery_audit',[])),
                                admitted=self.recovery_count>count,
                                measured_displacement_m=(math.dist(origin[:2],self.pose('odom')[:2])
                                    if origin is not None and self.pose('odom') is not None else None))
                if hasattr(self,'retreat_memory') and getattr(self,'last_recovery_direction',None) is not None:
                    self.retreat_memory.record(getattr(self,'last_recovery_direction','unknown'),origin,
                        self.pose('odom'),self.now(),success)
                if getattr(self,'recovery_only_when_stuck',False):
                    end=self.pose('odom')
                    repositioned=(origin is not None and end is not None and
                        (math.dist(origin[:2],end[:2])>=.025 or abs(wrap(end[2]-origin[2]))>=.05))
                    ownership_known=(not self.late_request_pending and
                        (self.nav_pending_result is None or self.nav_pending_result.done()))
                    executed=self.recovery_count>count
                    if ownership_known and (success or repositioned):
                        self.consume_stall()
                        if not success:self.report('recovery_return_to_navigation',retry_same_target=True,
                            repositioned=bool(repositioned),local_action_succeeded=False)
                        return True
                    if ownership_known and getattr(self,'checked_retreat_enabled',False):
                        from .fuzzy_recovery import clearance_features
                        scene,_=self.detour_scene()
                        if scene is not None and self.escape_costmap_problem() is None:
                            _,room=clearance_features(scene,scene['pose'],(0.,0.))
                            if room>.12:
                                self.consume_stall();self.report('recovery_space_reopened',retry_same_target=True)
                                return True
                if success:return True
                if self.late_request_pending or (self.nav_pending_result is not None and not self.nav_pending_result.done()):return False
                if not self.recovery_budget_available():break
                # Allow fresh observations rather than issuing a rapid loop of
                # identical commands. No movement is enabled during this wait.
                until=self.now()+.5;epoch=self.now();wall=time.monotonic()
                while self.now()<until:
                    if (goal.is_cancel_requested or self.now()<epoch or self.now()-mission_start>=self.timeout
                        or time.monotonic()-wall>5.):return False
                    await self.sleep(.05)
            self.report('recovery_episode_exhausted',attempt_limit=self.recovery_limit)
            return False
        finally:
            self.set_motion(False)
            # Only subsequent NORMAL translation can reset the episode. The
            # recovery manoeuvres themselves cannot renew their own budget.
            self.normal_progress_anchor=self.pose('odom')

    def init_forward_recovery(self):
        from .retreat_memory import RetreatMemory
        self.retreat_memory=RetreatMemory();self.last_recovery_direction=None
        from rclpy.action import ActionClient
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan, PointCloud2, Imu
        self.frontier_recovery_attempt_limit=int(self.declare_parameter('frontier_recovery_attempt_limit',8).value)
        if not 1<=self.frontier_recovery_attempt_limit<=50:raise ValueError('frontier_recovery_attempt_limit must be 1..50')
        self.frontier_recovery_limit=int(self.declare_parameter('frontier_recovery_limit',3).value)
        if not 1<=self.frontier_recovery_limit<=10:raise ValueError('frontier_recovery_limit must be 1..10')
        self.forward_enabled=bool(self.declare_parameter('forward_recovery_enabled',True).value)
        self.forward_distance=float(self.declare_parameter('forward_recovery_distance_m',.20).value)
        self.forward_speed=float(self.declare_parameter('forward_recovery_speed_mps',.10).value)
        self.forward_duration=float(self.declare_parameter('forward_recovery_duration_s',3.).value)
        if not (0<self.forward_distance<=.25 and 0<self.forward_speed<=.1 and 0<self.forward_duration<=3.):
            raise ValueError('invalid bounded forward recovery')
        self.init_recovery_inputs();self.forward_action_started=False
        if self.use_depth_obstacles:self.create_subscription(String,'/t5/perception_health',self.on_health,10)
        self.escape_map_key=None;self.escape_map_grid=None;self.camera_depth_fraction={}
        self.clearance_pub=self.create_publisher(String,'/t5/recovery_clearance',10)
        self.create_subscription(LaserScan,'/t5/scan_filtered',self.on_escape_scan,qos_profile_sensor_data)
        if self.use_depth_obstacles:self.create_subscription(PointCloud2,'/t5/obstacles',self.on_escape_depth,10)
        self.create_subscription(Imu,'/imu/data',self.on_escape_imu,qos_profile_sensor_data)
        self.drive=ActionClient(self,DriveOnHeading,'/t5_nav/drive_on_heading',callback_group=self.group)

    def publish_clearance(self,clear,reason,remaining=0.,mode='recovery_forward'):
        self.clearance_pub.publish(String(data=json.dumps({'stamp_sim_s':self.now(),
            'clear':bool(clear),'mode':mode,'reason':reason,'remaining_m':max(0.,remaining),'version':'0.1.43'})))

    def check_forward_space(self,distance):
        now=self.now();p=self.pose('odom');m=self.pose()
        if p is None or m is None:return False,'tf_missing'
        use_depth=getattr(self,'use_depth_obstacles',False)
        if self.escape_scan is None or (use_depth and self.escape_depth is None):
            names=[k for k,v in (('scan',self.escape_scan),('depth',self.escape_depth))
                   if v is None and (k=='scan' or use_depth)]
            return False,'sensor_missing:'+','.join(k+'='+getattr(self,'recovery_input_errors',{}).get(k,'waiting') for k in names)
        if not -.05<=now-self.escape_scan.stamp<=.4:return False,'scan_not_fresh'
        if use_depth and not -.05<=now-self.escape_depth_stamp<=.5:return False,'depth_not_fresh'
        if not self.escape_upright or not -.05<=now-self.escape_imu_stamp<=.25:return False,'imu_not_level_or_fresh'
        if use_depth:
            if camera_problems(now,self.camera_stamps,('/camera','/camera_chin')):return False,'front_camera_not_fresh'
            fractions=[self.camera_depth_fraction.get(name) for name in ('/camera','/camera_chin')]
            if not all(isinstance(x,(int,float)) and math.isfinite(x) and .05<=x<=1. for x in fractions):
                return False,'front_depth_coverage_unproven'
        if self.map is None or not -.05<=now-self.map_stamp<=5.:return False,'map_not_fresh'
        key=(id(self.map),self.map_generation)
        if self.escape_map_key!=key:
            self.escape_map_grid=FrontierMap(self.map,self.clearance);self.escape_map_key=key
        if not swept_translation_clear(self.escape_map_grid,m,distance,0.,
                self.recovery_half_length,self.recovery_half_width,margin=.02):
            return False,'occupied_or_unknown_sweep'
        return forward_clearance(p,distance,self.escape_scan,self.escape_depth if use_depth else np.empty((0,3)),
                                 self.recovery_half_length,self.recovery_half_width)

    async def forward_path(self,target,goal):
        path=self.corner_path
        if path is not None and 0<=self.now()-self.corner_path_stamp<=2.5 and self.path_matches(path,target):
            return path
        if not self.planner.server_is_ready():return None
        req=ComputePathToPose.Goal();req.goal=target;req.planner_id='GridBased';req.use_start=False
        send=self.planner.send_goal_async(req);h=await self.wait(send,goal,5.)
        if h is None:
            send.add_done_callback(lambda f:f.result().cancel_goal_async() if f.result() and f.result().accepted else None)
            return None
        if not h.accepted:return None
        result=await self.wait(h.get_result_async(),goal,8.)
        if result is None:h.cancel_goal_async();return None
        if result.status!=4 or not self.path_matches(result.result.path,target):return None
        return result.result.path

    @staticmethod
    def path_matches(path,target):
        if path.header.frame_id!='map' or len(path.poses)<2:return False
        p=path.poses[-1].pose.position;t=target.pose.position
        return math.hypot(p.x-t.x,p.y-t.y)<=.3

    async def recover_forward(self,goal,mission_start,target):
        self.forward_action_started=False
        if not self.forward_enabled or 'forward' in self.recovery_tried or not self.drive.server_is_ready():return False
        self.set_motion(False)
        clear,reason=self.check_forward_space(.10)
        if not clear:
            self.publish_clearance(False,reason);return False
        path=await self.forward_path(target,goal);p=self.pose()
        if path is None or p is None or goal.is_cancel_requested:return False
        distance=forward_path_distance([(v.pose.position.x,v.pose.position.y) for v in path.poses],p,self.forward_distance)
        if distance is None:
            self.report('recovery_forward_refused',reason='path_not_straight_ahead');return False
        for length in (distance,min(distance,.15),.10):
            clear,reason=self.check_forward_space(length)
            if clear:distance=length;break
        self.publish_clearance(clear,reason,distance)
        if not clear:
            self.report('recovery_forward_refused',reason=reason);return False
        initial=self.pose('odom')
        if initial is None:return False
        req=DriveOnHeading.Goal();req.target.x=float(distance);req.speed=self.forward_speed
        req.time_allowance=Duration(seconds=self.forward_duration).to_msg()
        send=self.drive.send_goal_async(req);h=await self.wait(send,goal,5.)
        if h is None:
            self.forward_action_started=True;self.reserve_late_request(send)
            self.publish_clearance(False,'acceptance_uncertain');return False
        if not h.accepted:
            self.publish_clearance(False,'goal_rejected');return False
        result=h.get_result_async();self.nav_pending_result=result;self.forward_action_started=True
        self.recovery_count+=1;self.recovery_consecutive+=1;self.recovery_tried.add('forward')
        start=self.now();last_sim=start;last_wall=time.monotonic();progress=0.;reason='running'
        self.report('recovery_forward',distance_m=distance,speed_limit_mps=self.forward_speed,
                    duration_limit_sim_s=self.forward_duration,soft_costs_ignored=True)
        self.set_motion(True,'recovery_forward')
        try:
            while not result.done():
                now=self.now();o=self.pose('odom')
                if now>last_sim:last_sim=now;last_wall=time.monotonic()
                if goal.is_cancel_requested:reason='canceled'
                elif now<start:reason='clock_reset'
                elif now-mission_start>=self.timeout:reason='mission_timeout'
                elif time.monotonic()-last_wall>5.:reason='clock_stalled'
                elif o is None:reason='odometry_missing'
                else:
                    dx=o[0]-initial[0];dy=o[1]-initial[1];c,s=math.cos(initial[2]),math.sin(initial[2])
                    progress=c*dx+s*dy;lateral=-s*dx+c*dy
                    if math.hypot(dx,dy)>distance+.03 or progress<-.02:reason='displacement_limit'
                    elif abs(lateral)>.04 or abs(wrap(o[2]-initial[2]))>.12:reason='heading_or_lateral_limit'
                    elif progress>=distance-.015:reason='distance_reached'
                    elif now-start>=self.forward_duration:reason='time_limit'
                    elif now-start>1.5 and progress<.02:reason='no_odometry_progress'
                    else:
                        clear,reason=self.check_forward_space(max(.02,distance-progress))
                        self.publish_clearance(clear,reason,max(0.,distance-progress))
                        if clear:reason='running'
                if reason!='running':break
                await self.sleep(.05)
            if result.done() and reason=='running':reason='action_succeeded' if result.result().status==4 else 'action_failed'
        finally:
            self.publish_clearance(False,'recovery_finished');self.set_motion(False)
            if not result.done():await self.stop_navigation(h,result)
        final=self.pose('odom')
        if final is not None:
            dx=final[0]-initial[0];dy=final[1]-initial[1]
            progress=math.cos(initial[2])*dx+math.sin(initial[2])*dy
            bounded=(math.hypot(dx,dy)<=distance+.03 and
                     abs(-math.sin(initial[2])*dx+math.cos(initial[2])*dy)<=.04 and
                     abs(wrap(final[2]-initial[2]))<=.12)
        else:bounded=False
        ok=(not goal.is_cancel_requested and bounded and progress>=.04
            and reason in ('distance_reached','time_limit','action_succeeded'))
        self.report('recovery_forward_complete' if ok else 'recovery_forward_failed',
                    reason=reason,progress_m=progress,partial=progress<distance-.015)
        return ok
