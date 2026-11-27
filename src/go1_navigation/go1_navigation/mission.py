"""Public Judge action -> bounded branch exploration -> private Nav2 action.
All planning/control remains inside Participant. No GT, maps or marker IDs baked in.
"""
import json
import copy
import math
import threading
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer,ActionClient,GoalResponse,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor,ExternalShutdownException
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.task import Future
from rclpy.clock import Clock,ClockType
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped,PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid,Path as NavPath
from nav2_msgs.action import NavigateToPose,ComputePathToPose,BackUp,Spin
from std_msgs.msg import String,Bool
from tf2_ros import Buffer,TransformListener,TransformException
from .geometry import yaw,wrap
from .frontiers import FrontierMap,temporary_frontier_retry
from .frontier_ranking import information_as_preference
from .progress import ProgressWatchdog,BlockageWatchdog
from .policy import camera_problems,recovery_translations
from .corner_mission import CornerMission
from .forward_recovery import ForwardRecovery
from .route_mission import RouteMission
from .balanced_mission import BalancedMission
from .coupled_corner import CoupledCorner
from .egress_mission import EgressMission
from .detour_mission import LocalDetour
from .checked_retreat import CheckedRetreat
from .stall_recovery import StallRecovery,ConfirmedStandstill
from .narrow_mission import NarrowPassage
from .lateral_release import LateralRelease
from .final_arrival import FinalArrival


class Mission(FinalArrival,NarrowPassage,LateralRelease,BalancedMission,EgressMission,StallRecovery,CheckedRetreat,LocalDetour,CoupledCorner,ForwardRecovery,CornerMission,Node):
    def __init__(self):
        super().__init__('go1_t5_mission')
        self.group=ReentrantCallbackGroup();self.lock=threading.Lock();self.busy=False
        self.map=None;self.map_stamp=-1.;self.map_generation=0;self.seen=set();self.ready=False
        self.nav_pending_result=None;self.last_travel_reason="not_started";self.last_travel_elapsed=0.;self.motion_allowed=False
        self.carried_nav=None;self.carried_pose=None;self.retiring_nav=[];self.late_request_pending=False;self.motion_mode='idle';self.camera_stamps={}
        self.buffer=Buffer(cache_time=Duration(seconds=10.));self.listener=TransformListener(self.buffer,self)
        self.budget=float(self.declare_parameter('branch_budget_s',120.).value)
        self.distance_budget=float(self.declare_parameter('branch_budget_m',12.).value)
        self.timeout=float(self.declare_parameter('mission_timeout_s',900.).value)
        self.leg_timeout=float(self.declare_parameter('leg_timeout_s',100.).value)
        self.progress_timeout=float(self.declare_parameter('leg_progress_timeout_s',10.).value)
        self.progress_distance=float(self.declare_parameter('leg_progress_distance_m',.04).value)
        self.progress_angle=float(self.declare_parameter('leg_progress_angle_rad',.15).value)
        self.frontier_arrival=float(self.declare_parameter('frontier_arrival_m',.15).value)
        self.handover_distance=float(self.declare_parameter('frontier_handover_m',.40).value)
        self.handover_progress=float(self.declare_parameter('frontier_handover_progress_m',.12).value)
        if not (self.frontier_arrival<=self.handover_distance<=1. and 0<self.handover_progress<=.5):
            raise ValueError('invalid frontier handover radius or progress')
        self.recovery_distance=float(self.declare_parameter('recovery_distance_m',.15).value)
        self.recovery_speed=float(self.declare_parameter('recovery_speed_mps',.10).value)
        self.recovery_limit=int(self.declare_parameter('recovery_attempts',0).value)
        self.retreat_on_stall=bool(self.declare_parameter('retreat_on_stall',True).value)
        self.front_facing=bool(self.declare_parameter('front_facing_navigation',True).value)
        self.recovery_total_limit=int(self.declare_parameter('recovery_max_total',0).value)
        self.recovery_half_length=float(self.declare_parameter('recovery_half_length_m',.395).value)
        self.recovery_half_width=float(self.declare_parameter('recovery_half_width_m',.265).value)
        self.frontier_retry_s=float(self.declare_parameter('frontier_retry_cooldown_s',15.).value)
        self.no_frontier_limit=int(self.declare_parameter('no_frontier_map_limit',20).value)
        self.recovery_count=0;self.recovery_consecutive=0;self.recovery_tried=set()
        self.recovery_episode_attempts=0;self.normal_progress_anchor=None;self.final_navigation_failures=0
        self.corner_enabled=bool(self.declare_parameter('corner_enabled',True).value)
        self.corner_path=None;self.corner_path_stamp=-1.;self.pending_corner=None;self.corner_action_started=False
        self.nav_failures=[]
        from ament_index_python.packages import get_package_share_directory
        from pathlib import Path
        self.recovery_tree=str(Path(get_package_share_directory('go1_navigation'))/'config'/'recover.xml')
        if not (0<self.recovery_distance<=.25 and 0<self.recovery_speed<=.3 and 0<=self.recovery_limit<=20):
            raise ValueError('invalid bounded recovery configuration')
        if (not 0<=self.recovery_total_limit<=1000 or not 3<=self.no_frontier_limit<=200
            or not all(math.isfinite(v) and v>0 for v in
                       (self.recovery_half_length,self.recovery_half_width,self.frontier_retry_s))):
            raise ValueError('invalid recovery budget or frontier cooldown')
        self.clearance=float(self.declare_parameter('frontier_clearance_m',.34).value)
        self.finish_xy=float(self.declare_parameter('finish_xy_m',.05).value)
        self.finish_yaw=float(self.declare_parameter('finish_yaw_rad',.10).value)
        self.create_subscription(OccupancyGrid,'/map',self.on_map,1)
        self.create_subscription(NavPath,'/t5_nav/plan',self.on_path,1)
        self.create_subscription(String,'/aruco/detections',self.on_detections,10)
        self.create_subscription(PoseWithCovarianceStamped,'/initialpose',self.on_initial,10)
        self.status=self.create_publisher(String,'/t5/mission_status',10)
        self.status_state={'state':'idle'}
        self.create_timer(1.,self.emit_status,clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.active=self.create_publisher(Bool,'/t5/mission_active',10)
        self.mode_pub=self.create_publisher(String,'/t5/motion_mode',10)
        self.create_timer(.1,self.emit_motion)
        self.nav=ActionClient(self,NavigateToPose,'/t5_nav/navigate_to_pose',callback_group=self.group)
        self.planner=ActionClient(self,ComputePathToPose,'/t5_nav/compute_path_to_pose',callback_group=self.group)
        self.backup=ActionClient(self,BackUp,'/t5_nav/backup',callback_group=self.group)
        self.spin=ActionClient(self,Spin,'/t5_nav/spin',callback_group=self.group)
        self.init_forward_recovery()
        self.init_route_control()
        self.init_coupled_corner()
        self.init_egress_mission()
        self.init_stall_recovery()
        self.init_narrow_passage()
        self.lateral_release_enabled=bool(self.declare_parameter('lateral_release_enabled',True).value)
        self.server=ActionServer(self,NavigateToPose,'/navigate_to_pose',execute_callback=self.execute,
                                goal_callback=self.accept,cancel_callback=lambda _:CancelResponse.ACCEPT,
                                callback_group=self.group)

    def now(self):return self.get_clock().now().nanoseconds*1e-9

    def on_map(self,msg):
        if msg.header.frame_id=='map' and msg.info.resolution>0 and msg.info.width*msg.info.height==len(msg.data):
            self.map=msg;self.map_stamp=self.now();self.map_generation+=1

    def emit_motion(self):
        self.mode_pub.publish(String(data=self.motion_mode))
        self.active.publish(Bool(data=self.busy and self.motion_allowed))

    def set_motion(self,enabled,mode='idle'):
        self.motion_allowed=enabled;self.motion_mode=mode if enabled else 'idle'
        self.emit_motion()

    def on_health(self,msg):
        try:
            payload=json.loads(msg.data);value=payload['camera_stamp_sim_s']
            fractions=payload.get('camera_valid_depth_fraction',{})
            self.camera_depth_fraction=fractions if isinstance(fractions,dict) else {}
            if isinstance(value,dict):self.camera_stamps=value
        except (ValueError,KeyError,TypeError):pass

    def on_detections(self,msg):
        try:
            ids=json.loads(msg.data)['ids']
            if isinstance(ids,list):self.seen.update(x for x in ids if type(x) is int and 0<=x<50)
        except (ValueError,KeyError,TypeError):pass

    def on_initial(self,msg):
        p=msg.pose.pose
        if msg.header.frame_id not in ('','map'):return
        if math.hypot(p.position.x,p.position.y)>.05 or abs(yaw(p.orientation))>.05:
            self.get_logger().error('T5 contract starts at (0,0,0). Nonzero /initialpose is unsupported in online mapping; no live TF reset performed.')
        else:self.get_logger().info('Initial pose received: canonical T5 start (0,0,0).')

    def accept(self,request):
        p=request.pose.pose;q=p.orientation
        values=(p.position.x,p.position.y,p.position.z,q.x,q.y,q.z,q.w)
        if request.pose.header.frame_id!='map' or not all(math.isfinite(x) for x in values):return GoalResponse.REJECT
        if abs(sum(x*x for x in (q.x,q.y,q.z,q.w))-1)>.01:return GoalResponse.REJECT
        # Ignore client-selected BT paths: use only the configured internal Nav2 BT.
        with self.lock:
            if self.busy or self.late_request_pending or (self.nav_pending_result is not None and not self.nav_pending_result.done()):
                self.get_logger().warning('Goal rejected: an existing mission is still active; await cancellation/completion.')
                return GoalResponse.REJECT
            self.busy=True
        return GoalResponse.ACCEPT

    async def sleep(self,seconds=.1):
        f=Future();timer=None
        def done():
            timer.cancel()
            if not f.done():f.set_result(None)
        timer=self.create_timer(seconds,done,callback_group=self.group,clock=Clock(clock_type=ClockType.STEADY_TIME))
        try:await f
        finally:self.destroy_timer(timer)

    async def wait(self,future,goal,wall_timeout=10.):
        deadline=time.monotonic()+wall_timeout
        while not future.done():
            if goal.is_cancel_requested or time.monotonic()>deadline:return None
            await self.sleep(.05)
        return future.result()

    def pose(self,frame="map"):
        try:
            tf=self.buffer.lookup_transform(frame,'trunk',Time())
            stamp=tf.header.stamp.sec+tf.header.stamp.nanosec*1e-9
            if not -.05<=self.now()-stamp<=.5:return None
            p=tf.transform.translation
            return (p.x,p.y,yaw(tf.transform.rotation))
        except TransformException:return None

    def report(self,state,**values):
        self.status_state={'state':state,**values}
        self.emit_status()

    def emit_status(self):
        self.status.publish(String(data=json.dumps({**self.status_state,
            'seen_ids_internal':sorted(self.seen.copy()),'busy':self.busy,
            'recovery_count':self.recovery_count,'recovery_consecutive':self.recovery_consecutive,
            'recovery_episode_attempts':self.recovery_episode_attempts,'recovery_attempt_limit':self.recovery_limit,
            'recovery_attempts_unlimited':self.recovery_limit==0,
            'nav_action':'/t5_nav/navigate_to_pose','version':'0.1.43',
            'build_variant':'center-turn-finish',
            'navigation_mode':'balanced' if self.balanced else 'experimental','planner_profile':'smac_2d' if self.balanced else 'configured',
            'controller_profile':self.controller_profile,'passage_locked':self.passage_locked,
            'heading_strategy':'rotation_shim_dwb' if self.controller_profile=='dwb' else 'mppi_path_angle',
            'local_rrt_enabled':getattr(self,'rrt_enabled',False),
            'front_facing_navigation':getattr(self,'front_facing',False),
            'scene_tf':dict(getattr(self,'scene_transform_status',{})),
            'recovery_audit':list(getattr(self,'recovery_audit',[])),
            'recovery_policy':'confirmed_stop_nearest_exit' if getattr(self,'recovery_only_when_stuck',False) else 'legacy',
            'stall_evidence':dict(getattr(self,'stall_evidence',{})),
            'exploration_guidance':getattr(self,'guidance_status',{}),
            'narrow_passage':getattr(self,'narrow_status',{}),
            'path_alignment':getattr(self,'path_alignment_status',{}),
            'lateral_release':getattr(self,'lateral_release_status',{}),
            'recovery_inputs':self.recovery_inputs_status(),
            'recovery_selection':getattr(self,'recovery_selection',{}),
            'final_goal':self.final_goal_value,
            'goal_tracking':self.final_goal_metrics(),
            'checked_body_half_size_m':[self.recovery_half_length,self.recovery_half_width]})))

    def make_pose(self,xy,angle):
        p=PoseStamped();p.header.frame_id='map';p.header.stamp=self.get_clock().now().to_msg()
        p.pose.position.x=float(xy[0]);p.pose.position.y=float(xy[1])
        p.pose.orientation.z=math.sin(angle/2);p.pose.orientation.w=math.cos(angle/2)
        return p

    async def reachable_goal(self,pose,goal):
        if self.balanced:return await BalancedMission.reachable_goal(self,pose,goal)
        if self.pose_validation:return await self.compute_path(pose,goal) is not None
        req=ComputePathToPose.Goal();req.goal=pose;req.planner_id='GridBased';req.use_start=False
        send=self.planner.send_goal_async(req)
        handle=await self.wait(send,goal,5.)
        if handle is None:
            # A timed-out accepted request must not be orphaned.
            send.add_done_callback(lambda f:f.result().cancel_goal_async() if f.result() and f.result().accepted else None)
            return False
        if not handle.accepted:return False
        result=await self.wait(handle.get_result_async(),goal,8.)
        if result is None:await handle.cancel_goal_async();return False
        return result.status==GoalStatus.STATUS_SUCCEEDED and len(result.result.path.poses)>1

    async def stop_navigation(self,handle,result):
        """Stop first; cancellation cleanup cannot be short-circuited by parent."""
        self.set_motion(False)
        if result.done():return
        handle.cancel_goal_async()
        deadline=time.monotonic()+8.
        while not result.done() and time.monotonic()<deadline:
            await self.sleep(.05)
        if not result.done():
            raise RuntimeError('Nav2 cancellation did not finish; movement disabled, new missions blocked until terminal result')

    async def stop_carried_navigation(self):
        if self.carried_nav is not None:
            handle,result=self.carried_nav
            await self.stop_navigation(handle,result)
            self.carried_nav=None
        for handle,result in self.retiring_nav:
            if not result.done():await self.stop_navigation(handle,result)
        self.retiring_nav=[]

    def reserve_late_request(self,send):
        self.nav_pending_result=send;self.late_request_pending=True
        def cleanup_late(f):
            try:
                h=f.result()
                if h and h.accepted:
                    self.nav_pending_result=h.get_result_async();h.cancel_goal_async()
                # Clear only after the terminal-result future has been installed.
                self.late_request_pending=False
            except Exception as error:
                self.get_logger().error('Late Nav2 acceptance uncertain; restart required: '+str(error))
        send.add_done_callback(cleanup_late)

    async def travel_normal(self,pose,goal,mission_start,max_duration=None,exploration=False):
        old=self.carried_nav
        tree=self.frontier_tree if self.balanced and exploration else ''
        if self.balanced and old is not None and not old[1].done() and self.carried_tree!=tree:
            await self.stop_navigation(*old);self.carried_nav=None;old=None
        continuing=old is not None and not old[1].done()
        if self.late_request_pending or (self.nav_pending_result is not None and not self.nav_pending_result.done() and not continuing):
            raise RuntimeError('Previous internal navigation request has not finished; refusing overlapping leg')
        if not continuing:self.set_motion(False)
        if self.pose_validation:self.activate_route(pose)
        request=NavigateToPose.Goal();request.pose=copy.deepcopy(pose)
        request.pose.header.stamp=self.get_clock().now().to_msg()
        # Empty behavior_tree selects the same configured tree for Nav2 preemption.
        request.behavior_tree=tree
        send=self.nav.send_goal_async(request)
        handle=await self.wait(send,goal,5.)
        if handle is None:
            self.set_motion(False)
            if old is not None:await self.stop_navigation(*old)
            self.carried_nav=None;self.reserve_late_request(send)
            self.last_travel_reason='nav_acceptance_timeout_or_cancel';return False
        if not handle.accepted:
            self.set_motion(False)
            if old is not None:await self.stop_navigation(*old)
            self.carried_nav=None;self.last_travel_reason='nav_goal_rejected';return False
        result=handle.get_result_async();self.nav_pending_result=result
        if continuing:self.retiring_nav.append(old)
        self.carried_nav=None
        self.set_motion(True,'normal')
        start=self.now();last_sim=start;last_wall=time.monotonic();preempt_deadline=time.monotonic()+5.
        duration=self.leg_timeout if max_duration is None else max_duration
        watchdog=ProgressWatchdog(start,self.progress_timeout,self.progress_distance,self.progress_angle)
        blockage=BlockageWatchdog()
        strict=getattr(self,'recovery_only_when_stuck',False);standstill=ConfirmedStandstill()
        final_check=-1.
        if strict:self.consume_stall()
        initial=self.pose('odom');passed=False
        self.last_travel_reason='running'
        try:
            while not result.done():
                current=self.now()
                if current<last_sim:raise RuntimeError('/clock reset during navigation')
                if current>last_sim:last_sim=current;last_wall=time.monotonic()
                self.retiring_nav=[x for x in self.retiring_nav if not x[1].done()]
                if self.retiring_nav and time.monotonic()>preempt_deadline:
                    raise RuntimeError('Nav2 did not terminate the preempted goal')
                p=self.pose()
                if getattr(self,'exploration_enabled',False):self.observe_exploration_pose(p)
                if p:
                    f=NavigateToPose.Feedback();f.current_pose=self.make_pose(p[:2],p[2])
                    f.distance_remaining=float(math.dist(p[:2],(goal.request.pose.pose.position.x,goal.request.pose.pose.position.y)))
                    f.navigation_time=Duration(seconds=max(0.,current-mission_start)).to_msg()
                    goal.publish_feedback(f)
                if self.pose_validation:self.update_route_commitment()
                odom_pose=self.pose('odom');progressed=watchdog.observe(current,odom_pose)
                self.observe_normal_progress(odom_pose)
                self.status_state.update(leg_elapsed_sim_s=current-start,
                    leg_no_progress_sim_s=current-watchdog.last_progress)
                if goal.is_cancel_requested:reason='canceled'
                elif current-start>duration:reason='leg_timeout'
                elif current-mission_start>self.timeout:reason='mission_timeout'
                elif time.monotonic()-last_wall>30.:reason='clock_stalled'
                elif strict and self.observe_confirmed_stall(standstill,pose,odom_pose):
                    reason='confirmed_navigation_stall'
                elif not strict and getattr(self,'retreat_on_stall',False) and blockage.observe(current,odom_pose,getattr(self,'egress_block_stamp',-1.)):
                    reason='obstacle_blocked'
                elif not strict and not progressed:reason='no_odometry_progress'
                else:reason=None
                if reason:self.last_travel_reason=reason;return False
                if exploration and current-final_check>=.5 and getattr(self,'final_goal_value',None):
                    final_check=current
                    final=self.make_pose(self.final_goal_value[:2],self.final_goal_value[2])
                    if self.final_goal_visible(final):
                        self.finish_committed=True
                        self.last_travel_reason='final_goal_visible'
                        return True  # finally cancels/awaits this waypoint before the final leg
                if getattr(self,'narrow_enabled',False) and self.plan_narrow_passage(pose) is not None:
                    self.last_travel_reason='narrow_passage_requested';return False
                if not strict and getattr(self,'rrt_enabled',False) and self.local_detour_needed(pose):
                    self.last_travel_reason='local_route_obstructed';return False
                corner=self.corner_request(pose) if not strict and self.corner_enabled and not self.balanced else None
                if corner is not None:
                    self.pending_corner=corner;self.last_travel_reason='corner_manoeuvre_required'
                    return False
                if exploration and p:
                    distance=math.dist(p[:2],(pose.pose.position.x,pose.pose.position.y))
                    moved=math.dist(odom_pose[:2],initial[:2]) if odom_pose and initial else 0.
                    handover=(self.route_handover_ready(p,pose) if self.pose_validation else
                              distance<=self.frontier_arrival or (distance<=self.handover_distance and moved>=self.handover_progress))
                    if self.pose_validation and not handover:
                        handover=self.radius_frontier_ready(p,pose,moved)
                    self.status_state.update(frontier_remaining_m=distance,frontier_handover_m=self.handover_distance)
                    observed=(self.frontier_observed(odom_pose,initial,start,self.exploration_leg_generation)
                              if odom_pose and getattr(self,'exploration_enabled',False) else False)
                    handover=handover or observed
                    if handover:
                        # Keep the same running navigator until the next target is
                        # accepted. No cancel, no artificial STOP and no pause.
                        self.nav_failures=[]
                        passed=True;self.carried_nav=(handle,result);self.carried_pose=pose;self.carried_tree=tree
                        self.carried_initial_odom=initial
                        self.carried_radius_handover=handover and not observed and distance>self.frontier_arrival
                        self.last_travel_reason=('frontier_observed_on_route' if observed else 'frontier_position_reached' if distance<=self.frontier_arrival
                                                 else 'frontier_handover_ready')
                        return True
                await self.sleep(.05)
            self.last_travel_reason='nav_succeeded' if result.result().status==GoalStatus.STATUS_SUCCEEDED else 'nav_failed'
            if self.last_travel_reason=='nav_failed':self.record_nav_failure()
            else:self.nav_failures=[]
            if (strict and self.last_travel_reason=='nav_failed'
                and (standstill.last_progress is None or self.now()-standstill.last_progress>3.5)):
                # A fast planner/controller failure is not itself a stall.
                # With its action already terminal, observe the remaining
                # standstill window before authorizing any physical retreat.
                self.set_motion(False);until=self.now()+3.2;wall=time.monotonic()
                while self.now()<until and not goal.is_cancel_requested:
                    current=self.now()
                    if current-start>duration or current-mission_start>self.timeout or time.monotonic()-wall>5.:break
                    if self.observe_confirmed_stall(standstill,pose,self.pose('odom')):
                        self.last_travel_reason='confirmed_navigation_stall';break
                    evidence=self.stall_evidence
                    if not evidence.get('scene_ready') or not (evidence.get('near_obstacle') or evidence.get('monitor_stop_recent')):break
                    await self.sleep(.05)
            return result.result().status==GoalStatus.STATUS_SUCCEEDED
        finally:
            self.last_travel_elapsed=max(0.,self.now()-start)
            if not passed:
                self.set_motion(False)
                if not result.done():await self.stop_navigation(handle,result)
                await self.stop_carried_navigation()

    async def finish_carried_navigation(self,goal,mission_start):
        """If no successor is available, finish the existing waypoint, not stop early."""
        if self.carried_nav is None:return False
        handle,result=self.carried_nav;target=self.carried_pose
        start=self.now();last_sim=start;last_wall=time.monotonic()
        watchdog=ProgressWatchdog(start,self.progress_timeout,self.progress_distance,self.progress_angle)
        try:
            while not result.done():
                now=self.now()
                if now>last_sim:last_sim=now;last_wall=time.monotonic()
                p=self.pose()
                if goal.is_cancel_requested or now<start or now-start>self.leg_timeout or now-mission_start>self.timeout or time.monotonic()-last_wall>5.:return False
                normal_pose=self.pose('odom');self.observe_normal_progress(normal_pose)
                if not watchdog.observe(now,normal_pose):return False
                if getattr(self,'carried_radius_handover',False) and p and normal_pose:
                    initial=getattr(self,'carried_initial_odom',None)
                    moved=math.dist(normal_pose[:2],initial[:2]) if initial is not None else 0.
                    if self.radius_frontier_ready(p,target,moved):return True
                if p and math.dist(p[:2],(target.pose.position.x,target.pose.position.y))<=self.frontier_arrival:return True
                await self.sleep(.05)
            return result.result().status==GoalStatus.STATUS_SUCCEEDED
        finally:
            await self.stop_carried_navigation();self.set_motion(False)

    def record_nav_failure(self):
        p=self.pose('odom');now=self.now()
        if p is None:return
        self.nav_failures=[(t,q) for t,q in self.nav_failures
                           if 0<=now-t<=30. and math.dist(p[:2],q[:2])<=.12]
        self.nav_failures.append((now,p))

    def recovery_warranted(self):
        if getattr(self,'recovery_only_when_stuck',False):return bool(getattr(self,'confirmed_stall',False))
        return (self.last_travel_reason in ('no_odometry_progress','obstacle_blocked','local_route_obstructed','corner_manoeuvre_required','frontier_pose_unreachable') or
                (self.last_travel_reason=='nav_failed' and len(self.nav_failures)>=2) or
                (self.last_travel_reason=='nav_failed' and self.last_travel_elapsed>=self.progress_timeout))

    async def recover_once(self, goal, mission_start, target):
        """One bounded map-checked recovery: left, right or backward."""
        if not self.recovery_warranted():
            self.report('recovery_refused',reason=('no_confirmed_navigation_stall'
                if getattr(self,'recovery_only_when_stuck',False) else 'no_navigation_stall'));return False
        await self.stop_carried_navigation();self.set_motion(False)
        if goal.is_cancel_requested or self.now()-mission_start>=self.timeout:return False
        if self.late_request_pending or (self.nav_pending_result is not None and not self.nav_pending_result.done()):return False
        if not self.recovery_warranted():
            self.report('recovery_refused',reason='no_navigation_stall');return False
        self.recovery_audit=[]
        async def attempt(name,method):
            before=self.status_state
            success=await method(goal,mission_start,target)
            details=self.status_state if self.status_state is not before else {}
            self.recovery_audit.append({'stage':name,'success':bool(success),
                'state':details.get('state'),'reason':details.get('reason') or ('completed' if success else 'precondition_refused'),
                'rejections':details.get('rejections',[])})
            return success
        if ((self.recovery_total_limit and self.recovery_count>=self.recovery_total_limit)
            or (self.recovery_limit and self.recovery_consecutive>=self.recovery_limit)):
            self.report('recovery_refused',reason='recovery_budget_exhausted');return False
        p=self.pose();initial_odom=self.pose('odom')
        if p is None or initial_odom is None or self.map is None or self.now()-self.map_stamp>5.:return False
        if getattr(self,'recovery_only_when_stuck',False):
            # An initially clear body can use all eight swept directions.
            # Only if none can be started, try the special overlap egress.
            if await attempt('nearest_checked_exit',self.recover_checked_retreat):return True
            if self.detour_action_started:return False
        if getattr(self,'egress_enabled',False):
            if await attempt('receding_exit',self.recover_egress):return True
            if self.egress_action_started:return False
        if getattr(self,'recovery_only_when_stuck',False) and getattr(self,'lateral_release_enabled',False):
            if await attempt('short_lateral_separation',self.recover_lateral_release):return True
            if self.lateral_release_started:return False
        if getattr(self,'recovery_only_when_stuck',False):
            return False
        if getattr(self,'rrt_enabled',False):
            if await attempt('local_detour',self.recover_local_detour):return True
            if self.detour_action_started:return False
        if getattr(self,'checked_retreat_enabled',False):
            return await attempt('checked_retreat',self.recover_checked_retreat)
        if getattr(self,'retreat_on_stall',False):return await self.recover_translation(goal,mission_start,target)
        corner=(self.pending_corner or self.corner_request(target)) if self.corner_enabled else None
        if self.corner_enabled and (self.last_travel_reason=='corner_manoeuvre_required' or (self.balanced and corner is not None)):
            self.pending_corner=corner or self.pending_corner
            if await self.recover_corner(goal,mission_start,target):return True
            if self.corner_action_started:return False
        if self.forward_enabled:
            if await self.recover_forward(goal,mission_start,target):return True
            if self.forward_action_started:return False
        if self.corner_enabled:
            if await self.recover_corner(goal,mission_start,target):return True
            if self.corner_action_started:return False
        return await self.recover_translation(goal,mission_start,target)

    async def recover_translation(self,goal,mission_start,target):
        p=self.pose();initial_odom=self.pose('odom')
        if (goal.is_cancel_requested or self.now()-mission_start>=self.timeout or p is None or initial_odom is None
            or self.map is None or self.now()-self.map_stamp>5. or self.late_request_pending
            or (self.nav_pending_result is not None and not self.nav_pending_result.done())):return False
        options=recovery_translations(FrontierMap(self.map,self.clearance),p,
            (target.pose.position.x,target.pose.position.y),self.recovery_distance,
            self.camera_stamps,self.now(),self.recovery_half_length,self.recovery_half_width,
            use_depth_obstacles=getattr(self,'use_depth_obstacles',False))
        selected=None
        if hasattr(self,'retreat_memory'):
            options=[v for _,v in sorted(enumerate(options),key=lambda item:
                self.retreat_memory.penalty(item[1]['direction'],initial_odom,self.now())+.02*item[0])]
        for option in options:
            if option['direction'] in self.recovery_tried:continue
            candidate_client=self.backup if option['direction']=='backward' else self.nav
            if candidate_client.server_is_ready():
                selected=option;client=candidate_client;break
        if selected is None:
            self.report('recovery_refused',reason='no_safe_recovery_translation',
                        tried_directions=sorted(self.recovery_tried));return False
        direction=selected['direction'];dx,dy=selected['dx'],selected['dy']
        self.last_recovery_direction=direction
        distance=math.hypot(dx,dy);cameras=selected['cameras']
        if direction=='backward':
            req=BackUp.Goal();req.target.x=distance;req.speed=self.recovery_speed
            req.time_allowance=Duration(seconds=8.).to_msg();mode='recovery_reverse'
        else:
            req=NavigateToPose.Goal();req.pose=self.make_pose(selected['xy'],p[2])
            req.behavior_tree=self.recovery_tree;mode='recovery_lateral'
        send=client.send_goal_async(req);handle=await self.wait(send,goal,5.)
        if handle is None:self.reserve_late_request(send);return False
        if not handle.accepted:return False
        result=handle.get_result_async();self.nav_pending_result=result
        self.recovery_count+=1;self.recovery_consecutive+=1;self.recovery_tried.add(direction)
        state='recovery_reverse' if direction=='backward' else 'recovery_'+direction
        self.report(state,distance_m=distance,speed_limit_mps=self.recovery_speed,
                    target=list(selected['xy']),clearance_m=selected['clearance_m'])
        self.get_logger().info(f'T5 recovery {direction}: {distance:.2f} m, limit {self.recovery_speed:.2f} m/s')
        self.set_motion(True,mode);start=self.now();last_sim=start;last_wall=time.monotonic()
        try:
            while not result.done():
                now=self.now()
                if now>last_sim:last_sim=now;last_wall=time.monotonic()
                odom_pose=self.pose('odom')
                if goal.is_cancel_requested:reason='canceled'
                elif now<start:reason='clock_reset'
                elif now-start>8.:reason='recovery_timeout'
                elif now-mission_start>self.timeout:reason='mission_timeout'
                elif time.monotonic()-last_wall>5.:reason='clock_stalled'
                elif self.pose() is None or now-self.map_stamp>5.:reason='map_or_tf_stale'
                elif odom_pose is None:reason='odometry_missing'
                elif math.dist(initial_odom[:2],odom_pose[:2])>distance+.05:reason='displacement_limit'
                elif abs(wrap(odom_pose[2]-initial_odom[2]))>.35:reason='heading_limit'
                elif (getattr(self,'use_depth_obstacles',False) and camera_problems(now,self.camera_stamps,cameras)):reason='camera_not_fresh'
                else:reason=None
                if reason:
                    self.report('recovery_failed',direction=direction,reason=reason)
                    self.get_logger().info(f'T5 recovery {direction} stopped: {reason}')
                    return False
                await self.sleep(.05)
            final_odom=self.pose('odom')
            moved=math.dist(initial_odom[:2],final_odom[:2]) if final_odom is not None else 0.
            ox,oy=((final_odom[0]-initial_odom[0],final_odom[1]-initial_odom[1])
                   if final_odom is not None else (0.,0.))
            c,s=math.cos(initial_odom[2]),math.sin(initial_odom[2])
            progress=((c*ox+s*oy)*dx+(-s*ox+c*oy)*dy)/distance
            ok=(result.result().status==GoalStatus.STATUS_SUCCEEDED
                and progress>=.5*distance and moved<=distance+.05
                and final_odom is not None and abs(wrap(final_odom[2]-initial_odom[2]))<=.35)
            self.report('recovery_complete' if ok else 'recovery_failed',direction=direction,
                        moved_m=moved,progress_m=progress)
            self.get_logger().info(f'T5 recovery finished: {direction}, progress={progress:.3f} m, success={ok}')
            return ok
        finally:
            self.set_motion(False)
            if not result.done():await self.stop_navigation(handle,result)

    async def execute(self,goal):
        result=NavigateToPose.Result();start=self.now();excluded=[];extra_time=0.;extra_distance=0.
        final=goal.request.pose;gx,gy=final.pose.position.x,final.pose.position.y
        self.final_goal_value=[gx,gy,yaw(final.pose.orientation)]
        self.finish_committed=False;self.final_completion={}
        if self.pose_validation:
            self.final_goal_value=[gx,gy,yaw(final.pose.orientation)]
            self.active_route=None;self.active_route_target=None;self.passage_locked=False
            self.selected_path=None;self.pose_selection_failures=0;self.rejected_poses.clear()
            self.frontier_ranking.visits.clear()
            self.frontier_ranking.view_visits.clear()
        if getattr(self,'exploration_enabled',False):self.reset_exploration()
        if getattr(self,'narrow_enabled',False):self.reset_narrow_passage()
        self.recovery_count=0;self.recovery_consecutive=0;self.recovery_tried=set()
        self.recovery_episode_attempts=0;self.normal_progress_anchor=None;self.final_navigation_failures=0
        self.nav_failures=[];self.pending_corner=None
        self.recovery_selection={}
        if getattr(self,'recovery_only_when_stuck',False):self.consume_stall()
        if hasattr(self,'retreat_memory'):self.retreat_memory.clear()
        exhausted=False;no_frontiers=0;last_empty_generation=None;empty_recovery_tried=False;failures=0;last_clock=self.now();last_progress=time.monotonic()
        try:
            # Judge may send a goal immediately after Action discovery; hold it until dependencies are ready.
            ready_deadline=time.monotonic()+180.
            while not (self.pose() and self.map and self.nav.server_is_ready() and self.planner.server_is_ready()):
                if goal.is_cancel_requested:goal.canceled();return result
                if time.monotonic()>ready_deadline:raise RuntimeError('T5 readiness timeout: map/TF/Nav2')
                self.report('waiting_for_map_tf_nav2');await self.sleep(.2)
            start=self.now()
            while rclpy.ok():
                if goal.is_cancel_requested:goal.canceled();return result
                now=self.now()
                if now<last_clock:raise RuntimeError('/clock reset; restart fresh T5 pair')
                if now>last_clock:last_progress=time.monotonic();last_clock=now
                if now-start>self.timeout or time.monotonic()-last_progress>30:raise RuntimeError('mission timeout or stalled /clock')
                p=self.pose()
                if p is None or now-self.map_stamp>5.:
                    await self.stop_carried_navigation();self.set_motion(False)
                    self.report('waiting_for_fresh_map_tf');await self.sleep(.2);continue
                direct=self.final_goal_visible(final)
                if direct:self.finish_committed=True
                goal_available=direct or await self.reachable_goal(final,goal)
                exploring=(not self.finish_committed and not exhausted and extra_time<self.budget
                           and extra_distance<self.distance_budget)
                candidates=[]
                if exploring or not goal_available:
                    grid=(self.route_geometry()[0] if self.pose_validation else FrontierMap(self.map,self.clearance))
                    candidates=(self.exploration_candidates(grid,p,(gx,gy),[xy for xy,until in excluded if until>now],now,goal_available)
                        if getattr(self,'exploration_enabled',False) else
                        grid.candidates(p[:2],(gx,gy),[xy for xy,until in excluded if until>now],
                        **({'ranking':self.frontier_ranking} if self.pose_validation else {})))
                    # Avoid completing the physical Judge goal while a deliberate branch visit is pending.
                    if goal_available:candidates=[x for x in candidates if math.dist(x['xy'],(gx,gy))>.8]
                if candidates and self.pose_validation:
                    if goal_available:
                        candidates=[x for x in candidates if 2*x['distance']<=self.distance_budget-extra_distance]
                    selected=await self.select_frontier_pose(candidates,p,goal) if candidates else None
                    if selected is not None:candidates=[selected]
                    elif goal_available:candidates=[]
                    else:
                        await self.stop_carried_navigation();self.set_motion(False)
                        self.report('waiting_pose_feasible_frontier',attempt=self.pose_selection_failures)
                        if self.pose_selection_failures>=3 and self.recovery_budget_available():
                            self.last_travel_reason='frontier_pose_unreachable'
                            if await self.recover(goal,start,final):continue
                        if self.pose_selection_failures>self.no_frontier_limit:
                            raise RuntimeError('no pose-feasible frontier after repeated map observations')
                        await self.sleep(.2);continue
                if goal_available and (not exploring or not candidates):
                    # Brief mapping settle avoids finishing on a single transient empty frontier list.
                    if exploring and no_frontiers<2 and not getattr(self,'exploration_enabled',False):
                        if self.map_generation!=last_empty_generation:
                            no_frontiers+=1;last_empty_generation=self.map_generation
                        await self.sleep(.2);continue
                    self.report('final_goal',extra_time_s=extra_time,extra_distance_m=extra_distance)
                    ok=await self.travel(final,goal,start,max_duration=max(1.,self.timeout-(self.now()-start)))
                    p=self.pose()
                    if (ok and p and math.dist(p[:2],(gx,gy))<=self.finish_xy and
                        abs(wrap(p[2]-yaw(final.pose.orientation)))<=self.finish_yaw):
                        if await self.confirm_final_arrival(final,goal,start):
                            goal.succeed();self.report('succeeded',**self.final_completion);return result
                    if not goal.is_cancel_requested and self.recovery_warranted():
                        if await self.recover(goal, start, final): continue
                    failures=self.final_navigation_failures+1;self.final_navigation_failures=failures;exhausted=True
                    if failures>=3:
                        distance=math.dist(p[:2],(gx,gy)) if p else None
                        raise RuntimeError(f'final navigation failed after {failures} attempts: {self.last_travel_reason}; goal=({gx:.3f},{gy:.3f}), remaining_xy_m={distance}')
                    await self.sleep(1.);continue
                if not candidates:
                    if self.carried_nav is not None:
                        xy=(self.carried_pose.pose.position.x,self.carried_pose.pose.position.y)
                        reached=await self.finish_carried_navigation(goal,start)
                        excluded.append((xy,(self.now()+5. if self.pose_validation else float('inf')) if reached else self.now()+self.frontier_retry_s))
                        continue
                    self.set_motion(False)
                    search_diagnostics=dict(getattr(grid,'candidate_diagnostics',{}))
                    retry_at=temporary_frontier_retry(grid,p[:2],(gx,gy),excluded,now,
                        **({'ranking':information_as_preference(self.frontier_ranking) if getattr(self,'exploration_enabled',False)
                            else self.frontier_ranking} if self.pose_validation else {}))
                    if retry_at is not None:
                        no_frontiers=0;last_empty_generation=None
                        self.report('waiting_frontier_retry',retry_in_sim_s=max(0.,retry_at-now),frontier_search=search_diagnostics)
                        await self.sleep(.5);continue
                    # Count fresh map observations, never repeated wall-clock polls
                    # of the same grid when Gazebo runs slower than real time.
                    if self.map_generation!=last_empty_generation:
                        no_frontiers+=1;last_empty_generation=self.map_generation
                    self.report('no_reachable_frontier',attempt=no_frontiers,frontier_search=search_diagnostics)
                    if no_frontiers>=3 and self.recovery_budget_available() and self.recovery_warranted():
                        empty_recovery_tried=True
                        if await self.recover(goal,start,final):
                            no_frontiers=0;last_empty_generation=None;continue
                    if no_frontiers>self.no_frontier_limit:raise RuntimeError('no reachable route or frontier')
                    await self.sleep(1.);continue
                no_frontiers=0;last_empty_generation=None;empty_recovery_tried=False
                if goal_available:
                    candidates=[x for x in candidates if 2*x['distance']<=self.distance_budget-extra_distance]
                    if not candidates:exhausted=True;continue
                candidate=candidates[0]
                # The observation pose stays in known free space and faces useful unknown boundary.
                target=candidate['pose'] if self.pose_validation else self.make_pose(candidate['xy'],p[2])
                self.report('exploring_branch',target=list(candidate['xy']),target_yaw_rad=yaw(target.pose.orientation),
                            target_body_xy_m=[math.cos(p[2])*(candidate['xy'][0]-p[0])+math.sin(p[2])*(candidate['xy'][1]-p[1]),
                                              -math.sin(p[2])*(candidate['xy'][0]-p[0])+math.cos(p[2])*(candidate['xy'][1]-p[1])],
                            final_route_known=goal_available,
                            extra_time_s=extra_time,extra_distance_m=extra_distance,
                            **{key:candidate[key] for key in ('frontier','new_unknown_boundary_m','new_unknown_fraction',
                               'goal_progress_m','backtracking','selection_reason','goal_precheck','low_information',
                               'route_turn_rad','route_tightness_m','predicted_route_coverage',
                               'departure_tier','departure_error_rad','estimated_travel_s',
                               'preferred_approach_yaw','heading_preference','previously_visited','route_retrace_m','route_retrace_tier','information_tier','information_preference_only',
                               'incremental_unknown_boundary_m') if key in candidate})
                self.exploration_candidate=candidate;self.exploration_leg_generation=self.map_generation
                self.observation_cache=None
                before=self.now()
                duration=(min(self.leg_timeout,self.budget-extra_time) if goal_available else self.leg_timeout)
                ok=(await self.travel_with_retreat(target,goal,start,max_duration=duration,exploration=True)
                    if getattr(self,'retreat_on_stall',False) else
                    await self.travel(target,goal,start,max_duration=duration,exploration=True))
                if self.last_travel_reason=='final_goal_visible':
                    exhausted=True;continue
                # Conservative travelled-distance budget: reserve return as well as outbound planned length.
                if goal_available:
                    extra_time+=max(0.,self.now()-before);extra_distance+=2*candidate['distance']
                if not ok:
                    self.report('branch_failed',target=list(candidate['xy']),reason=self.last_travel_reason)
                    recovered=False
                    if not getattr(self,'retreat_on_stall',False) and not goal.is_cancel_requested and self.recovery_warranted():
                        recovered=await self.recover(goal, start, target)
                else:
                    recovered=False
                # Early handover is not proof the viewpoint was reached. Temporarily
                # reserve it; allow revisiting if a corner still hides useful space.
                until=(self.now()+min(2.,self.frontier_retry_s) if ok and self.last_travel_reason=='frontier_handover_ready'
                       else (self.now()+5. if self.pose_validation else float('inf')) if ok else self.now()+(1. if recovered else self.frontier_retry_s))
                # A failed approach/retreat does not prove its unknown boundary
                # was observed. Only the finite waypoint cooldown applies then.
                if self.pose_validation and ok and self.last_travel_reason!='frontier_handover_ready':
                    self.frontier_ranking.record(candidate)
                excluded.append((candidate['xy'],until))
                if not ok:await self.sleep(.2)
        except Exception as error:
            self.get_logger().error(str(error));self.report('aborted',reason=str(error))
            if goal.is_active:
                if goal.is_cancel_requested:goal.canceled()
                else:goal.abort()
            return result
        finally:
            self.set_motion(False)
            try:await self.stop_carried_navigation()
            finally:
                with self.lock:self.busy=False
                if self.context.ok():self.active.publish(Bool(data=False))


def main(args=None):
    rclpy.init(args=args);node=Mission();executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
    try:executor.spin()
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:executor.shutdown();node.destroy_node();node.context.try_shutdown()
