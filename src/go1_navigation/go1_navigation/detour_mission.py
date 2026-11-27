"""Execute a small RRT repair through the existing checked Nav2 chain."""
import math
import time
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path
from .geometry import wrap
from .egress_runtime import live_scene
from .recovery_inputs import serialized
from .route_mission import path_poses
from .rrt_local import SceneCollision,rrt_connect,route_window
from .progress import ProgressWatchdog


class LocalDetour:
    def init_local_detour(self):
        self.rrt_enabled=bool(self.declare_parameter('local_rrt_enabled',True).value)
        self.checked_retreat_enabled=bool(self.declare_parameter('checked_retreat_enabled',True).value)
        self.rrt_budget=float(self.declare_parameter('local_rrt_budget_s',.35).value)
        if not .02<=self.rrt_budget<=.8:raise ValueError('invalid local RRT time budget')
        self.detour_action_started=False;self.detour_sequence=0
        self.detour_check_stamp=-1.
        self.local_route_pub=self.create_publisher(Path,'/t5/local_detour_path',1)

    @serialized
    def detour_scene(self):
        return live_scene(self)

    def local_detour_needed(self,target):
        now=self.now()
        if 0<=now-self.detour_check_stamp<.5:return False
        self.detour_check_stamp=now
        path=self.corner_path;p=self.pose()
        if (path is None or p is None or not -.05<=now-self.corner_path_stamp<=2.5
            or not self.path_matches(path,target)):return False
        choice=route_window(path_poses(path),p)
        if choice is None:return False
        end,guide=choice;scene,_=self.detour_scene()
        if scene is None:return False
        collision=SceneCollision(scene)
        return collision.pose_clear(p) and not collision.path_clear([p,*guide,end])

    async def recover_local_detour(self,goal,mission_start,target):
        self.detour_action_started=False
        if (not getattr(self,'rrt_enabled',False) or goal.is_cancel_requested
            or not self.recovery_warranted() or self.now()-mission_start>=self.timeout
            or self.late_request_pending or (self.nav_pending_result is not None and not self.nav_pending_result.done())
            or not self.follow.server_is_ready()):return False
        scene,reason=self.detour_scene()
        if scene is None:self.report('local_detour_refused',reason=reason);return False
        p=self.pose();initial=self.pose('odom')
        if p is None or initial is None:return False
        if hasattr(self,'retreat_memory') and self.retreat_memory.penalty('rrt_detour',initial,self.now())>=.3:
            self.report('local_detour_refused',reason='recent_ineffective_local_detour');return False
        # A stopped navigator stops publishing plans. Its previous matching
        # route can remain a GUIDE: the entire local repair is proved again
        # against current known occupancy and current sensor hits below.
        route=(self.corner_path if self.corner_path is not None
               and self.path_matches(self.corner_path,target) else None)
        if route is None:
            self.report('local_detour_refused',reason='no_fresh_matching_route');return False
        choice=route_window(path_poses(route),p)
        if choice is None:self.report('local_detour_refused',reason='no_ahead_route_window');return False
        end,guide=choice;collision=SceneCollision(scene)
        self.detour_sequence+=1
        poses,stats=rrt_connect(collision,p,end,guide,time_budget=self.rrt_budget,
            seed=self.detour_sequence,cancel=lambda:goal.is_cancel_requested or self.now()-mission_start>=self.timeout)
        self.report('local_detour_search',search=stats,target=list(end),
                    route_age_sim_s=self.now()-self.corner_path_stamp)
        if poses is None:return False
        return await self.execute_local_path(poses,stats,p,initial,goal,mission_start)

    async def execute_local_path(self,poses,stats,p,initial,goal,mission_start,
                                 controller='DetourFollowPath',state='local_detour',direction='rrt_detour',
                                 duration=20.,displacement=1.15,arc_limit=2.,final_xy=.08,heading_limit=.6,
                                 checker='corner_goal_checker'):
        self.detour_action_started=False
        def refused(reason):
            self.report(state+'_refused',reason=reason);return False
        if (goal.is_cancel_requested or self.now()-mission_start>=self.timeout or self.late_request_pending
            or (self.nav_pending_result is not None and not self.nav_pending_result.done())):return refused('canceled_timeout_or_previous_action_running')
        end=poses[-1]
        # Re-acquire the whole scene after search. A search result is never a lease.
        scene,reason=self.detour_scene();current=self.pose()
        if scene is None:return refused(reason)
        if current is None:return refused('map_tf_missing')
        if goal.is_cancel_requested:return refused('canceled')
        if math.dist(current[:2],p[:2])>.03 or abs(wrap(current[2]-p[2]))>.06:return refused('start_pose_changed')
        transform=scene['map_from_odom'];half=scene['half']
        if not SceneCollision(scene).path_clear([current,*poses]):return refused('full_path_no_longer_clear')
        if stats.get('stopping_pose') is not None and not SceneCollision(scene).segment_clear(end,stats['stopping_pose']):
            return refused('stopping_room_no_longer_clear')
        message=Path();message.header.frame_id='map';message.header.stamp=self.get_clock().now().to_msg()
        message.poses=[self.make_pose(q[:2],q[2]) for q in poses]
        self.local_route_pub.publish(message)
        req=FollowPath.Goal();req.path=message;req.controller_id=controller;req.goal_checker_id=checker
        self.publish_clearance(True,'rrt_path_clear',stats['length_m'],mode='corner_maneuver')
        send=self.follow.send_goal_async(req);handle=await self.wait(send,goal,5.)
        if handle is None:
            self.detour_action_started=True;self.reserve_late_request(send)
            self.publish_clearance(False,'acceptance_uncertain',mode='corner_maneuver');return refused('action_acceptance_unknown')
        if not handle.accepted:
            self.publish_clearance(False,'goal_rejected',mode='corner_maneuver');return refused('controller_goal_rejected')
        result=handle.get_result_async();self.nav_pending_result=result;self.detour_action_started=True
        self.recovery_count+=1;self.recovery_consecutive+=1;self.last_recovery_direction=direction
        if goal.is_cancel_requested:
            self.publish_clearance(False,'canceled',mode='corner_maneuver');self.set_motion(False)
            await self.stop_navigation(handle,result);return False
        self.set_motion(True,'corner_maneuver')
        self.report(state,target=list(end),search=stats,front_facing=controller=='DetourFollowPath',direction=direction)
        start=self.now();last_sim=start;last_wall=time.monotonic();watchdog=ProgressWatchdog(start,3.,.015,.1)
        watchdog.observe(start,initial);reason='running';near=0;travelled=0.;previous=initial;sampled=start
        try:
            while not result.done():
                now=self.now();current=self.pose();o=self.pose('odom')
                if now>last_sim:last_sim=now;last_wall=time.monotonic()
                if goal.is_cancel_requested:reason='canceled'
                elif now<start:reason='clock_reset'
                elif now-start>=duration or now-mission_start>=self.timeout:reason='time_limit'
                elif time.monotonic()-last_wall>5.:reason='clock_stalled'
                elif current is None or o is None:reason='tf_missing'
                elif math.dist(initial[:2],o[:2])>displacement:reason='displacement_limit'
                elif not watchdog.observe(now,o):reason='no_local_progress'
                else:
                    if now-sampled>=.1:
                        travelled+=math.dist(previous[:2],o[:2]);previous=o;sampled=now
                    if travelled>arc_limit:reason='travelled_limit'
                    else:
                        # Monotone path progress; don't jump to an earlier branch.
                        near=min(range(near,min(len(poses),near+30)),key=lambda i:math.dist(current[:2],poses[i][:2])+.15*abs(wrap(current[2]-poses[i][2])))
                        if math.dist(current[:2],poses[near][:2])>.12:reason='path_deviation'
                        elif abs(wrap(current[2]-poses[near][2]))>heading_limit:reason='heading_deviation'
                        else:
                            scene,reason_scene=self.detour_scene()
                            if scene is None:reason=reason_scene
                            elif (scene['half']!=half or math.dist(scene['map_from_odom'][:2],transform[:2])>.03
                                  or abs(wrap(scene['map_from_odom'][2]-transform[2]))>.03):reason='map_or_body_changed'
                            else:
                                # Check the next ~0.4m at 20Hz. CM still checks its own live inputs.
                                collision=SceneCollision(scene)
                                if not collision.path_clear([current,*poses[near:min(len(poses),near+12)]]):reason='swept_path_blocked'
                                elif stats.get('stopping_pose') is not None and not collision.segment_clear(end,stats['stopping_pose']):reason='stopping_room_blocked'
                                elif stats.get('escape_initial_cost') is not None:
                                    problem=self.escape_costmap_problem()
                                    cost=None if problem else self.escape_costmap.at_map(end[:2],scene)
                                    initial_cost=stats['escape_initial_cost']
                                    if problem:reason=problem
                                    elif cost is None or cost>=99:reason='escape_endpoint_became_blocked'
                                    elif (not stats.get('escape_soft_cost_allowed',False) and
                                          (cost>initial_cost or (initial_cost>=10 and cost>=initial_cost))):reason='escape_endpoint_cost_no_longer_lower'
                if reason!='running':break
                self.publish_clearance(True,'rrt_path_clear',max(0.,stats['length_m']-travelled),mode='corner_maneuver')
                await self.sleep(.05)
            if result.done() and reason=='running':reason='action_succeeded' if result.result().status==4 else 'action_failed'
        finally:
            self.publish_clearance(False,'rrt_finished',mode='corner_maneuver');self.set_motion(False)
            if not result.done():await self.stop_navigation(handle,result)
        final=self.pose()
        ok=(reason=='action_succeeded' and not goal.is_cancel_requested and final is not None
            and math.dist(final[:2],end[:2])<=final_xy and abs(wrap(final[2]-end[2]))<=.18)
        self.report(state+'_complete' if ok else state+'_failed',reason=reason,target=list(end),direction=direction)
        return ok
