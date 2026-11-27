"""Normal navigation submode: one owned slow FollowPath through a proven gap."""
import math
import time
from nav2_msgs.action import FollowPath, NavigateToPose
from nav_msgs.msg import Path
from .geometry import wrap
from .narrow_geometry import passage_plan,cross_section,path_reference,measured_passage_heading
from .route_mission import path_poses
from .rrt_local import SceneCollision
from .stall_recovery import ConfirmedStandstill
from .path_alignment import PathAlignment,alignment_plan,route_heading


class NarrowPassage(PathAlignment):
    def init_narrow_passage(self):
        self.narrow_enabled=bool(self.declare_parameter('narrow_passage_enabled',True).value)
        self.narrow_width=float(self.declare_parameter('narrow_passage_max_width_m',0.).value)
        if not math.isfinite(self.narrow_width) or self.narrow_width<0:raise ValueError('invalid narrow passage width')
        self.reset_narrow_passage()
        self.narrow_path_pub=self.create_publisher(Path,'/t5/narrow_path',1)

    def reset_narrow_passage(self):
        self.narrow_status={'state':'idle'};self.narrow_check=-1.
        self.narrow_block_until=-1.;self.narrow_last_exit=None
        self.post_reverse_alignment_pending=False;self.path_alignment_status={'state':'idle'}

    def plan_narrow_passage(self,target,force=False):
        if not getattr(self,'narrow_enabled',False):return None
        now=self.now()
        if now<self.narrow_block_until:return None
        if not self.follow.server_is_ready():return None
        if not force and 0<=now-self.narrow_check<1.:return None
        self.narrow_check=now;p=self.pose()
        if p is None:return None
        if self.narrow_last_exit is not None and math.dist(p[:2],self.narrow_last_exit[:2])<.25:return None
        route=getattr(self,'corner_path',None)
        if (route is None or not self.path_matches(route,target)
            or not -.05<=now-self.corner_path_stamp<=2.5):return None
        grid,_=self.route_geometry()
        if grid is None:return None
        scene,why=self.detour_scene()
        if scene is None:
            self.narrow_status={'state':'unavailable','reason':why};return None
        poses=path_poses(route);collision=SceneCollision(scene);heading=route_heading(poses,p)
        if heading is not None and hasattr(self,'spin') and self.spin.server_is_ready():
            heading=measured_passage_heading(grid,p,heading,scene['half'])
            widths=[cross_section(grid,(p[0]+x*math.cos(heading),p[1]+x*math.sin(heading)),heading,reach=1.2) for x in (.2,.5,.8,1.1)]
            if any(v is not None and 2*scene['half'][1]+.02<=v['width']<=2*scene['half'][1]+.35 for v in widths):
                turn,why=alignment_plan(collision,p,poses,desired_heading=heading)
                if turn is not None:
                    self.narrow_status={'state':'preparing_heading','reason':'entry_alignment','requested_deg':math.degrees(turn['delta'])}
                    return {'alignment_only':True,'alignment':turn}
        plan,why=passage_plan(grid,collision,p,poses,scene['half'],self.narrow_width)
        self.narrow_status={'state':'candidate' if plan else 'normal','reason':why}
        if plan:self.narrow_status.update(width_m=plan['width_m'],entry=plan['entry'],exit=plan['exit'])
        return plan

    async def travel(self,pose,goal,mission_start,max_duration=None,exploration=False):
        if not getattr(self,'narrow_enabled',False):
            return await self.travel_normal(pose,goal,mission_start,max_duration,exploration)
        start=self.now();duration=self.leg_timeout if max_duration is None else max_duration
        alignments=0
        if getattr(self,'post_reverse_alignment_pending',False):
            self.post_reverse_alignment_pending=False
            waiting=self.now();waiting_wall=time.monotonic()
            while True:
                turn=self.plan_path_alignment(pose)
                if turn is not None or self.path_alignment_status.get('state')=='skipped' or self.path_alignment_status.get('reason')=='spin_unavailable':break
                if goal.is_cancel_requested or self.now()>=start+duration or self.now()-mission_start>=self.timeout:return False
                if self.now()-waiting>=1. or time.monotonic()-waiting_wall>=2.:break
                self.set_motion(False);await self.sleep(.05)
            if turn is not None:
                await self.run_path_alignment(turn,goal,mission_start,start+duration);alignments+=1
                if goal.is_cancel_requested or self.late_request_pending or self.last_travel_reason in (
                    'mission_timeout','leg_timeout','clock_reset','clock_stalled'):return False
        while True:
            remaining=duration-(self.now()-start)
            if remaining<=0:self.last_travel_reason='leg_timeout';return False
            ok=await self.travel_normal(pose,goal,mission_start,remaining,exploration)
            if self.last_travel_reason!='narrow_passage_requested':return ok
            # travel_normal has canceled and awaited the navigator's terminal
            # result. Rebuild from the stopped position, not the old moving pose.
            plan=self.plan_narrow_passage(pose,force=True)
            if plan is None:
                self.narrow_block_until=self.now()+3.;continue
            if plan.get('alignment_only'):
                if alignments>=2:
                    self.narrow_block_until=self.now()+3.;continue
                aligned=await self.run_path_alignment(plan['alignment'],goal,mission_start,start+duration);alignments+=1
                if goal.is_cancel_requested or self.late_request_pending or self.last_travel_reason in (
                    'mission_timeout','leg_timeout','clock_reset','clock_stalled'):return False
                self.narrow_block_until=self.now()+(0. if aligned else 3.);self.narrow_check=-1.
                continue
            passed=await self.run_narrow_passage(plan,pose,goal,mission_start,start+duration)
            if goal.is_cancel_requested or self.last_travel_reason in (
                'confirmed_navigation_stall','mission_timeout','leg_timeout','clock_reset','clock_stalled'):
                return False
            if passed:self.narrow_last_exit=tuple(plan['exit'])
            self.narrow_block_until=self.now()+(2. if passed else 8.)
            # Replan to the SAME mission target. A local failure is not a claim
            # that the global route is unreachable and is not a recovery permit.

    async def run_narrow_passage(self,plan,target,goal,mission_start,leg_deadline):
        if (goal.is_cancel_requested or self.late_request_pending or
            self.now()>=leg_deadline or self.now()-mission_start>=self.timeout or
            (self.nav_pending_result is not None and not self.nav_pending_result.done())):return False
        scene,why=self.detour_scene();p=self.pose();o=self.pose('odom')
        if scene is None or p is None or o is None:return False
        poses=plan['poses'];collision=SceneCollision(scene)
        if (math.dist(p[:2],poses[0][:2])>.03 or abs(wrap(p[2]-poses[0][2]))>.05
            or not collision.path_clear([p,*poses])
            or not collision.segment_clear(poses[-1],plan['stopping_pose'])):return False
        message=Path();message.header.frame_id='map';message.header.stamp=self.get_clock().now().to_msg()
        message.poses=[self.make_pose(q[:2],q[2]) for q in poses]
        self.narrow_path_pub.publish(message)
        request=FollowPath.Goal();request.path=message
        request.controller_id='NarrowFollowPath';request.goal_checker_id='narrow_goal_checker'
        send=self.follow.send_goal_async(request);handle=await self.wait(send,goal,5.)
        if handle is None:
            self.reserve_late_request(send);self.last_travel_reason='narrow_acceptance_uncertain';return False
        if not handle.accepted:self.last_travel_reason='narrow_rejected';return False
        result=handle.get_result_async();self.nav_pending_result=result
        if goal.is_cancel_requested:
            self.set_motion(False);await self.stop_navigation(handle,result)
            self.last_travel_reason='canceled';return False
        # Dedicated CM has the same StopZone with a shorter approach horizon.
        # Guard requires a continuously refreshed full-sweep proof for this mode.
        self.set_motion(True,'narrow_passage')
        self.publish_clearance(True,'narrow_sweep_clear',mode='narrow_passage')
        start=self.now();last_sim=start;last_wall=time.monotonic();near=0;reason='running'
        standstill=ConfirmedStandstill();self.consume_stall()
        transform=scene['map_from_odom'];half=scene['half']
        self.narrow_status={**self.narrow_status,'state':'aligning','width_m':plan['width_m'],
                            'entry':plan['entry'],'exit':plan['exit'],'heading_rad':plan['heading'],
                            'segment_shortened':plan.get('segment_shortened',False),
                            'checked_channel':'/t5/cmd_narrow_checked','max_speed_mps':.10}
        try:
            while not result.done():
                now=self.now();p=self.pose();o=self.pose('odom')
                if now>last_sim:last_sim=now;last_wall=time.monotonic()
                if goal.is_cancel_requested:reason='canceled'
                elif now<start:reason='clock_reset'
                elif now>=leg_deadline:reason='leg_timeout'
                elif now-mission_start>=self.timeout:reason='mission_timeout'
                elif now-start>25.:reason='narrow_time_limit'
                elif time.monotonic()-last_wall>5.:reason='clock_stalled'
                elif p is None or o is None:reason='tf_missing'
                else:
                    near,cross_error,heading_error=path_reference(poses,p,near)
                    side_room=max(.015,(plan['width_m']-2*half[1])/2.-.005)
                    cross_limit=min(.03,side_room);heading_limit=min(.10,max(.04,side_room/half[0]))
                    self.narrow_status.update(cross_track_m=cross_error,heading_error_rad=heading_error,
                        cross_track_limit_m=cross_limit,heading_limit_rad=heading_limit)
                    scene,why=self.detour_scene()
                    if scene is None:reason=why
                    elif (scene['half']!=half or math.dist(scene['map_from_odom'][:2],transform[:2])>.03
                          or abs(wrap(scene['map_from_odom'][2]-transform[2]))>.03):reason='map_or_body_changed'
                    elif cross_error>cross_limit:reason='narrow_path_deviation'
                    elif heading_error>heading_limit:reason='narrow_heading_deviation'
                    else:
                        collision=SceneCollision(scene)
                        if (not collision.path_clear([p,*poses[near:]]) or
                            not collision.segment_clear(poses[-1],plan['stopping_pose'])):reason='narrow_sweep_blocked'
                        elif self.observe_confirmed_stall(standstill,target,o):reason='confirmed_navigation_stall'
                        else:
                            self.publish_clearance(True,'narrow_sweep_clear',mode='narrow_passage')
                            self.observe_normal_progress(o)
                            if getattr(self,'exploration_enabled',False):self.observe_exploration_pose(p)
                            aligned=(math.dist(p[:2],plan['entry'][:2])<.12 and abs(wrap(p[2]-plan['heading']))<.12)
                            if aligned or near>=plan.get('entry_index',5):self.narrow_status['state']='crossing'
                            feedback=NavigateToPose.Feedback();feedback.current_pose=self.make_pose(p[:2],p[2])
                            feedback.distance_remaining=float(math.dist(p[:2],(goal.request.pose.pose.position.x,goal.request.pose.pose.position.y)))
                            goal.publish_feedback(feedback)
                if reason!='running':break
                await self.sleep(.05)
            if result.done() and reason=='running':reason='narrow_succeeded' if result.result().status==4 else 'narrow_action_failed'
        finally:
            self.publish_clearance(False,'narrow_finished',mode='narrow_passage')
            self.set_motion(False)
            if not result.done():await self.stop_navigation(handle,result)
        p=self.pose();success=(reason=='narrow_succeeded' and p is not None and
            math.dist(p[:2],poses[-1][:2])<=.06 and abs(wrap(p[2]-poses[-1][2]))<=.15 and not goal.is_cancel_requested)
        self.last_travel_reason=reason
        self.narrow_status.update(state='complete' if success else 'stopped',reason=reason)
        return success
