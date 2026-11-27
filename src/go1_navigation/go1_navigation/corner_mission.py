"""Corner action sequencing. Every command still passes through Nav2 and the guard."""
import math
import time
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.duration import Duration
from .geometry import wrap, yaw
from .frontiers import FrontierMap
from .policy import CAMERAS, camera_problems, swept_translation_clear
from .corner import corner_plan, rotation_clear, path_corner


class CornerMission:
    def on_path(self, msg):
        if msg.header.frame_id == 'map':
            self.corner_path = msg
            self.corner_path_stamp = self.now()
            if self.pose_validation:self.accept_route_path(msg)

    def corner_request_legacy(self, target):
        if not self.corner_enabled or 'corner' in self.recovery_tried:
            return None
        path = self.corner_path
        p = self.pose()
        if p is None or path is None or not 0 <= self.now()-self.corner_path_stamp <= 2.5:
            return None
        if len(path.poses) < 3:
            return None
        end = path.poses[-1].pose.position
        if math.hypot(end.x-target.pose.position.x,end.y-target.pose.position.y) > .3:
            return None  # A retired frontier's plan must never trigger a turn.
        points = [(v.pose.position.x,v.pose.position.y) for v in path.poses]
        if min(math.dist(p[:2],v) for v in points) > .25:
            return None
        headings = [yaw(v.pose.orientation) for v in path.poses]
        return path_corner(points,p,headings=headings)

    async def corner_action(self, client, request, mode, state, goal, mission_start,
                            max_shift, max_angle, heading=None):
        """One owned action, with cancellation and live map/TF/camera bounds."""
        self.set_motion(False)
        if not client.server_is_ready():
            return False
        initial=self.pose('odom')
        if initial is None or goal.is_cancel_requested:
            return False
        send=client.send_goal_async(request)
        handle=await self.wait(send,goal,5.)
        if handle is None:
            self.corner_action_started=True
            self.reserve_late_request(send)
            return False
        if not handle.accepted:
            return False
        result=handle.get_result_async();self.nav_pending_result=result
        if not self.corner_action_started:
            self.recovery_count+=1;self.recovery_consecutive+=1
        self.corner_action_started=True;self.recovery_tried.add('corner')
        self.report(state,heading_rad=heading,max_shift_m=max_shift)
        self.set_motion(True,mode)
        start=self.now();last_sim=start;last_wall=time.monotonic();generation=None
        try:
            while not result.done():
                now=self.now()
                if now>last_sim:last_sim=now;last_wall=time.monotonic()
                p=self.pose();o=self.pose('odom');reason=None
                if goal.is_cancel_requested:reason='canceled'
                elif now<start:reason='clock_reset'
                elif now-start>12.:reason='corner_timeout'
                elif now-mission_start>self.timeout:reason='mission_timeout'
                elif time.monotonic()-last_wall>5.:reason='clock_stalled'
                elif p is None or o is None or self.map is None or now-self.map_stamp>5.:reason='map_or_tf_stale'
                elif (getattr(self,'use_depth_obstacles',False) and camera_problems(now,self.camera_stamps,CAMERAS)):reason='camera_not_fresh'
                elif math.dist(o[:2],initial[:2])>max_shift:reason='displacement_limit'
                elif abs(wrap(o[2]-initial[2]))>max_angle:reason='heading_limit'
                elif heading is not None and generation!=self.map_generation:
                    generation=self.map_generation
                    grid=FrontierMap(self.map,self.clearance)
                    if not rotation_clear(grid,p,heading,self.recovery_half_length,self.recovery_half_width):
                        reason='remaining_rotation_blocked'
                if reason:
                    self.report('corner_failed',reason=reason,phase=state)
                    return False
                await self.sleep(.05)
            o=self.pose('odom')
            return (result.result().status==4 and o is not None
                    and math.dist(o[:2],initial[:2])<=max_shift
                    and abs(wrap(o[2]-initial[2]))<=max_angle
                    and not goal.is_cancel_requested)
        finally:
            self.set_motion(False)
            if not result.done():await self.stop_navigation(handle,result)

    async def recover_corner_legacy(self, goal, mission_start, target):
        """Translate to a feasible staging pose, then spin with swept-body checks."""
        self.corner_action_started=False
        request=self.pending_corner or self.corner_request(target)
        self.pending_corner=None
        p=self.pose()
        if request is None or p is None or 'corner' in self.recovery_tried:
            return False
        if (getattr(self,'use_depth_obstacles',False) and camera_problems(self.now(),self.camera_stamps,CAMERAS)):
            return False
        if not self.spin.server_is_ready() or self.now()-self.map_stamp>5.:
            return False
        grid=FrontierMap(self.map,self.clearance)
        plan=corner_plan(grid,p,request,half_length=self.recovery_half_length,
                         half_width=self.recovery_half_width)
        if plan is None:
            self.report('corner_refused',reason='no_swept_free_staging_pose')
            return False
        self.report('corner_planned',target=list(plan['xy']),heading_rad=plan['heading'],
                    shift_m=plan['shift_m'],angle_rad=plan['angle'])
        if plan['shift_m']>.04:
            req=NavigateToPose.Goal();req.pose=self.make_pose(plan['xy'],p[2])
            req.behavior_tree=self.recovery_tree
            if not await self.corner_action(self.nav,req,'corner_positioning','corner_positioning',
                    goal,mission_start,plan['shift_m']+.06,.35):return False
            p=self.pose()
            if p is None or math.dist(p[:2],plan['xy'])>.07:
                self.report('corner_failed',reason='staging_pose_not_reached');return False
        p=self.pose()
        if p is None or self.now()-self.map_stamp>5. or goal.is_cancel_requested:return False
        # Recheck at the ACTUAL pose after staging, not at the planned centre.
        if not rotation_clear(FrontierMap(self.map,self.clearance),p,plan['heading'],
                              self.recovery_half_length,self.recovery_half_width):
            self.report('corner_failed',reason='rotation_blocked_at_actual_pose');return False
        angle=wrap(plan['heading']-p[2])
        if abs(angle)>.15:
            req=Spin.Goal();req.target_yaw=float(angle);req.time_allowance=Duration(seconds=12.).to_msg()
            if not await self.corner_action(self.spin,req,'corner_turn','corner_turn',goal,
                    mission_start,.08,abs(angle)+.15,heading=plan['heading']):return False
        final=self.pose()
        ok=final is not None and abs(wrap(final[2]-plan['heading']))<=.15
        self.report('corner_complete' if ok else 'corner_failed',heading_rad=plan['heading'])
        return ok
