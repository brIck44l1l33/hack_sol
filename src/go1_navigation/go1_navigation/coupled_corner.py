"""A single owned FollowPath action for simultaneous translation and rotation."""
import math
import time
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path
from .geometry import yaw,wrap
from .policy import CAMERAS,camera_problems
from .corner import path_corner
from .route_geometry import corner_goal,coupled_corner_path
from .route_mission import path_poses


class CoupledCorner:
    def init_coupled_corner(self):
        from rclpy.action import ActionClient
        self.init_local_detour()
        self.coupled_corner_enabled=bool(self.declare_parameter('coupled_corner_enabled',True).value)
        self.corner_radius=float(self.declare_parameter('corner_search_radius_m',1.).value)
        self.corner_duration=float(self.declare_parameter('corner_duration_s',20.).value)
        if not 0<self.corner_radius<=1. or not 0<self.corner_duration<=20.:raise ValueError('invalid corner bounds')
        self.follow=ActionClient(self,FollowPath,'/t5_nav/follow_path',callback_group=self.group)

    def corner_request(self,target):
        if not self.coupled_corner_enabled:return self.corner_request_legacy(target)
        if not self.corner_enabled or 'corner' in self.recovery_tried:return None
        path=self.active_route if self.active_route is not None and self.path_matches(self.active_route,target) else None
        if path is None:
            if self.corner_path is None or not 0<=self.now()-self.corner_path_stamp<=2.5:return None
            path=self.corner_path
        p=self.pose()
        if p is None or not self.path_matches(path,target):return None
        poses=path_poses(path)
        if len(poses)<3 or min(math.dist(p[:2],q[:2]) for q in poses)>.25:return None
        return path_corner([q[:2] for q in poses],p,lookahead=.8,threshold=.55,
                           headings=[q[2] for q in poses],prefer_forward=getattr(self,'front_facing',False))

    async def recover_corner(self,goal,mission_start,target):
        if not self.coupled_corner_enabled:return await self.recover_corner_legacy(goal,mission_start,target)
        self.corner_action_started=False
        request=self.pending_corner or self.corner_request(target);self.pending_corner=None
        start_pose=self.pose();initial=self.pose('odom')
        if (request is None or start_pose is None or initial is None or 'corner' in self.recovery_tried
            or self.map is None or self.now()-self.map_stamp>5. or goal.is_cancel_requested
            or (getattr(self,'use_depth_obstacles',False) and camera_problems(self.now(),self.camera_stamps,CAMERAS)) or not self.follow.server_is_ready()):return False
        path=self.active_route if self.active_route is not None and self.path_matches(self.active_route,target) else self.corner_path
        if path is None:return False
        choice=corner_goal(path_poses(path),start_pose,request['heading'],self.recovery_half_length,self.corner_radius)
        if choice is None:return False
        end,guide=choice;_,collision=self.route_geometry()
        if collision is None:return False
        poses=coupled_corner_path(collision,start_pose,end,guide,radius=self.corner_radius)
        if poses is None:
            self.report('corner_refused',reason='no_feasible_coupled_path');return False
        arc=sum(math.dist(a[:2],b[:2]) for a,b in zip(poses,poses[1:]))
        if arc>1.6:
            self.report('corner_refused',reason='corner_path_too_long');return False
        # The map and pose may have changed while the bounded search ran.
        current=self.pose();_,collision=self.route_geometry()
        if (goal.is_cancel_requested or current is None or math.dist(current[:2],start_pose[:2])>.05
            or abs(wrap(current[2]-start_pose[2]))>.1 or self.now()-self.map_stamp>5.
            or collision is None or not collision.path_clear([current,*poses]) or (getattr(self,'use_depth_obstacles',False) and camera_problems(self.now(),self.camera_stamps,CAMERAS))):return False
        message=Path();message.header.frame_id='map';message.header.stamp=self.get_clock().now().to_msg()
        message.poses=[self.make_pose(p[:2],p[2]) for p in poses]
        req=FollowPath.Goal();req.path=message;req.controller_id='CornerFollowPath';req.goal_checker_id='corner_goal_checker'
        self.publish_clearance(True,'coupled_path_clear',arc,mode='corner_maneuver')
        send=self.follow.send_goal_async(req);handle=await self.wait(send,goal,5.)
        if handle is None:
            self.corner_action_started=True;self.reserve_late_request(send)
            self.publish_clearance(False,'acceptance_uncertain',mode='corner_maneuver');return False
        if not handle.accepted:
            self.publish_clearance(False,'goal_rejected',mode='corner_maneuver');return False
        result=handle.get_result_async();self.nav_pending_result=result;self.corner_action_started=True
        self.recovery_count+=1;self.recovery_consecutive+=1;self.recovery_tried.add('corner')
        if goal.is_cancel_requested:
            self.publish_clearance(False,'canceled',mode='corner_maneuver')
            await self.stop_navigation(handle,result);return False
        self.passage_locked=True
        self.report('corner_maneuver',target=list(end[:2]),heading_rad=end[2],path_length_m=arc,
                    controller_profile=self.controller_profile,combined_translation_rotation=True)
        self.set_motion(True,'corner_maneuver');start=self.now();last_sim=start;last_wall=time.monotonic()
        generation=None;reason='running';last_odom=initial;travelled=0.;progress_stamp=start
        try:
            while not result.done():
                now=self.now();p=self.pose();o=self.pose('odom')
                if now>last_sim:last_sim=now;last_wall=time.monotonic()
                if goal.is_cancel_requested:reason='canceled'
                elif now<start:reason='clock_reset'
                elif now-start>=self.corner_duration:reason='corner_timeout'
                elif now-mission_start>=self.timeout:reason='mission_timeout'
                elif time.monotonic()-last_wall>5.:reason='clock_stalled'
                elif p is None or o is None or self.now()-self.map_stamp>5.:reason='map_or_tf_stale'
                elif (getattr(self,'use_depth_obstacles',False) and camera_problems(now,self.camera_stamps,CAMERAS)):reason='camera_not_fresh'
                elif math.dist(o[:2],initial[:2])>self.corner_radius+.15:reason='displacement_limit'
                else:
                    if now-progress_stamp>=.1:
                        travelled+=math.dist(o[:2],last_odom[:2]);last_odom=o;progress_stamp=now
                    near=min(range(len(poses)),key=lambda i:math.dist(p[:2],poses[i][:2])+.1*abs(wrap(p[2]-poses[i][2])))
                    if travelled>2.:reason='travelled_distance_limit'
                    elif math.dist(p[:2],poses[near][:2])>.18:reason='path_deviation'
                    elif abs(wrap(p[2]-poses[near][2]))>.6:reason='heading_deviation'
                    else:
                        _,collision=self.route_geometry()
                        clear=collision.pose_clear(p)
                        if generation!=self.map_generation:
                            generation=self.map_generation
                            clear=clear and collision.path_clear([p,*poses[near:]])
                        self.publish_clearance(clear,'coupled_path_clear' if clear else 'coupled_path_blocked',
                                               max(0.,arc-travelled),mode='corner_maneuver')
                        if not clear:reason='coupled_path_blocked'
                if reason!='running':break
                await self.sleep(.05)
            if result.done() and reason=='running':reason='action_succeeded' if result.result().status==4 else 'action_failed'
        finally:
            self.publish_clearance(False,'corner_finished',mode='corner_maneuver');self.set_motion(False)
            if not result.done():await self.stop_navigation(handle,result)
        final=self.pose();final_odom=self.pose('odom')
        ok=(final_odom is not None and math.dist(final_odom[:2],initial[:2])<=self.corner_radius+.15) and (reason=='action_succeeded' and not goal.is_cancel_requested and final is not None
            and math.dist(final[:2],end[:2])<=.08 and abs(wrap(final[2]-end[2]))<=.18)
        self.report('corner_complete' if ok else 'corner_failed',reason=reason,target=list(end[:2]),
                    heading_rad=end[2],combined_translation_rotation=True)
        return ok
