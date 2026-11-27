"""Checked small route-heading rotations, after retreat and before a tight entry."""
import math
import time
from .geometry import wrap
from .rrt_local import SceneCollision


def route_heading(route,robot,lookahead=.45):
    if len(route)<2:return None
    if not all(math.isfinite(v) for p in [robot,*route] for v in p[:2]):return None
    near=min(range(len(route)),key=lambda i:math.dist(route[i][:2],robot[:2]))
    if math.dist(route[near][:2],robot[:2])>.3:return None
    previous=robot[:2];travelled=0.;point=None
    for q in route[near+1:]:
        length=math.dist(previous,q[:2])
        if length<1e-6:continue
        f=min(1.,max(0.,(lookahead-travelled)/length))
        point=(previous[0]+f*(q[0]-previous[0]),previous[1]+f*(q[1]-previous[1]))
        travelled+=length
        if travelled>=lookahead:break
        previous=q[:2]
    if point is None or math.dist(point,robot[:2])<.1:return None
    return math.atan2(point[1]-robot[1],point[0]-robot[0])


def alignment_plan(collision,robot,route,max_turn=math.radians(20),desired_heading=None):
    heading=route_heading(route,robot) if desired_heading is None else desired_heading
    if heading is None or not math.isfinite(heading):return None,'no_local_heading'
    if not math.isfinite(max_turn) or max_turn<=0:return None,'invalid_turn_limit'
    max_turn=min(max_turn,math.radians(20))
    error=wrap(heading-robot[2])
    if abs(error)<.05:return None,'already_aligned'
    delta=max(-max_turn,min(max_turn,error));end=(*robot[:2],wrap(robot[2]+delta))
    if not collision.segment_clear(robot,end):return None,'rotation_sweep_blocked'
    return {'delta':delta,'heading':heading,'start':tuple(robot),'end':end},'ready'


class PathAlignment:
    def plan_path_alignment(self,target):
        self.path_alignment_status={'state':'unavailable'}
        if not hasattr(self,'spin') or not self.spin.server_is_ready():
            self.path_alignment_status['reason']='spin_unavailable';return None
        p=self.pose();grid,_=self.route_geometry();scene,why=self.detour_scene()
        if p is None or grid is None or scene is None:
            self.path_alignment_status['reason']=why if scene is None else 'map_or_pose_missing';return None
        route=grid.route_to(p[:2],(target.pose.position.x,target.pose.position.y))
        from .narrow_geometry import measured_passage_heading
        heading=route_heading(route,p)
        if heading is not None:heading=measured_passage_heading(grid,p,heading,scene['half'])
        plan,why=alignment_plan(SceneCollision(scene),p,route,desired_heading=heading)
        self.path_alignment_status={'state':'candidate' if plan else 'skipped','reason':why}
        return plan

    async def run_path_alignment(self,plan,goal,mission_start,deadline):
        from nav2_msgs.action import Spin
        from rclpy.duration import Duration
        if (goal.is_cancel_requested or self.late_request_pending or self.now()>=deadline
            or self.now()-mission_start>=self.timeout or
            (self.nav_pending_result is not None and not self.nav_pending_result.done())):return False
        if not self.spin.server_is_ready():return False
        p=self.pose();scene,why=self.detour_scene();initial=self.pose('odom')
        if scene is None or p is None or initial is None:return False
        delta=max(-math.radians(20),min(math.radians(20),wrap(plan['end'][2]-p[2])))
        end=(*p[:2],wrap(p[2]+delta))
        if abs(delta)<.025:return True
        if not SceneCollision(scene).segment_clear(p,end):return False
        request=Spin.Goal();request.target_yaw=float(delta);request.time_allowance=Duration(seconds=8.).to_msg()
        send=self.spin.send_goal_async(request);handle=await self.wait(send,goal,5.)
        if handle is None:
            self.reserve_late_request(send);self.last_travel_reason='alignment_acceptance_uncertain';return False
        if not handle.accepted:self.last_travel_reason='alignment_rejected';return False
        result=handle.get_result_async();self.nav_pending_result=result
        if goal.is_cancel_requested:
            self.set_motion(False);await self.stop_navigation(handle,result);return False
        start=self.now();last_sim=start;last_wall=time.monotonic();reason='running'
        transform=scene['map_from_odom'];half=scene['half']
        self.set_motion(True,'path_alignment');self.publish_clearance(True,'rotation_sweep_clear',mode='path_alignment')
        self.path_alignment_status={'state':'turning','requested_deg':math.degrees(delta),
            'route_heading_rad':plan['heading'],'target_yaw_rad':end[2]}
        self.report('aligning_to_path',**{k:v for k,v in self.path_alignment_status.items() if k!='state'})
        try:
            while not result.done():
                now=self.now();p=self.pose();o=self.pose('odom');scene,why=self.detour_scene()
                if now>last_sim:last_sim=now;last_wall=time.monotonic()
                if goal.is_cancel_requested:reason='canceled'
                elif now<start:reason='clock_reset'
                elif now>=deadline:reason='leg_timeout'
                elif now-mission_start>=self.timeout:reason='mission_timeout'
                elif now-start>8.:reason='alignment_timeout'
                elif time.monotonic()-last_wall>5.:reason='clock_stalled'
                elif p is None or o is None or scene is None:reason=why if scene is None else 'tf_missing'
                elif math.dist(o[:2],initial[:2])>.025:reason='alignment_translation'
                elif abs(wrap(o[2]-initial[2]))>abs(delta)+.06:reason='alignment_angle_limit'
                elif (scene['half']!=half or math.dist(scene['map_from_odom'][:2],transform[:2])>.03
                    or abs(wrap(scene['map_from_odom'][2]-transform[2]))>.03):reason='map_or_body_changed'
                elif not SceneCollision(scene).segment_clear(p,(*p[:2],end[2])):reason='rotation_sweep_blocked'
                else:self.publish_clearance(True,'rotation_sweep_clear',mode='path_alignment')
                if reason!='running':break
                await self.sleep(.05)
            if result.done() and reason=='running':reason='alignment_succeeded' if result.result().status==4 else 'alignment_action_failed'
        finally:
            self.publish_clearance(False,'alignment_finished',mode='path_alignment');self.set_motion(False)
            if not result.done():await self.stop_navigation(handle,result)
        p=self.pose();o=self.pose('odom')
        success=(reason=='alignment_succeeded' and p is not None and o is not None and
            abs(wrap(p[2]-end[2]))<=.05 and math.dist(o[:2],initial[:2])<=.025 and not goal.is_cancel_requested)
        if reason=='alignment_succeeded' and not success:reason='alignment_result_not_measured'
        self.last_travel_reason=reason;self.path_alignment_status.update(state='complete' if success else 'stopped',reason=reason)
        return success
