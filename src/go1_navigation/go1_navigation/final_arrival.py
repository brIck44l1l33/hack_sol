"""Final-target priority and measured stationary arrival; no ground truth."""
import math
import time
from .geometry import wrap,yaw


def goal_errors(pose,target):
    if pose is None or target is None or not all(math.isfinite(v) for v in (*pose,*target)):
        return {'pose_valid':False,'xy_error_m':None,'yaw_error_rad':None}
    return {'pose_valid':True,'robot_pose_map':list(pose),'goal_pose_map':list(target),
            'xy_error_m':math.dist(pose[:2],target[:2]),'yaw_error_rad':abs(wrap(pose[2]-target[2]))}


class ArrivalGate:
    def __init__(self,xy=.05,angle=.10,hold=.6):
        self.xy=xy;self.angle=angle;self.hold=hold;self.anchor=None;self.last=None;self.samples=0
        self.reason='waiting';self.metrics={}

    def reset(self,reason):
        self.anchor=None;self.last=None;self.samples=0;self.reason=reason
        return False

    def observe(self,now,stamp,pose,odom,target):
        self.metrics=goal_errors(pose,target)
        if not self.metrics['pose_valid'] or odom is None or not all(math.isfinite(v) for v in (*odom,now,stamp)):
            return self.reset('pose_missing')
        if not -.05<=now-stamp<=.5:return self.reset('pose_stale')
        if self.metrics['xy_error_m']>self.xy or self.metrics['yaw_error_rad']>self.angle:
            return self.reset('outside_goal_tolerance')
        if self.last is not None and stamp<self.last-1e-8:return self.reset('clock_reset')
        if self.anchor is None:self.anchor=(stamp,tuple(odom));self.samples=0
        if math.dist(odom[:2],self.anchor[1][:2])>.015 or abs(wrap(odom[2]-self.anchor[1][2]))>.04:
            self.reset('still_moving');self.anchor=(stamp,tuple(odom));return False
        if self.last is None or stamp>self.last+1e-8:self.samples+=1;self.last=stamp
        ready=self.samples>=3 and stamp-self.anchor[0]>=self.hold
        self.reason='confirmed' if ready else 'waiting_for_standstill'
        return ready


class FinalArrival:
    def final_goal_metrics(self):
        target=getattr(self,'final_goal_value',None)
        metrics=goal_errors(self.pose(),target) if target is not None else {'pose_valid':False}
        return {**metrics,'xy_tolerance_m':getattr(self,'finish_xy',.05),
                'yaw_tolerance_rad':getattr(self,'finish_yaw',.10),
                'finish_committed':getattr(self,'finish_committed',False),
                'arrival':dict(getattr(self,'final_completion',{}))}

    def final_goal_visible(self,target):
        """Prove the full direct corridor using the current map and lidar scene."""
        from .rrt_local import SceneCollision
        try:
            scene,why=self.detour_scene()
            if scene is None:return False
            p=scene['pose'];end=(target.pose.position.x,target.pose.position.y,yaw(target.pose.orientation))
            heading=math.atan2(end[1]-p[1],end[0]-p[0]) if math.dist(p[:2],end[:2])>.02 else p[2]
            return SceneCollision(scene).path_clear([p,(*p[:2],heading),(*end[:2],heading),end])
        except (AttributeError,KeyError,ValueError,TypeError):return False

    async def confirm_final_arrival(self,target,goal,mission_start):
        from rclpy.time import Time
        from tf2_ros import TransformException
        desired=(target.pose.position.x,target.pose.position.y,yaw(target.pose.orientation))
        gate=ArrivalGate(self.finish_xy,self.finish_yaw)
        self.set_motion(False);await self.stop_carried_navigation()
        started=self.now();wall=time.monotonic()
        while self.now()-started<=4. and time.monotonic()-wall<=10.:
            if goal.is_cancel_requested or self.now()-mission_start>=self.timeout:return False
            try:
                tf=self.buffer.lookup_transform('map','trunk',Time())
                stamp=tf.header.stamp.sec+tf.header.stamp.nanosec*1e-9
                p=tf.transform.translation
                pose=(p.x,p.y,yaw(tf.transform.rotation))
            except TransformException:pose=None;stamp=0.
            ready=gate.observe(self.now(),stamp,pose,self.pose('odom'),desired)
            self.final_completion={**gate.metrics,'arrival_confirmed':ready,'reason':gate.reason,
                                   'sample_stamp_sim_s':stamp,'samples':gate.samples,
                                   'xy_tolerance_m':self.finish_xy,'yaw_tolerance_rad':self.finish_yaw}
            if ready:return True
            self.report('confirming_final_arrival',**self.final_completion)
            if gate.reason in ('outside_goal_tolerance','clock_reset'):return False
            await self.sleep(.05)
        self.last_travel_reason='arrival_not_stationary_or_fresh'
        return False
