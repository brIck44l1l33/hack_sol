"""Bounded external route evidence, not a second planner or collision check."""
import math


def sample_indices(length,limit=256):
    if length<=limit:return list(range(length))
    return [round(i*(length-1)/(limit-1)) for i in range(limit)]


class PathHistory:
    def __init__(self):self.snapshots=[];self.messages=0;self.rejected=0

    def receive(self,stamp,frame,points,robot=None,original_count=None):
        self.messages+=1
        if not math.isfinite(stamp) or not frame or not points or not all(math.isfinite(x) for p in points for x in p):
            self.rejected+=1;return
        original_count=original_count or len(points)
        points=[list(points[i]) for i in sample_indices(len(points))]
        entry={'stamp_sim_s':stamp,'frame':frame,'original_points':original_count,'sampled_points':points,
            'robot_pose_in_path_frame':list(robot) if robot is not None else None}
        if robot is not None:
            nearest=min(range(len(points)),key=lambda i:math.dist(points[i][:2],robot[:2]))
            c,s=math.cos(robot[2]),math.sin(robot[2])
            def body(p):
                x,y=p[0]-robot[0],p[1]-robot[1];return [c*x+s*y,-s*x+c*y]
            entry.update(nearest_sample_index=nearest,target_body_xy_m=body(points[-1]),
                next_sample_body_xy_m=body(points[min(nearest+1,len(points)-1)]))
        self.snapshots.append(entry)
        if len(self.snapshots)>60:self.snapshots.pop(0)

    def result(self):
        return {'state':'recorded' if self.snapshots else 'no_path_received','messages':self.messages,
            'rejected':self.rejected,'snapshots':self.snapshots,
            'note':'At most 60 sampled plans, 256 points each. Robot pose is latest fresh TF, not time-synchronized trajectory tracking. No physical collision verdict.'}
