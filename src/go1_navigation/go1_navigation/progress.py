"""T5 navigation progress in simulation time; no modification of the estimator."""
import math


class ProgressWatchdog:
    def __init__(self,start,timeout=10.,distance=.04,angle=.15):
        if timeout<=0 or distance<=0 or angle<=0:
            raise ValueError('progress thresholds must be positive')
        self.last_progress=start
        self.timeout=timeout;self.distance=distance;self.angle=angle;self.anchor=None
        self.translation_anchor=None;self.last_translation=start;self.translation_timeout=max(20.,timeout)

    def observe(self,now,pose):
        if pose is not None and len(pose)==3 and all(math.isfinite(x) for x in pose):
            if self.anchor is None:
                self.anchor=pose;self.translation_anchor=pose
            else:
                if math.dist(pose[:2],self.translation_anchor[:2])>=self.distance:
                    self.translation_anchor=pose;self.last_translation=now
                turn=math.atan2(math.sin(pose[2]-self.anchor[2]),math.cos(pose[2]-self.anchor[2]))
                if math.dist(pose[:2],self.anchor[:2])>=self.distance or abs(turn)>=self.angle:
                    self.anchor=pose;self.last_progress=now
        return now-self.last_progress<=self.timeout and now-self.last_translation<=self.translation_timeout


class BlockageWatchdog:
    """Repeated monitor STOP plus no net translation/rotation, in sim time."""
    def __init__(self,hold=2.):self.hold=hold;self.anchor=None;self.since=None

    def observe(self,now,pose,stop_stamp):
        if pose is None or not all(math.isfinite(x) for x in (*pose,now,stop_stamp)) or not -.05<=now-stop_stamp<=.35:
            self.anchor=None;self.since=None;return False
        if self.since is not None and now<self.since:self.anchor=None;self.since=None
        turn=(abs(math.atan2(math.sin(pose[2]-self.anchor[2]),math.cos(pose[2]-self.anchor[2])))
              if self.anchor is not None else 0.)
        if self.anchor is None or math.dist(pose[:2],self.anchor[:2])>=.025 or turn>=.1:
            self.anchor=pose;self.since=now
        return now-self.since>=self.hold
