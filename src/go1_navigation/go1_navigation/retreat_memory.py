"""Bounded local memory of ineffective retreats; no permanent direction bans."""
import math


class RetreatMemory:
    def __init__(self):self.records=[]

    def clear(self):self.records.clear()

    def record(self,direction,origin,end,now,success):
        if origin is None or end is None:return
        progress=math.dist(origin[:2],end[:2])
        self.records.append((direction,tuple(origin),float(now),bool(success),progress))
        self.records=self.records[-32:]

    def penalty(self,direction,origin,now):
        if origin is None:return 0.
        total=0.
        for previous,p,stamp,success,progress in self.records:
            if (previous==direction and 0<=now-stamp<=60. and math.dist(origin[:2],p[:2])<=.2
                and abs(math.atan2(math.sin(origin[2]-p[2]),math.cos(origin[2]-p[2])))<=.4):
                total+=.12 if success and progress>=.025 else .35
        return min(1.,total)

    def cooling_down(self,direction,origin,now,seconds=5.):
        """Briefly try other directions after a failed, physically ineffective attempt."""
        if origin is None:return False
        return any(previous==direction and not success and progress<.025
            and 0<=now-stamp<seconds and math.dist(origin[:2],p[:2])<=.2
            and abs(math.atan2(math.sin(origin[2]-p[2]),math.cos(origin[2]-p[2])))<=.4
            for previous,p,stamp,success,progress in self.records)
